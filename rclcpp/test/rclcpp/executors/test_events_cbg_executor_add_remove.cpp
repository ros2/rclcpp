// Copyright 2026 Cellumation GmbH.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <functional>
#include <future>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp/executors/events_cbg_executor/events_cbg_executor.hpp"

#include "test_msgs/msg/empty.hpp"
#include "test_msgs/srv/empty.hpp"

using namespace std::chrono_literals;
using rclcpp::executors::EventsCBGExecutor;

class TestEventsCBGExecutorAddRemove : public testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    node = std::make_shared<rclcpp::Node>("test_events_cbg_executor_add_remove");
  }

  void TearDown() override
  {
    stop_spinning();
    executor.reset();
    node.reset();
    rclcpp::shutdown();
  }

  void create_executor(size_t number_of_threads = 4)
  {
    executor = std::make_unique<EventsCBGExecutor>(rclcpp::ExecutorOptions(), number_of_threads);
  }

  void start_spinning()
  {
    spin_thread = std::thread([this]() {executor->spin();});
    ASSERT_TRUE(wait_for([this]() {return executor->is_spinning();}));
  }

  void stop_spinning()
  {
    if (spin_thread.joinable()) {
      executor->cancel();
      spin_thread.join();
    }
  }

  static bool wait_for(const std::function<bool()> & predicate)
  {
    const auto deadline = std::chrono::steady_clock::now() + 10s;
    while (std::chrono::steady_clock::now() < deadline) {
      if (predicate()) {
        return true;
      }
      std::this_thread::sleep_for(1ms);
    }
    return predicate();
  }

  static bool is_ready(const std::shared_future<void> & future)
  {
    return future.wait_for(0s) == std::future_status::ready;
  }

  static bool is_associated(const rclcpp::Node::SharedPtr & n)
  {
    return n->get_node_base_interface()->get_associated_with_executor_atomic().load();
  }

  static bool is_associated(const rclcpp::CallbackGroup::SharedPtr & group)
  {
    return group->get_associated_with_executor_atomic().load();
  }

  bool has_group(const rclcpp::CallbackGroup::SharedPtr & group)
  {
    for (const auto & weak_group : executor->get_all_callback_groups()) {
      if (weak_group.lock() == group) {
        return true;
      }
    }
    return false;
  }

  rclcpp::CallbackGroup::SharedPtr create_group(bool add_with_node = false)
  {
    return node->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive, add_with_node);
  }

  std::unique_ptr<EventsCBGExecutor> executor;
  rclcpp::Node::SharedPtr node;
  std::thread spin_thread;
};

TEST_F(TestEventsCBGExecutorAddRemove, not_spinning_is_executed_directly)
{
  create_executor();
  auto group = create_group();

  auto added = executor->add_callback_group_async(group);
  EXPECT_TRUE(is_ready(added));
  EXPECT_TRUE(is_associated(group));
  EXPECT_TRUE(has_group(group));

  auto removed = executor->remove_callback_group_async(group);
  EXPECT_TRUE(is_ready(removed));
  EXPECT_FALSE(is_associated(group));
  EXPECT_FALSE(has_group(group));

  EXPECT_TRUE(is_ready(executor->add_node_async(node)));
  EXPECT_TRUE(is_associated(node));
  EXPECT_FALSE(executor->get_all_callback_groups().empty());

  EXPECT_TRUE(is_ready(executor->remove_node_async(node)));
  EXPECT_FALSE(is_associated(node));
  EXPECT_TRUE(executor->get_all_callback_groups().empty());

  executor->add_node_blocking(node);
  executor->add_callback_group_blocking(group);
  EXPECT_TRUE(has_group(group));
  executor->remove_callback_group_blocking(group);
  executor->remove_node_blocking(node);
  EXPECT_TRUE(executor->get_all_callback_groups().empty());
}

TEST_F(TestEventsCBGExecutorAddRemove, invalid_requests_throw)
{
  create_executor();
  EventsCBGExecutor other_executor;
  auto group = create_group();

  EXPECT_THROW(executor->remove_callback_group_async(group), std::runtime_error);
  EXPECT_THROW(executor->remove_callback_group_blocking(group), std::runtime_error);
  EXPECT_THROW(executor->remove_node_async(node), std::runtime_error);
  EXPECT_THROW(executor->remove_node_blocking(node), std::runtime_error);

  executor->add_callback_group_blocking(group);
  executor->add_node_blocking(node);

  EXPECT_THROW(executor->add_callback_group_async(group), std::runtime_error);
  EXPECT_THROW(other_executor.add_callback_group_blocking(group), std::runtime_error);
  EXPECT_THROW(other_executor.remove_callback_group_async(group), std::runtime_error);
  EXPECT_THROW(executor->add_node_async(node), std::runtime_error);
  EXPECT_THROW(other_executor.add_node_blocking(node), std::runtime_error);
  EXPECT_THROW(other_executor.remove_node_async(node), std::runtime_error);

  // the failed requests must not have changed anything
  EXPECT_TRUE(is_associated(group));
  EXPECT_TRUE(is_associated(node));
  EXPECT_TRUE(has_group(group));

  executor->remove_callback_group_blocking(group);
  executor->remove_node_blocking(node);
  EXPECT_NO_THROW(other_executor.add_callback_group_blocking(group));
  EXPECT_NO_THROW(other_executor.add_node_blocking(node));
}

TEST_F(TestEventsCBGExecutorAddRemove, manually_added_group_stays_if_node_is_removed)
{
  create_executor();
  auto manual_group = create_group(false);
  auto node_group = create_group(true);

  executor->add_node_blocking(node);
  executor->add_callback_group_blocking(manual_group);
  EXPECT_TRUE(has_group(node_group));

  executor->remove_node_blocking(node);
  EXPECT_FALSE(has_group(node_group));
  EXPECT_TRUE(has_group(manual_group));
  EXPECT_TRUE(is_associated(manual_group));
}

/// The blocking remove must not return before the callback did
TEST_F(TestEventsCBGExecutorAddRemove, remove_waits_for_executing_callback)
{
  create_executor();
  auto group = create_group();
  std::atomic_int calls{0};
  std::atomic_bool executing{false};
  auto timer = node->create_wall_timer(
    1ms, [&]() {
      calls++;
      executing = true;
      std::this_thread::sleep_for(50ms);
      executing = false;
    }, group);

  executor->add_callback_group_blocking(group);
  start_spinning();

  for (int i = 0; i < 5; i++) {
    ASSERT_TRUE(wait_for([&]() {return executing.load();}));

    auto removed = executor->remove_callback_group_async(group);
    EXPECT_THROW(executor->add_callback_group_async(group), std::runtime_error);
    EXPECT_THROW(executor->remove_callback_group_async(group), std::runtime_error);
    ASSERT_EQ(removed.wait_for(10s), std::future_status::ready);
    EXPECT_FALSE(executing);

    const int calls_after_removal = calls;
    std::this_thread::sleep_for(20ms);
    EXPECT_EQ(calls, calls_after_removal);

    executor->add_callback_group_blocking(group);
    ASSERT_TRUE(wait_for([&]() {return executing.load();}));
    executor->remove_callback_group_blocking(group);
    EXPECT_FALSE(executing);
    EXPECT_FALSE(is_associated(group));

    executor->add_callback_group_blocking(group);
  }

  // the callback references our local variables
  executor->remove_callback_group_blocking(group);
}

/// After the removal, the executor must not keep the entities alive
TEST_F(TestEventsCBGExecutorAddRemove, entity_is_released_before_remove_returns)
{
  create_executor();
  start_spinning();

  for (int i = 0; i < 50; i++) {
    auto group = create_group();
    std::promise<void> executing;
    rclcpp::TimerBase::SharedPtr timer;
    std::atomic_bool timer_released{false};
    timer = node->create_wall_timer(
      1ms, [&]() {
        executing.set_value();
        // the executor has the last reference afterwards
        while (!timer_released) {
          std::this_thread::yield();
        }
      }, group);
    rclcpp::TimerBase::WeakPtr weak_timer = timer;

    executor->add_callback_group_blocking(group);
    ASSERT_EQ(executing.get_future().wait_for(10s), std::future_status::ready);
    timer.reset();
    auto removed = executor->remove_callback_group_async(group);
    timer_released = true;
    ASSERT_EQ(removed.wait_for(10s), std::future_status::ready);
    EXPECT_TRUE(weak_timer.expired());
  }
}

TEST_F(TestEventsCBGExecutorAddRemove, node_removes_itself_inside_of_callback)
{
  create_executor(1);
  std::atomic_int calls{0};
  std::promise<std::shared_future<void>> removed_promise;
  auto timer = node->create_wall_timer(
    1ms, [&]() {
      calls++;
      auto removed = executor->remove_node_async(node);
      // can not be finished, as we are still executing
      EXPECT_FALSE(is_ready(removed));
      EXPECT_TRUE(is_associated(node));
      removed_promise.set_value(removed);
    });

  executor->add_node_blocking(node);
  start_spinning();

  auto removed_future = removed_promise.get_future();
  ASSERT_EQ(removed_future.wait_for(10s), std::future_status::ready);
  ASSERT_EQ(removed_future.get().wait_for(10s), std::future_status::ready);
  EXPECT_FALSE(is_associated(node));
  std::this_thread::sleep_for(20ms);
  EXPECT_EQ(calls, 1);
}

/// With only one thread, nobody else could process the requests
TEST_F(TestEventsCBGExecutorAddRemove, blocking_calls_for_other_groups_inside_of_callback)
{
  create_executor(1);
  auto other_node = std::make_shared<rclcpp::Node>("other_node");
  auto other_group = create_group();
  std::promise<void> done;
  bool executed = false;
  auto timer = node->create_wall_timer(
    1ms, [&]() {
      if (executed) {
        return;
      }
      executed = true;
      executor->add_node_blocking(other_node);
      executor->add_callback_group_blocking(other_group);
      EXPECT_TRUE(has_group(other_group));
      executor->remove_callback_group_blocking(other_group);
      executor->remove_node_blocking(other_node);
      EXPECT_FALSE(has_group(other_group));
      done.set_value();
    });

  executor->add_node_blocking(node);
  start_spinning();
  EXPECT_EQ(done.get_future().wait_for(10s), std::future_status::ready);

  // the callback references our local variables
  executor->remove_node_blocking(node);
}

/// The last callback ends after cancel, there is no worker left that looks for work
TEST_F(TestEventsCBGExecutorAddRemove, remove_returns_if_spinning_is_canceled)
{
  create_executor();

  for (int i = 0; i < 10; i++) {
    auto group = create_group();
    std::promise<void> executing;
    std::atomic_bool first{true};
    std::atomic_bool finish{false};
    auto timer = node->create_wall_timer(
      1ms, [&]() {
        if (!first.exchange(false)) {
          return;
        }
        executing.set_value();
        while (!finish) {
          std::this_thread::sleep_for(1ms);
        }
      }, group);
    executor->add_callback_group_blocking(group);
    start_spinning();
    ASSERT_EQ(executing.get_future().wait_for(10s), std::future_status::ready);

    auto removed = executor->remove_callback_group_async(group);
    executor->cancel();
    finish = true;
    EXPECT_EQ(removed.wait_for(10s), std::future_status::ready);
    // a second cancel would be held until the next spin
    spin_thread.join();
  }
}

TEST_F(TestEventsCBGExecutorAddRemove, group_is_destroyed_while_executing)
{
  create_executor();
  auto group = create_group();
  std::promise<void> executing;
  std::atomic_int calls{0};
  std::atomic_bool finish{false};
  auto timer = node->create_wall_timer(
    1ms, [&]() {
      if (calls++ > 0) {
        return;
      }
      executing.set_value();
      while (!finish) {
        std::this_thread::sleep_for(1ms);
      }
    }, group);

  executor->add_callback_group_blocking(group);
  start_spinning();
  ASSERT_EQ(executing.get_future().wait_for(10s), std::future_status::ready);

  group.reset();
  std::this_thread::sleep_for(20ms);
  // must be kept until the callback returned
  EXPECT_EQ(executor->get_all_callback_groups().size(), 1u);
  finish = true;

  EXPECT_TRUE(wait_for([&]() {return executor->get_all_callback_groups().empty();}));
  const int calls_after_removal = calls;
  std::this_thread::sleep_for(20ms);
  EXPECT_EQ(calls, calls_after_removal);
}

TEST_F(TestEventsCBGExecutorAddRemove, node_is_destroyed)
{
  create_executor();
  start_spinning();

  for (int i = 0; i < 20; i++) {
    auto temporary_node = std::make_shared<rclcpp::Node>("temporary_node");
    std::atomic_int calls{0};
    // outlives the node
    auto group = temporary_node->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive);
    auto timer = temporary_node->create_wall_timer(1ms, [&]() {calls++;}, group);

    executor->add_node_async(temporary_node).wait();
    ASSERT_TRUE(wait_for([&]() {return calls > 0;}));
    EXPECT_EQ(executor->get_all_callback_groups().size(), 2u);

    temporary_node.reset();
    ASSERT_TRUE(wait_for([&]() {return executor->get_all_callback_groups().empty();}));
  }
}

/// Groups and entities that are created while spinning must be picked up
TEST_F(TestEventsCBGExecutorAddRemove, new_groups_and_entities_are_served)
{
  create_executor();
  start_spinning();

  for (int i = 0; i < 20; i++) {
    executor->add_node_blocking(node);

    const std::string suffix = std::to_string(i);
    auto group = create_group(true);
    std::atomic_int messages{0};
    std::atomic_int timer_calls{0};
    rclcpp::SubscriptionOptions options;
    options.callback_group = group;

    auto timer = node->create_wall_timer(1ms, [&]() {timer_calls++;}, group);
    auto subscription = node->create_subscription<test_msgs::msg::Empty>(
      "topic_" + suffix, 10, [&](test_msgs::msg::Empty::ConstSharedPtr) {messages++;}, options);
    auto publisher = node->create_publisher<test_msgs::msg::Empty>("topic_" + suffix, 10);
    auto service = node->create_service<test_msgs::srv::Empty>(
      "service_" + suffix,
      [](test_msgs::srv::Empty::Request::SharedPtr, test_msgs::srv::Empty::Response::SharedPtr) {},
      rclcpp::ServicesQoS(), group);
    auto client = node->create_client<test_msgs::srv::Empty>("service_" + suffix);

    EXPECT_TRUE(wait_for([&]() {return timer_calls > 0;}));
    ASSERT_TRUE(wait_for([&]() {return publisher->get_subscription_count() > 0;}));
    publisher->publish(test_msgs::msg::Empty());
    EXPECT_TRUE(wait_for([&]() {return messages > 0;}));
    ASSERT_TRUE(client->wait_for_service(10s));
    auto response = client->async_send_request(std::make_shared<test_msgs::srv::Empty::Request>());
    EXPECT_EQ(response.wait_for(10s), std::future_status::ready);

    // the callbacks reference our local variables
    executor->remove_node_blocking(node);
  }
}

/// The callbacks of the entities must be set again, every time the node is added
TEST_F(TestEventsCBGExecutorAddRemove, entities_are_served_after_readding)
{
  create_executor();
  std::atomic_int messages{0};
  auto subscription = node->create_subscription<test_msgs::msg::Empty>(
    "topic", 10, [&](test_msgs::msg::Empty::ConstSharedPtr) {messages++;});
  auto publisher = node->create_publisher<test_msgs::msg::Empty>("topic", 10);
  ASSERT_TRUE(wait_for([&]() {return publisher->get_subscription_count() > 0;}));
  start_spinning();

  for (int i = 0; i < 200; i++) {
    const int messages_before = messages;
    // a message that is received in between must not be lost
    if (i % 2 == 0) {
      publisher->publish(test_msgs::msg::Empty());
      executor->add_node_blocking(node);
    } else {
      executor->add_node_blocking(node);
      publisher->publish(test_msgs::msg::Empty());
    }
    ASSERT_TRUE(wait_for([&]() {return messages > messages_before;})) << "iteration " << i;
    executor->remove_node_blocking(node);
  }
}

/// Multiple threads add and remove their own node, while new entities are created
TEST_F(TestEventsCBGExecutorAddRemove, concurrent_add_and_remove)
{
  create_executor();
  start_spinning();

  std::vector<std::thread> threads;
  for (int t = 0; t < 4; t++) {
    threads.emplace_back(
      [this, t]() {
        auto my_node = std::make_shared<rclcpp::Node>("node_" + std::to_string(t));
        for (int i = 0; i < 50; i++) {
          auto calls = std::make_shared<std::atomic_int>(0);
          if (i % 2 == 0) {
            executor->add_node_blocking(my_node);
          } else {
            executor->add_node_async(my_node).wait();
          }
          auto group = my_node->create_callback_group(
            rclcpp::CallbackGroupType::MutuallyExclusive);
          auto timer = my_node->create_wall_timer(1ms, [calls]() {(*calls)++;}, group);
          EXPECT_TRUE(wait_for([&]() {return *calls > 0;}));
          if (i % 3 == 0) {
            // destroy the group while the node is removed
            group.reset();
          }
          if (i % 2 == 0) {
            executor->remove_node_async(my_node).wait();
          } else {
            executor->remove_node_blocking(my_node);
          }
          const int calls_after_removal = *calls;
          std::this_thread::sleep_for(3ms);
          EXPECT_EQ(*calls, calls_after_removal);
        }
      });
  }
  for (auto & thread : threads) {
    thread.join();
  }
  EXPECT_TRUE(executor->get_all_callback_groups().empty());
}
