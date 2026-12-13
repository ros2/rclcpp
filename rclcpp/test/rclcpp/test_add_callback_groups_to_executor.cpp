// Copyright 2020 Open Source Robotics Foundation, Inc.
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
#include <exception>
#include <functional>
#include <future>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "rclcpp/node.hpp"
#include "test_msgs/msg/empty.hpp"

#include "rclcpp/callback_group.hpp"
#include "rclcpp/exceptions.hpp"
#include "rclcpp/executor.hpp"
#include "rclcpp/executors.hpp"
#include "rclcpp/future_return_code.hpp"
#include "rclcpp/publisher.hpp"
#include "rclcpp/qos.hpp"
#include "rclcpp/subscription.hpp"
#include "rclcpp/subscription_options.hpp"
#include "rclcpp/timer.hpp"
#include "rclcpp/utilities.hpp"

#include "./executors/executor_types.hpp"

using namespace std::chrono_literals;

template<typename T>
class TestAddCallbackGroupsToExecutor : public ::testing::Test
{
public:
  static void SetUpTestCase()
  {
    rclcpp::init(0, nullptr);
  }
  static void TearDownTestCase()
  {
    rclcpp::shutdown();
  }
};

template<typename T>
class TestAddCallbackGroupsToExecutorStable : public TestAddCallbackGroupsToExecutor<T> {};

TYPED_TEST_SUITE(TestAddCallbackGroupsToExecutor, ExecutorTypes, ExecutorTypeNames);

TYPED_TEST_SUITE(TestAddCallbackGroupsToExecutorStable, StandardExecutors, ExecutorTypeNames);

/*
 * Test adding callback groups.
 */
TYPED_TEST(TestAddCallbackGroupsToExecutor, add_callback_groups)
{
  using ExecutorType = TypeParam;

  auto node = std::make_shared<rclcpp::Node>("my_node", "/ns");
  auto timer_callback = []() {};
  rclcpp::CallbackGroup::SharedPtr cb_grp = node->create_callback_group(
    rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::TimerBase::SharedPtr timer_ = node->create_wall_timer(
    2s, timer_callback, cb_grp);
  ExecutorType executor;
  executor.add_callback_group(cb_grp, node->get_node_base_interface());
  ASSERT_EQ(executor.get_all_callback_groups().size(), 1u);
  ASSERT_EQ(executor.get_manually_added_callback_groups().size(), 1u);
  ASSERT_EQ(executor.get_automatically_added_callback_groups_from_nodes().size(), 0u);

  const rclcpp::QoS qos(10);
  auto options = rclcpp::SubscriptionOptions();
  auto callback = [](test_msgs::msg::Empty::ConstSharedPtr) {};
  rclcpp::CallbackGroup::SharedPtr cb_grp2 = node->create_callback_group(
    rclcpp::CallbackGroupType::MutuallyExclusive);
  options.callback_group = cb_grp2;
  auto subscription =
    node->create_subscription<test_msgs::msg::Empty>("topic_name", qos, callback, options);
  executor.add_callback_group(cb_grp2, node->get_node_base_interface());
  ASSERT_EQ(executor.get_all_callback_groups().size(), 2u);
  ASSERT_EQ(executor.get_manually_added_callback_groups().size(), 2u);
  ASSERT_EQ(executor.get_automatically_added_callback_groups_from_nodes().size(), 0u);

  executor.add_node(node);
  ASSERT_EQ(executor.get_manually_added_callback_groups().size(), 2u);
  ASSERT_EQ(executor.get_automatically_added_callback_groups_from_nodes().size(), 1u);

  executor.remove_node(node);
  ASSERT_EQ(executor.get_manually_added_callback_groups().size(), 2u);
  ASSERT_EQ(executor.get_automatically_added_callback_groups_from_nodes().size(), 0u);

  executor.remove_callback_group(cb_grp);
  ASSERT_EQ(executor.get_manually_added_callback_groups().size(), 1u);
  ASSERT_EQ(executor.get_automatically_added_callback_groups_from_nodes().size(), 0u);

  executor.remove_callback_group(cb_grp2);
  ASSERT_EQ(executor.get_manually_added_callback_groups().size(), 0u);
  ASSERT_EQ(executor.get_automatically_added_callback_groups_from_nodes().size(), 0u);
}

/*
 * Test removing callback groups.
 */
TYPED_TEST(TestAddCallbackGroupsToExecutor, remove_callback_groups)
{
  using ExecutorType = TypeParam;

  auto node = std::make_shared<rclcpp::Node>("my_node", "/ns");
  auto timer_callback = []() {};
  rclcpp::CallbackGroup::SharedPtr cb_grp = node->create_callback_group(
    rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::TimerBase::SharedPtr timer_ = node->create_wall_timer(
    2s, timer_callback, cb_grp);
  ExecutorType executor;
  executor.add_callback_group(cb_grp, node->get_node_base_interface());
  const rclcpp::QoS qos(10);
  auto options = rclcpp::SubscriptionOptions();
  auto callback = [](test_msgs::msg::Empty::ConstSharedPtr) {};
  rclcpp::CallbackGroup::SharedPtr cb_grp2 = node->create_callback_group(
    rclcpp::CallbackGroupType::MutuallyExclusive);
  options.callback_group = cb_grp2;
  auto subscription =
    node->create_subscription<test_msgs::msg::Empty>("topic_name", qos, callback, options);
  executor.add_callback_group(cb_grp2, node->get_node_base_interface());

  executor.remove_callback_group(cb_grp);
  ASSERT_EQ(executor.get_all_callback_groups().size(), 1u);
  executor.remove_callback_group(cb_grp2);
  ASSERT_EQ(executor.get_all_callback_groups().size(), 0u);
}

/*
 * Test adding duplicate callback groups to executor.
 */
TYPED_TEST(TestAddCallbackGroupsToExecutor, add_duplicate_callback_groups)
{
  using ExecutorType = TypeParam;

  ExecutorType executor;
  auto node = std::make_shared<rclcpp::Node>("my_node", "/ns");
  auto timer_callback = []() {};
  rclcpp::CallbackGroup::SharedPtr cb_grp = node->create_callback_group(
    rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::TimerBase::SharedPtr timer_ = node->create_wall_timer(
    2s, timer_callback, cb_grp);
  executor.add_callback_group(cb_grp, node->get_node_base_interface());
  EXPECT_THROW(
    executor.add_callback_group(cb_grp, node->get_node_base_interface()),
    std::exception);
}

/*
 * Test adding callback group after node is added to executor.
 */
TYPED_TEST(TestAddCallbackGroupsToExecutor, add_callback_groups_after_add_node_to_executor)
{
  using ExecutorType = TypeParam;

  auto count_callback_groups_in_node = [](auto node) {
      size_t num = 0;
      node->get_node_base_interface()->for_each_callback_group(
        [&num](auto) {
          num++;
        });
      return num;
    };

  ExecutorType executor;
  auto node = std::make_shared<rclcpp::Node>("my_node", "/ns");
  executor.add_node(node->get_node_base_interface());
  ASSERT_EQ(executor.get_all_callback_groups().size(), count_callback_groups_in_node(node));
  std::atomic_size_t timer_count {0};
  auto timer_callback = [&executor, &timer_count]() {
      auto cur_timer_count = timer_count++;
      if (cur_timer_count > 0) {
        executor.cancel();
      }
    };
  rclcpp::CallbackGroup::SharedPtr cb_grp = node->create_callback_group(
    rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::TimerBase::SharedPtr timer_ = node->create_wall_timer(
    1s, timer_callback, cb_grp);
  rclcpp::CallbackGroup::SharedPtr cb_grp2 = node->create_callback_group(
    rclcpp::CallbackGroupType::MutuallyExclusive, false);
  auto timer2_callback = []() {};
  rclcpp::TimerBase::SharedPtr timer2_ = node->create_wall_timer(
    2s, timer2_callback, cb_grp2);
  rclcpp::CallbackGroup::SharedPtr cb_grp3 = node->create_callback_group(
    rclcpp::CallbackGroupType::MutuallyExclusive, true);
  auto timer3_callback = []() {};
  rclcpp::TimerBase::SharedPtr timer3_ = node->create_wall_timer(
    2s, timer3_callback, cb_grp3);
  executor.spin();
  ASSERT_GT(timer_count.load(), 0u);
}

/*
 * Test adding unallowable callback group.
 */
TYPED_TEST(TestAddCallbackGroupsToExecutor, add_unallowable_callback_groups)
{
  using ExecutorType = TypeParam;

  ExecutorType executor;
  auto node = std::make_shared<rclcpp::Node>("my_node", "/ns");
  auto timer_callback = []() {};
  rclcpp::CallbackGroup::SharedPtr cb_grp = node->create_callback_group(
    rclcpp::CallbackGroupType::MutuallyExclusive, false);
  rclcpp::TimerBase::SharedPtr timer_ = node->create_wall_timer(
    2s, timer_callback, cb_grp);
  executor.add_callback_group(cb_grp, node->get_node_base_interface());
  ASSERT_EQ(executor.get_all_callback_groups().size(), 1u);

  const rclcpp::QoS qos(10);
  auto options = rclcpp::SubscriptionOptions();
  auto callback = [](test_msgs::msg::Empty::ConstSharedPtr) {};
  rclcpp::CallbackGroup::SharedPtr cb_grp2 = node->create_callback_group(
    rclcpp::CallbackGroupType::MutuallyExclusive, false);
  options.callback_group = cb_grp2;
  auto subscription =
    node->create_subscription<test_msgs::msg::Empty>("topic_name", qos, callback, options);
  executor.add_callback_group(cb_grp2, node->get_node_base_interface());
  ASSERT_EQ(executor.get_all_callback_groups().size(), 2u);

  auto timer2_callback = []() {};
  rclcpp::CallbackGroup::SharedPtr cb_grp3 = node->create_callback_group(
    rclcpp::CallbackGroupType::MutuallyExclusive, false);
  rclcpp::TimerBase::SharedPtr timer2_ = node->create_wall_timer(
    2s, timer2_callback, cb_grp3);
  executor.add_node(node->get_node_base_interface());
  ASSERT_EQ(executor.get_all_callback_groups().size(), 3u);
}

/*
 * Test that the callback groups of an added node are associated with the executor,
 * and disassociated when the node is removed.
 */
TYPED_TEST(TestAddCallbackGroupsToExecutor, add_node_associates_callback_groups)
{
  using ExecutorType = TypeParam;

  auto node = std::make_shared<rclcpp::Node>("my_node", "/ns");
  rclcpp::CallbackGroup::SharedPtr cb_grp = node->create_callback_group(
    rclcpp::CallbackGroupType::MutuallyExclusive);

  ExecutorType executor;
  executor.add_node(node->get_node_base_interface());
  ASSERT_EQ(executor.get_all_callback_groups().size(), 2u);
  EXPECT_TRUE(cb_grp->get_associated_with_executor_atomic().load());

  ExecutorType other_executor;
  EXPECT_THROW(
    other_executor.add_callback_group(cb_grp, node->get_node_base_interface()),
    std::runtime_error);

  executor.remove_node(node->get_node_base_interface());
  EXPECT_FALSE(cb_grp->get_associated_with_executor_atomic().load());
  EXPECT_NO_THROW(other_executor.add_callback_group(cb_grp, node->get_node_base_interface()));
}

/*
 * Test that a callback group of a node, already added to another executor,
 * is not executed by the executor the node is added to.
 */
TYPED_TEST(TestAddCallbackGroupsToExecutor, add_node_skips_callback_groups_of_other_executors)
{
  using ExecutorType = TypeParam;

  auto node = std::make_shared<rclcpp::Node>("my_node", "/ns");
  rclcpp::CallbackGroup::SharedPtr cb_grp = node->create_callback_group(
    rclcpp::CallbackGroupType::MutuallyExclusive);
  std::atomic_size_t timer_count {0};
  rclcpp::TimerBase::SharedPtr timer = node->create_wall_timer(
    1ms, [&timer_count]() {timer_count++;}, cb_grp);
  // A timer in the node's default callback group, which the executor does run
  std::atomic_size_t default_timer_count {0};
  rclcpp::TimerBase::SharedPtr default_timer = node->create_wall_timer(
    1ms, [&default_timer_count]() {default_timer_count++;});

  ExecutorType other_executor;
  other_executor.add_callback_group(cb_grp, node->get_node_base_interface());

  ExecutorType executor;
  executor.add_node(node->get_node_base_interface());
  EXPECT_EQ(executor.get_all_callback_groups().size(), 1u);

  // Spins the executor until the condition holds, for at most 10 s
  auto spin_until = [](auto & exec, const std::function<bool()> & condition) {
      const auto end = std::chrono::steady_clock::now() + 10s;
      while (!condition() && std::chrono::steady_clock::now() < end) {
        exec.spin_some(10ms);
        std::this_thread::sleep_for(1ms);
      }
      return condition();
    };

  // Several periods of both timers: the executor runs the default group's timer only
  EXPECT_TRUE(spin_until(executor, [&]() {return default_timer_count.load() >= 10u;}));
  EXPECT_EQ(timer_count.load(), 0u);

  // The other executor still runs the timer of the group added to it
  EXPECT_TRUE(spin_until(other_executor, [&]() {return timer_count.load() > 0u;}));
}

/*
 * Test that adding a node to an executor and removing it doesn't stop the executor that
 * a callback group of that node was added to.
 */
TYPED_TEST(TestAddCallbackGroupsToExecutor, remove_node_keeps_callback_groups_of_other_executors)
{
  using ExecutorType = TypeParam;

  auto node = std::make_shared<rclcpp::Node>("my_node", "/ns");
  rclcpp::CallbackGroup::SharedPtr cb_grp = node->create_callback_group(
    rclcpp::CallbackGroupType::MutuallyExclusive);
  std::promise<void> received_message_promise;
  auto received_message_future = received_message_promise.get_future();
  std::atomic_bool received {false};
  rclcpp::SubscriptionOptions options;
  options.callback_group = cb_grp;
  const rclcpp::QoS qos = rclcpp::QoS(1).reliable().transient_local();
  auto subscription = node->create_subscription<test_msgs::msg::Empty>(
    "topic_name", qos,
    [&received, &received_message_promise](test_msgs::msg::Empty::ConstSharedPtr) {
      if (!received.exchange(true)) {
        received_message_promise.set_value();
      }
    }, options);
  auto publisher = node->create_publisher<test_msgs::msg::Empty>("topic_name", qos);

  ExecutorType other_executor;
  other_executor.add_callback_group(cb_grp, node->get_node_base_interface());
  // Let the other executor set up the group before the node is added to the executor
  other_executor.spin_some(10ms);

  {
    ExecutorType executor;
    executor.add_node(node->get_node_base_interface());
    executor.spin_some(10ms);
    executor.remove_node(node->get_node_base_interface());
  }

  publisher->publish(test_msgs::msg::Empty());
  EXPECT_EQ(
    rclcpp::FutureReturnCode::SUCCESS,
    other_executor.spin_until_future_complete(received_message_future, 10s));
}

/*
 * Test callback groups from one node to many executors.
 */
TYPED_TEST(TestAddCallbackGroupsToExecutor, one_node_many_callback_groups_many_executors)
{
  using ExecutorType = TypeParam;

  ExecutorType timer_executor;
  ExecutorType sub_executor;
  auto node = std::make_shared<rclcpp::Node>("my_node", "/ns");
  auto timer_callback = []() {};
  rclcpp::CallbackGroup::SharedPtr cb_grp = node->create_callback_group(
    rclcpp::CallbackGroupType::MutuallyExclusive, false);
  rclcpp::TimerBase::SharedPtr timer_ = node->create_wall_timer(
    2s, timer_callback, cb_grp);
  timer_executor.add_callback_group(cb_grp, node->get_node_base_interface());
  const rclcpp::QoS qos(10);
  auto options = rclcpp::SubscriptionOptions();
  auto callback = [](test_msgs::msg::Empty::ConstSharedPtr) {};
  rclcpp::CallbackGroup::SharedPtr cb_grp2 = node->create_callback_group(
    rclcpp::CallbackGroupType::MutuallyExclusive, false);
  options.callback_group = cb_grp2;
  auto subscription =
    node->create_subscription<test_msgs::msg::Empty>("topic_name", qos, callback, options);
  sub_executor.add_callback_group(cb_grp2, node->get_node_base_interface());
  ASSERT_EQ(sub_executor.get_all_callback_groups().size(), 1u);
  ASSERT_EQ(timer_executor.get_all_callback_groups().size(), 1u);
  auto timer2_callback = []() {};
  rclcpp::CallbackGroup::SharedPtr cb_grp3 = node->create_callback_group(
    rclcpp::CallbackGroupType::MutuallyExclusive, false);
  rclcpp::TimerBase::SharedPtr timer2 = node->create_wall_timer(
    2s, timer2_callback, cb_grp3);
  sub_executor.add_node(node);
  ASSERT_EQ(sub_executor.get_all_callback_groups().size(), 2u);
  timer_executor.add_callback_group(cb_grp3, node->get_node_base_interface());
  ASSERT_EQ(timer_executor.get_all_callback_groups().size(), 2u);
}

/*
 * Test callback groups from one node to many executors.
 * A subscriber on a new executor with a callback group not received a message
 * because the executor can't be triggered while a subscriber created, see
 * https://github.com/ros2/rclcpp/issues/1611
*/
TYPED_TEST(TestAddCallbackGroupsToExecutorStable, subscriber_triggered_to_receive_message)
{
  using ExecutorType = TypeParam;

  auto node = std::make_shared<rclcpp::Node>("my_node", "/ns");

  // create a thread running an executor with a new callback group for a coming subscriber
  rclcpp::CallbackGroup::SharedPtr cb_grp = node->create_callback_group(
    rclcpp::CallbackGroupType::MutuallyExclusive, false);
  ExecutorType cb_grp_executor;

  std::promise<bool> received_message_promise;
  auto received_message_future = received_message_promise.get_future();
  rclcpp::FutureReturnCode return_code = rclcpp::FutureReturnCode::TIMEOUT;
  std::thread cb_grp_thread = std::thread(
    [&cb_grp, &node, &cb_grp_executor, &received_message_future, &return_code]() {
      cb_grp_executor.add_callback_group(cb_grp, node->get_node_base_interface());
      return_code = cb_grp_executor.spin_until_future_complete(received_message_future, 10s);
    });

  // expect the subscriber to receive a message
  auto sub_callback = [&received_message_promise](test_msgs::msg::Empty::ConstSharedPtr) {
      received_message_promise.set_value(true);
    };

  std::promise<void> timer_promise;
  // create a subscription using the 'cb_grp' callback group
  rclcpp::QoS qos = rclcpp::QoS(1).reliable();
  auto options = rclcpp::SubscriptionOptions();
  options.callback_group = cb_grp;
  rclcpp::Subscription<test_msgs::msg::Empty>::SharedPtr subscription =
    node->create_subscription<test_msgs::msg::Empty>("topic_name", qos, sub_callback, options);
  // create a publisher to send data
  rclcpp::Publisher<test_msgs::msg::Empty>::SharedPtr publisher =
    node->create_publisher<test_msgs::msg::Empty>("topic_name", qos);
  auto timer_callback =
    [&publisher, &timer_promise]() {
      if (publisher->get_subscription_count() == 0) {
        // If discovery hasn't happened yet, get out.
        return;
      }
      publisher->publish(test_msgs::msg::Empty());
      timer_promise.set_value();
    };

  // Another executor to run the timer with a callback
  ExecutorType timer_executor;

  rclcpp::TimerBase::SharedPtr timer = node->create_wall_timer(100ms, timer_callback);
  timer_executor.add_node(node);
  auto future = timer_promise.get_future();
  timer_executor.spin_until_future_complete(future);
  cb_grp_thread.join();

  ASSERT_EQ(rclcpp::FutureReturnCode::SUCCESS, return_code);
  EXPECT_TRUE(received_message_future.get());
}

/*
 * Test callback group created after spin.
 * A subscriber with a new callback group that created after executor spin not received a message
 * because the executor can't be triggered while a subscriber created, see
 * https://github.com/ros2/rclcpp/issues/2067
*/
TYPED_TEST(TestAddCallbackGroupsToExecutorStable, callback_group_create_after_spin)
{
  using ExecutorType = TypeParam;

  auto node = std::make_shared<rclcpp::Node>("my_node", "/ns");

  // create a publisher to send data
  rclcpp::QoS qos = rclcpp::QoS(1).reliable().transient_local();
  rclcpp::Publisher<test_msgs::msg::Empty>::SharedPtr publisher =
    node->create_publisher<test_msgs::msg::Empty>("topic_name", qos);
  publisher->publish(test_msgs::msg::Empty());

  // create a thread running an executor
  ExecutorType executor;
  executor.add_node(node);
  std::promise<bool> received_message_promise;
  auto received_message_future = received_message_promise.get_future();
  rclcpp::FutureReturnCode return_code = rclcpp::FutureReturnCode::TIMEOUT;
  std::thread executor_thread = std::thread(
    [&executor, &received_message_future, &return_code]() {
      return_code = executor.spin_until_future_complete(received_message_future, 5s);
    });

  // to create a callback group after spin
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  rclcpp::CallbackGroup::SharedPtr cb_grp = node->create_callback_group(
    rclcpp::CallbackGroupType::MutuallyExclusive);

  // expect the subscriber to receive a message
  auto sub_callback = [&received_message_promise](test_msgs::msg::Empty::ConstSharedPtr) {
      received_message_promise.set_value(true);
    };
  // create a subscription using the `cb_grp` callback group
  auto options = rclcpp::SubscriptionOptions();
  options.callback_group = cb_grp;
  rclcpp::Subscription<test_msgs::msg::Empty>::SharedPtr subscription =
    node->create_subscription<test_msgs::msg::Empty>("topic_name", qos, sub_callback, options);

  executor_thread.join();
  ASSERT_EQ(rclcpp::FutureReturnCode::SUCCESS, return_code);
  EXPECT_TRUE(received_message_future.get());
}

/*
 * Test removing callback group from executor that its not associated with.
 */
TYPED_TEST(TestAddCallbackGroupsToExecutor, remove_callback_group)
{
  using ExecutorType = TypeParam;

  ExecutorType executor;
  auto node = std::make_shared<rclcpp::Node>("my_node", "/ns");
  auto timer_callback = []() {};
  rclcpp::CallbackGroup::SharedPtr cb_grp = node->create_callback_group(
    rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::TimerBase::SharedPtr timer_ = node->create_wall_timer(
    2s, timer_callback, cb_grp);
  EXPECT_THROW(
    executor.remove_callback_group(cb_grp),
    std::exception);
  executor.add_callback_group(cb_grp, node->get_node_base_interface());
  EXPECT_NO_THROW(executor.remove_callback_group(cb_grp));
  EXPECT_THROW(
    executor.remove_callback_group(cb_grp),
    std::exception);
}
