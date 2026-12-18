// Copyright 2026 Open Source Robotics Foundation, Inc.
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
#include <stdexcept>
#include <string>
#include <thread>

#include "rclcpp/detail/callback_gate.hpp"
#include "rclcpp/rclcpp.hpp"

#include "rcpputils/compile_warnings.hpp"

#include "test_msgs/msg/empty.hpp"
#include "test_msgs/srv/empty.hpp"

using namespace std::chrono_literals;
using Empty = test_msgs::srv::Empty;

namespace
{
bool wait_until(const std::function<bool()> & condition, std::chrono::nanoseconds timeout = 10s)
{
  const auto end = std::chrono::steady_clock::now() + timeout;
  while (!condition()) {
    if (std::chrono::steady_clock::now() > end) {
      return false;
    }
    std::this_thread::sleep_for(1ms);
  }
  return true;
}

/// Callback body that blocks until released, and records how often it ran
struct BlockingCallback
{
  void operator()()
  {
    ++started;
    wait_until([this]() {return released.load();});
    ++finished;
  }

  std::atomic<int> started{0};
  std::atomic<int> finished{0};
  std::atomic<bool> released{false};
};

/// Check that shutdown blocks until the running callback is finished
void expect_shutdown_waits(BlockingCallback & callback, const std::function<bool()> & shutdown)
{
  ASSERT_TRUE(wait_until([&]() {return callback.started.load() > 0;}));
  int finished_on_return = -1;
  auto result = std::async(
    std::launch::async, [&]() {
      EXPECT_TRUE(shutdown());
      finished_on_return = callback.finished.load();
    });
  EXPECT_EQ(std::future_status::timeout, result.wait_for(100ms));
  EXPECT_EQ(0, callback.finished.load());
  callback.released = true;
  result.get();
  EXPECT_EQ(callback.started.load(), finished_on_return);
}
}  // namespace

TEST(TestCallbackGate, close_and_open)
{
  rclcpp::detail::CallbackGate gate;
  EXPECT_TRUE(gate.is_open());
  EXPECT_TRUE(static_cast<bool>(gate.try_enter()));
  EXPECT_TRUE(gate.close());
  EXPECT_FALSE(gate.is_open());
  EXPECT_FALSE(static_cast<bool>(gate.try_enter()));
  gate.open();
  EXPECT_TRUE(gate.is_open());
  EXPECT_TRUE(static_cast<bool>(gate.try_enter()));
}

TEST(TestCallbackGate, shutdown_is_permanent)
{
  rclcpp::detail::CallbackGate gate;
  EXPECT_TRUE(gate.shutdown());
  gate.open();
  EXPECT_FALSE(gate.is_open());
  EXPECT_TRUE(gate.close());
  gate.open();
  EXPECT_FALSE(gate.is_open());
}

TEST(TestCallbackGate, nested_execution_and_close_from_execution)
{
  rclcpp::detail::CallbackGate gate;
  auto outer = gate.try_enter();
  ASSERT_TRUE(static_cast<bool>(outer));
  {
    auto inner = gate.try_enter();
    EXPECT_TRUE(static_cast<bool>(inner));
  }
  EXPECT_FALSE(gate.close());  // must not deadlock
  EXPECT_FALSE(static_cast<bool>(gate.try_enter()));
}

TEST(TestCallbackGate, execution_finishes_on_exception)
{
  rclcpp::detail::CallbackGate gate;
  EXPECT_THROW(
  {
    const auto execution = gate.try_enter();
    throw std::runtime_error("from callback");
  }, std::runtime_error);
  std::async(std::launch::async, [&gate]() {gate.close();}).get();
}

TEST(TestCallbackGate, parallel_executions_close_each_other)
{
  rclcpp::detail::CallbackGate gate;
  std::atomic<int> entered{0};
  auto body = [&]() {
      const auto execution = gate.try_enter();
      ASSERT_TRUE(static_cast<bool>(execution));
      ++entered;
      ASSERT_TRUE(wait_until([&]() {return entered.load() == 2;}));
      EXPECT_FALSE(gate.close());
    };
  std::thread first(body);
  std::thread second(body);
  first.join();
  second.join();
}

class TestShutdownCallbacks : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    node_ = std::make_shared<rclcpp::Node>("test_shutdown_callbacks", "/ns");
    group_ = node_->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    executor_ = std::make_shared<rclcpp::executors::MultiThreadedExecutor>(
      rclcpp::ExecutorOptions(), 4);
    executor_->add_node(node_);
  }

  void TearDown() override
  {
    stop();
    executor_.reset();
    group_.reset();
    node_.reset();
    rclcpp::shutdown();
  }

  void spin()
  {
    thread_ = std::thread([this]() {executor_->spin();});
  }

  void stop()
  {
    if (thread_.joinable()) {
      // Don't cancel before spin was started
      wait_until([this]() {return executor_->is_spinning();});
      executor_->cancel();
      thread_.join();
    }
  }

  rclcpp::Client<Empty>::SharedPtr create_connected_client()
  {
    auto client = node_->create_client<Empty>("service", rclcpp::ServicesQoS(), group_);
    EXPECT_TRUE(client->wait_for_service(10s));
    return client;
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp::executors::MultiThreadedExecutor::SharedPtr executor_;
  std::thread thread_;
};

TEST_F(TestShutdownCallbacks, timer_waits)
{
  BlockingCallback callback;
  auto timer = node_->create_wall_timer(1ms, [&]() {callback();});
  spin();
  expect_shutdown_waits(callback, [&]() {return timer->shutdown_callbacks();});

  const int count = callback.started.load();
  std::this_thread::sleep_for(50ms);
  EXPECT_EQ(count, callback.started.load());
  stop();
}

TEST_F(TestShutdownCallbacks, timer_shutdown_between_call_and_execute)
{
  int count = 0;
  auto timer = node_->create_wall_timer(1ms, [&count]() {++count;});
  ASSERT_TRUE(wait_until([&]() {return timer->is_ready();}));
  auto data = timer->call();
  ASSERT_NE(nullptr, data);
  timer->cancel();
  EXPECT_TRUE(timer->shutdown_callbacks());
  timer->execute_callback(data);
  EXPECT_EQ(0, count);
}

TEST_F(TestShutdownCallbacks, timer_from_own_callback)
{
  std::atomic<int> count{0};
  rclcpp::TimerBase::SharedPtr timer;
  timer = node_->create_wall_timer(
    1ms, [&]() {
      EXPECT_FALSE(timer->shutdown_callbacks());
      ++count;
    });
  spin();
  ASSERT_TRUE(wait_until([&]() {return count.load() == 1;}));
  std::this_thread::sleep_for(50ms);
  EXPECT_EQ(1, count.load());
  // From the outside, the call waits and reports that the callback is gone
  EXPECT_TRUE(timer->shutdown_callbacks());
  stop();
}

TEST_F(TestShutdownCallbacks, service_waits_and_drops)
{
  BlockingCallback callback;
  auto service = node_->create_service<Empty>(
    "service", [&](Empty::Request::SharedPtr, Empty::Response::SharedPtr) {callback();},
    rclcpp::ServicesQoS(), group_);
  auto client = create_connected_client();
  spin();
  auto first = client->async_send_request(std::make_shared<Empty::Request>());
  expect_shutdown_waits(callback, [&]() {return service->shutdown_callbacks();});
  EXPECT_EQ(std::future_status::ready, first.wait_for(10s));

  auto dropped = client->async_send_request(std::make_shared<Empty::Request>());
  EXPECT_EQ(std::future_status::timeout, dropped.wait_for(200ms));
  EXPECT_EQ(1, callback.started.load());
  stop();
}

TEST_F(TestShutdownCallbacks, service_callbacks_still_run_in_parallel)
{
  std::atomic<int> active{0};
  std::atomic<int> met{0};
  auto service = node_->create_service<Empty>(
    "service", [&](Empty::Request::SharedPtr, Empty::Response::SharedPtr) {
      ++active;
      if (wait_until([&]() {return active.load() == 2;})) {
        ++met;
      }
    }, rclcpp::ServicesQoS(), group_);
  auto client = create_connected_client();
  spin();
  auto first = client->async_send_request(std::make_shared<Empty::Request>());
  auto second = client->async_send_request(std::make_shared<Empty::Request>());
  EXPECT_EQ(std::future_status::ready, first.wait_for(20s));
  EXPECT_EQ(std::future_status::ready, second.wait_for(20s));
  EXPECT_EQ(2, met.load());
  stop();
}

TEST_F(TestShutdownCallbacks, service_on_new_request_callback)
{
  std::atomic<size_t> count{0};
  auto service = node_->create_service<Empty>(
    "service", [](Empty::Request::SharedPtr, Empty::Response::SharedPtr) {});
  service->set_on_new_request_callback([&count](size_t n) {count += n;});
  auto client = create_connected_client();
  client->async_send_request(std::make_shared<Empty::Request>());
  ASSERT_TRUE(wait_until([&]() {return count.load() == 1;}));

  EXPECT_TRUE(service->shutdown_callbacks());
  client->async_send_request(std::make_shared<Empty::Request>());
  std::this_thread::sleep_for(200ms);
  EXPECT_EQ(1u, count.load());
}

TEST_F(TestShutdownCallbacks, generic_service)
{
  BlockingCallback callback;
  auto service = node_->create_generic_service(
    "service", "test_msgs/srv/Empty",
    [&](rclcpp::GenericService::SharedRequest, rclcpp::GenericService::SharedResponse) {
      callback();
    }, rclcpp::ServicesQoS(), group_);
  auto client = create_connected_client();
  spin();
  auto first = client->async_send_request(std::make_shared<Empty::Request>());
  expect_shutdown_waits(callback, [&]() {return service->shutdown_callbacks();});
  EXPECT_EQ(std::future_status::ready, first.wait_for(10s));
  auto dropped = client->async_send_request(std::make_shared<Empty::Request>());
  EXPECT_EQ(std::future_status::timeout, dropped.wait_for(200ms));
  EXPECT_EQ(1, callback.started.load());
  stop();
}

TEST_F(TestShutdownCallbacks, client)
{
  auto service = node_->create_service<Empty>(
    "service", [](Empty::Request::SharedPtr, Empty::Response::SharedPtr) {});
  auto client = create_connected_client();
  BlockingCallback callback;
  auto on_response = [&](rclcpp::Client<Empty>::SharedFuture) {callback();};
  auto on_response_with_request =
    [&](rclcpp::Client<Empty>::SharedFutureWithRequest) {callback();};
  spin();
  client->async_send_request(std::make_shared<Empty::Request>(), on_response);
  expect_shutdown_waits(callback, [&]() {return client->shutdown_callbacks();});

  // The futures must still become ready
  auto second = client->async_send_request(std::make_shared<Empty::Request>(), on_response);
  EXPECT_EQ(std::future_status::ready, second.wait_for(10s));
  auto third = client->async_send_request(
    std::make_shared<Empty::Request>(), on_response_with_request);
  EXPECT_EQ(std::future_status::ready, third.wait_for(10s));
  auto fourth = client->async_send_request(std::make_shared<Empty::Request>());
  EXPECT_EQ(std::future_status::ready, fourth.wait_for(10s));
  stop();
  EXPECT_EQ(1, callback.started.load());
}

TEST_F(TestShutdownCallbacks, generic_client)
{
  auto service = node_->create_service<Empty>(
    "service", [](Empty::Request::SharedPtr, Empty::Response::SharedPtr) {});
  auto client = node_->create_generic_client(
    "service", "test_msgs/srv/Empty", rclcpp::ServicesQoS(), group_);
  ASSERT_TRUE(client->wait_for_service(10s));
  BlockingCallback callback;
  auto on_response = [&](rclcpp::GenericClient::SharedFuture) {callback();};
  Empty::Request request;
  spin();
  client->async_send_request(&request, on_response);
  expect_shutdown_waits(callback, [&]() {return client->shutdown_callbacks();});
  auto second = client->async_send_request(&request, on_response);
  EXPECT_EQ(std::future_status::ready, second.wait_for(10s));
  stop();
  EXPECT_EQ(1, callback.started.load());
}

TEST_F(TestShutdownCallbacks, publisher_events)
{
  BlockingCallback callback;
  rclcpp::PublisherOptions options;
  options.event_callbacks.matched_callback = [&](rclcpp::MatchedInfo &) {callback();};
  auto publisher = node_->create_publisher<test_msgs::msg::Empty>("topic", 10, options);
  if (publisher->get_event_handlers().count(RCL_PUBLISHER_MATCHED) == 0) {
    GTEST_SKIP() << "the RMW doesn't support matched events";
  }
  auto subscribe = [this]() {
      return node_->create_subscription<test_msgs::msg::Empty>(
        "topic", 10, [](test_msgs::msg::Empty::ConstSharedPtr) {});
    };
  spin();
  auto first = subscribe();
  expect_shutdown_waits(callback, [&]() {return publisher->shutdown_callbacks();});
  auto second = subscribe();
  ASSERT_TRUE(wait_until([&]() {return publisher->get_subscription_count() == 2u;}));
  std::this_thread::sleep_for(100ms);
  EXPECT_EQ(1, callback.started.load());
  stop();
}

TEST_F(TestShutdownCallbacks, from_own_event_callback)
{
  std::atomic<int> count{0};
  rclcpp::SubscriptionOptions sub_options;
  rclcpp::Subscription<test_msgs::msg::Empty>::SharedPtr subscription;
  sub_options.event_callbacks.matched_callback = [&](rclcpp::MatchedInfo &) {
      EXPECT_FALSE(subscription->shutdown_callbacks());
      ++count;
    };
  rclcpp::PublisherOptions pub_options;
  rclcpp::Publisher<test_msgs::msg::Empty>::SharedPtr publisher;
  pub_options.event_callbacks.matched_callback = [&](rclcpp::MatchedInfo &) {
      EXPECT_FALSE(publisher->shutdown_callbacks());
      ++count;
    };
  subscription = node_->create_subscription<test_msgs::msg::Empty>(
    "topic", 10, [](test_msgs::msg::Empty::ConstSharedPtr) {}, sub_options);
  publisher = node_->create_publisher<test_msgs::msg::Empty>("topic", 10, pub_options);
  if (subscription->get_event_handlers().count(RCL_SUBSCRIPTION_MATCHED) == 0) {
    GTEST_SKIP() << "the RMW doesn't support matched events";
  }
  spin();
  EXPECT_TRUE(wait_until([&]() {return count.load() == 2;}));
  stop();
}

/// Subscriptions, parametrized with the use of intra-process communication
class TestShutdownSubscriptionCallbacks
  : public TestShutdownCallbacks, public ::testing::WithParamInterface<bool>
{
protected:
  using Msg = test_msgs::msg::Empty;

  void create(const std::function<void()> & callback)
  {
    const auto ipc = GetParam() ?
      rclcpp::IntraProcessSetting::Enable : rclcpp::IntraProcessSetting::Disable;
    rclcpp::SubscriptionOptions sub_options;
    sub_options.use_intra_process_comm = ipc;
    sub_options.callback_group = group_;
    subscription_ = node_->create_subscription<Msg>(
      "topic", 10, [callback](Msg::ConstSharedPtr) {callback();}, sub_options);
    rclcpp::PublisherOptions pub_options;
    pub_options.use_intra_process_comm = ipc;
    publisher_ = node_->create_publisher<Msg>("topic", 10, pub_options);
    ASSERT_TRUE(
      wait_until(
        [this]() {
          return publisher_->get_subscription_count() == 1u &&
                 subscription_->get_publisher_count() == 1u;
        }));
  }

  void TearDown() override
  {
    stop();
    publisher_.reset();
    subscription_.reset();
    TestShutdownCallbacks::TearDown();
  }

  rclcpp::Subscription<Msg>::SharedPtr subscription_;
  rclcpp::Publisher<Msg>::SharedPtr publisher_;
};

TEST_P(TestShutdownSubscriptionCallbacks, run_in_parallel_in_reentrant_group)
{
  std::atomic<int> active{0};
  std::atomic<int> done{0};
  std::atomic<int> met{0};
  create(
    [&]() {
      ++active;
      if (wait_until([&]() {return active.load() == 2;}, 5s)) {
        ++met;
      }
      ++done;
    });
  spin();
  publisher_->publish(Msg());
  publisher_->publish(Msg());
  EXPECT_TRUE(wait_until([&]() {return done.load() == 2;}, 20s));
  // Both callbacks must have seen each other while running
  EXPECT_EQ(2, met.load());
  stop();
}

TEST_P(TestShutdownSubscriptionCallbacks, waits_for_all_parallel_callbacks)
{
  BlockingCallback callback;
  create([&]() {callback();});
  spin();
  publisher_->publish(Msg());
  publisher_->publish(Msg());
  ASSERT_TRUE(wait_until([&]() {return callback.started.load() == 2;}));
  expect_shutdown_waits(callback, [&]() {return subscription_->shutdown_callbacks();});

  publisher_->publish(Msg());
  std::this_thread::sleep_for(100ms);
  EXPECT_EQ(2, callback.started.load());

  RCPPUTILS_DEPRECATION_WARNING_OFF_START
  // The shutdown is permanent
  subscription_->enable_callbacks();
  RCPPUTILS_DEPRECATION_WARNING_OFF_STOP
  publisher_->publish(Msg());
  std::this_thread::sleep_for(100ms);
  EXPECT_EQ(2, callback.started.load());
  stop();
}

TEST_P(TestShutdownSubscriptionCallbacks, parallel_callbacks_shut_down_their_subscription)
{
  std::atomic<int> active{0};
  std::atomic<int> done{0};
  create(
    [&]() {
      ++active;
      wait_until([&]() {return active.load() == 2;}, 5s);
      EXPECT_FALSE(subscription_->shutdown_callbacks());
      ++done;
    });
  spin();
  publisher_->publish(Msg());
  publisher_->publish(Msg());
  EXPECT_TRUE(wait_until([&]() {return done.load() == 2;}, 20s));
  stop();
}

INSTANTIATE_TEST_SUITE_P(
  InterAndIntraProcess, TestShutdownSubscriptionCallbacks, ::testing::Bool(),
  [](const ::testing::TestParamInfo<bool> & info) {
    return info.param ? "intra_process" : "inter_process";
  });
