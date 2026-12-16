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
#include <mutex>
#include <stdexcept>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/create_generic_client.hpp"
#include "rclcpp_action/generic_client.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

#include "test_msgs/action/fibonacci.hpp"

using namespace std::chrono_literals;
using Fibonacci = test_msgs::action::Fibonacci;
using ServerGoalHandle = rclcpp_action::ServerGoalHandle<Fibonacci>;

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

class TestShutdownCallbacks : public ::testing::Test
{
protected:
  using Client = rclcpp_action::Client<Fibonacci>;

  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    node_ = std::make_shared<rclcpp::Node>("test_shutdown_callbacks", "/ns");
    group_ = node_->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    server_ = rclcpp_action::create_server<Fibonacci>(
      node_, "fibonacci",
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const Fibonacci::Goal>) {
        ++goal_count_;
        if (on_goal_) {
          on_goal_();
        }
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [this](std::shared_ptr<ServerGoalHandle>) {
        ++cancel_count_;
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](std::shared_ptr<ServerGoalHandle> handle) {
        std::lock_guard<std::mutex> lock(mutex_);
        goal_ = handle;
        ++accepted_count_;
      }, rcl_action_server_get_default_options(), group_);
    client_ = rclcpp_action::create_client<Fibonacci>(node_, "fibonacci", group_);
    executor_ = std::make_shared<rclcpp::executors::MultiThreadedExecutor>(
      rclcpp::ExecutorOptions(), 4);
    executor_->add_node(node_);
    thread_ = std::thread([this]() {executor_->spin();});
    ASSERT_TRUE(client_->wait_for_action_server(10s));
  }

  void TearDown() override
  {
    wait_until([this]() {return executor_->is_spinning();});
    executor_->cancel();
    thread_.join();
    goal_.reset();
    client_.reset();
    server_.reset();
    executor_.reset();
    group_.reset();
    node_.reset();
    rclcpp::shutdown();
  }

  std::shared_ptr<ServerGoalHandle> server_goal()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return goal_;
  }

  template<typename FutureT>
  auto get(FutureT future)
  {
    if (future.wait_for(10s) != std::future_status::ready) {
      throw std::runtime_error("timeout while waiting for a future");
    }
    return future.get();
  }

  Client::GoalHandle::SharedPtr send_accepted_goal(
    const Client::SendGoalOptions & options = Client::SendGoalOptions())
  {
    const int expected = accepted_count_.load() + 1;
    auto handle = get(client_->async_send_goal(Fibonacci::Goal(), options));
    EXPECT_NE(nullptr, handle);
    EXPECT_TRUE(wait_until([&]() {return accepted_count_.load() == expected;}));
    return handle;
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::CallbackGroup::SharedPtr group_;
  rclcpp_action::Server<Fibonacci>::SharedPtr server_;
  Client::SharedPtr client_;
  rclcpp::executors::MultiThreadedExecutor::SharedPtr executor_;
  std::thread thread_;

  std::function<void()> on_goal_;
  std::atomic<int> goal_count_{0};
  std::atomic<int> cancel_count_{0};
  std::atomic<int> accepted_count_{0};
  std::mutex mutex_;
  std::shared_ptr<ServerGoalHandle> goal_;
};

TEST_F(TestShutdownCallbacks, server_waits_for_whole_goal_request)
{
  BlockingCallback callback;
  on_goal_ = [&]() {callback();};
  auto first = client_->async_send_goal(Fibonacci::Goal());
  int accepted_on_return = -1;
  expect_shutdown_waits(
    callback, [&]() {
      const bool finished = server_->shutdown_callbacks();
      accepted_on_return = accepted_count_.load();
      return finished;
    });
  // The goal callback accepted the goal, so the accepted callback must have been called as well
  EXPECT_EQ(1, accepted_on_return);
  EXPECT_NE(nullptr, get(first));
}

TEST_F(TestShutdownCallbacks, server_rejects_after_shutdown)
{
  auto handle = send_accepted_goal();
  EXPECT_TRUE(server_->shutdown_callbacks());

  EXPECT_EQ(nullptr, get(client_->async_send_goal(Fibonacci::Goal())));
  EXPECT_EQ(1, goal_count_.load());

  auto cancel_response = get(client_->async_cancel_goal(handle));
  EXPECT_TRUE(cancel_response->goals_canceling.empty());
  EXPECT_EQ(0, cancel_count_.load());

  // Results of accepted goals are still delivered
  auto result = client_->async_get_result(handle);
  server_goal()->succeed(std::make_shared<Fibonacci::Result>());
  EXPECT_EQ(rclcpp_action::ResultCode::SUCCEEDED, get(result).code);
}

TEST_F(TestShutdownCallbacks, server_from_own_callback)
{
  on_goal_ = [this]() {EXPECT_FALSE(server_->shutdown_callbacks());};
  send_accepted_goal();
  EXPECT_EQ(nullptr, get(client_->async_send_goal(Fibonacci::Goal())));
  EXPECT_EQ(1, goal_count_.load());
}

TEST_F(TestShutdownCallbacks, client_waits_for_feedback)
{
  BlockingCallback callback;
  Client::SendGoalOptions options;
  options.feedback_callback =
    [&](Client::GoalHandle::SharedPtr, const std::shared_ptr<const Fibonacci::Feedback>) {
      callback();
    };
  auto handle = send_accepted_goal(options);
  server_goal()->publish_feedback(std::make_shared<Fibonacci::Feedback>());
  expect_shutdown_waits(callback, [&]() {return client_->shutdown_callbacks();});

  server_goal()->publish_feedback(std::make_shared<Fibonacci::Feedback>());
  std::this_thread::sleep_for(200ms);
  EXPECT_EQ(1, callback.started.load());
}

TEST_F(TestShutdownCallbacks, client_futures_complete_after_shutdown)
{
  std::atomic<int> count{0};
  Client::SendGoalOptions options;
  options.goal_response_callback = [&](Client::GoalHandle::SharedPtr) {++count;};
  options.result_callback = [&](const Client::WrappedResult &) {++count;};
  EXPECT_TRUE(client_->shutdown_callbacks());

  auto handle = send_accepted_goal(options);
  auto result = client_->async_get_result(handle);
  auto cancel = client_->async_cancel_goal(
    handle, [&](Client::CancelResponse::SharedPtr) {++count;});
  EXPECT_EQ(1u, get(cancel)->goals_canceling.size());
  server_goal()->canceled(std::make_shared<Fibonacci::Result>());
  EXPECT_EQ(rclcpp_action::ResultCode::CANCELED, get(result).code);
  std::this_thread::sleep_for(50ms);
  EXPECT_EQ(0, count.load());
}

TEST_F(TestShutdownCallbacks, client_from_own_callback)
{
  std::atomic<int> count{0};
  Client::SendGoalOptions options;
  options.goal_response_callback = [&](Client::GoalHandle::SharedPtr) {
      EXPECT_FALSE(client_->shutdown_callbacks());
      ++count;
    };
  options.result_callback = [&](const Client::WrappedResult &) {++count;};
  auto handle = send_accepted_goal(options);
  ASSERT_TRUE(wait_until([&]() {return count.load() == 1;}));
  // The result was requested after the goal response callback returned
  ASSERT_TRUE(wait_until([&]() {return handle->is_result_aware();}));
  // Get the future first, the client forgets the goal as soon as it received the result
  auto result = client_->async_get_result(handle);
  server_goal()->succeed(std::make_shared<Fibonacci::Result>());
  EXPECT_EQ(rclcpp_action::ResultCode::SUCCEEDED, get(result).code);
  EXPECT_EQ(1, count.load());
}

TEST_F(TestShutdownCallbacks, generic_client)
{
  using GenericClient = rclcpp_action::GenericClient;
  auto client = rclcpp_action::create_generic_client(
    node_, "fibonacci", "test_msgs/action/Fibonacci", group_);
  ASSERT_TRUE(client->wait_for_action_server(10s));
  std::atomic<int> count{0};
  BlockingCallback callback;
  GenericClient::SendGoalOptions options;
  options.goal_response_callback =
    [&](rclcpp_action::GenericClientGoalHandle::SharedPtr) {++count;};
  options.feedback_callback =
    [&](rclcpp_action::GenericClientGoalHandle::SharedPtr, const void *) {callback();};
  options.result_callback = [&](const GenericClient::WrappedResult &) {++count;};

  Fibonacci::Impl::SendGoalService::Request request;
  request.goal_id.uuid[0] = 1;
  auto handle = get(client->async_send_goal(&request, options));
  ASSERT_NE(nullptr, handle);
  ASSERT_TRUE(wait_until([&]() {return accepted_count_.load() == 1 && count.load() == 1;}));
  server_goal()->publish_feedback(std::make_shared<Fibonacci::Feedback>());
  expect_shutdown_waits(callback, [&]() {return client->shutdown_callbacks();});

  auto cancel = client->async_cancel_goal(
    handle, [&](GenericClient::CancelResponse::SharedPtr) {++count;});
  EXPECT_EQ(1u, get(cancel)->goals_canceling.size());
  auto result = client->async_get_result(handle);
  server_goal()->canceled(std::make_shared<Fibonacci::Result>());
  EXPECT_EQ(
    rclcpp_action::GenericClientGoalHandle::ResultCode::CANCELED, get(result).code);

  request.goal_id.uuid[0] = 2;
  EXPECT_NE(nullptr, get(client->async_send_goal(&request, options)));
  std::this_thread::sleep_for(50ms);
  EXPECT_EQ(1, count.load());
  EXPECT_EQ(1, callback.started.load());
}
