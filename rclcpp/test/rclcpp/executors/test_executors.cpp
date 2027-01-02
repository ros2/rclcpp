// Copyright 2017 Open Source Robotics Foundation, Inc.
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

/**
 * This test checks all implementations of rclcpp::executor to check they pass they basic API
 * tests. Anything specific to any executor in particular should go in a separate test file.
 */

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <future>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <vector>

#include "rcl/time.h"

#include "rclcpp/context.hpp"
#include "rclcpp/executor_options.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/node_options.hpp"
#include "rclcpp/qos.hpp"
#include "rclcpp/subscription.hpp"
#include "rclcpp/time_source.hpp"
#include "rclcpp/utilities.hpp"

#include "test_msgs/msg/empty.hpp"

#include "./executor_types.hpp"
#include "./test_executors_fixture.hpp"

using namespace std::chrono_literals;

TYPED_TEST_SUITE(TestExecutors, ExecutorTypes, ExecutorTypeNames);

// Make sure that executors detach from nodes when destructing
TYPED_TEST(TestExecutors, detachOnDestruction)
{
  using ExecutorType = TypeParam;
  {
    ExecutorType executor;
    executor.add_node(this->node);
  }
  {
    ExecutorType executor;
    EXPECT_NO_THROW(executor.add_node(this->node));
  }
}

// Make sure that the executor can automatically remove expired nodes correctly
TYPED_TEST(TestExecutors, addTemporaryNode) {
  using ExecutorType = TypeParam;
  ExecutorType executor;

  {
    // Let node go out of scope before executor.spin()
    auto node = std::make_shared<rclcpp::Node>("temporary_node");
    executor.add_node(node);
  }

  // Sleep for a short time to verify executor.spin() is going, and didn't throw.
  std::thread spinner([&]() {EXPECT_NO_THROW(executor.spin());});

  std::this_thread::sleep_for(50ms);
  executor.cancel();
  spinner.join();
}

// Make sure that a spinning empty executor can be cancelled
TYPED_TEST(TestExecutors, emptyExecutor)
{
  using ExecutorType = TypeParam;
  ExecutorType executor;
  std::thread spinner([&]() {EXPECT_NO_THROW(executor.spin());});
  std::this_thread::sleep_for(50ms);
  executor.cancel();
  spinner.join();
}

// Check executor throws properly if the same node is added a second time
TYPED_TEST(TestExecutors, addNodeTwoExecutors)
{
  using ExecutorType = TypeParam;
  ExecutorType executor1;
  ExecutorType executor2;
  EXPECT_NO_THROW(executor1.add_node(this->node));
  EXPECT_THROW(executor2.add_node(this->node), std::runtime_error);
  executor1.remove_node(this->node, true);
}

// This test verifies that the add_node operation is robust wrt race conditions.
// It's mostly meant to prevent regressions in the events-executor, but the operation should be
// thread-safe in all executor implementations.
// The initial implementation of the events-executor contained a bug where the executor
// would end up in an inconsistent state and stop processing interrupt/shutdown notifications.
// Manually adding a node to the executor results in a) producing a notify waitable event
// and b) refreshing the executor collections.
// The inconsistent state would happen if the event was processed before the collections were
// finished to be refreshed: the executor would pick up the event but be unable to process it.
// This would leave the `entities_need_rebuild_` flag to true, preventing additional
// notify waitable events to be pushed.
// The behavior is observable only under heavy load, so this test spawns several worker
// threads. Due to the nature of the bug, this test may still succeed even if the
// bug is present. However repeated runs will show its flakiness nature and indicate
// an eventual regression.
TYPED_TEST(TestExecutors, testRaceConditionAddNode)
{
  using ExecutorType = TypeParam;

  // Spawn some threads to do some heavy work
#ifdef _WIN32
  // With 5 threads per core, this test takes 20 to 30 seconds per executor on Windows and starves
  // the tests of other packages running at the same time.
  const size_t stress_thread_count = std::thread::hardware_concurrency();
#else
  const size_t stress_thread_count = 5 * std::thread::hardware_concurrency();
#endif
  std::atomic<bool> should_cancel = false;
  std::vector<std::thread> stress_threads;
  for (size_t i = 0; i < stress_thread_count; i++) {
    stress_threads.emplace_back(
      [&should_cancel, i]() {
        // This is just some arbitrary heavy work
        volatile size_t total = 0;
        for (size_t k = 0; k < 549528914167; k++) {
          if (should_cancel) {
            break;
          }
          total = total + k * (i + 42);
          (void)total;
        }
      });
  }

  // Create an executor
  ExecutorType executor;
  // Start spinning
  auto executor_thread = std::thread(
    [&executor]() {
      executor.spin();
    });
  // Add a node to the executor
  executor.add_node(this->node);

  // Cancel the executor (make sure that it's already spinning first)
  while (!executor.is_spinning() && rclcpp::ok()) {
    continue;
  }
  executor.cancel();

  // Try to join the thread after cancelling the executor
  // This is the "test". We want to make sure that we can still cancel the executor
  // regardless of the presence of race conditions
  executor_thread.join();

  // The test is now completed: we can join the stress threads
  should_cancel = true;
  for (auto & t : stress_threads) {
    t.join();
  }
}

// Check that executors are correctly notified while they are spinning
// we notify twice to ensure that the notify waitable is still working
// after the first notification
TYPED_TEST(TestExecutors, notifyTwiceWhileSpinning)
{
  using ExecutorType = TypeParam;

  // Create executor, add the node and start spinning
  ExecutorType executor;
  executor.add_node(this->node);
  std::thread spinner([&]() {executor.spin();});

  // Wait for executor to be spinning
  while (!executor.is_spinning()) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }

  // Create the first subscription while the executor is already spinning
  std::atomic<size_t> sub1_msg_count {0};
  auto sub1 = this->node->template create_subscription<test_msgs::msg::Empty>(
    this->publisher->get_topic_name(),
    rclcpp::QoS(10),
    [&sub1_msg_count](test_msgs::msg::Empty::ConstSharedPtr) {
      sub1_msg_count++;
    });

  // Wait for the subscription to be matched
  size_t tries = 10000;
  while (this->publisher->get_subscription_count() < 2 && tries-- > 0) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  ASSERT_EQ(this->publisher->get_subscription_count(), 2);

  // Publish a message and verify it's received
  this->publisher->publish(test_msgs::msg::Empty());
  auto start = std::chrono::steady_clock::now();
  while (sub1_msg_count == 0 && (std::chrono::steady_clock::now() - start) < 10s) {
    std::this_thread::sleep_for(1ms);
  }
  EXPECT_EQ(sub1_msg_count, 1u);

  // Create a second subscription while the executor is already spinning
  std::atomic<size_t> sub2_msg_count {0};
  auto sub2 = this->node->template create_subscription<test_msgs::msg::Empty>(
    this->publisher->get_topic_name(),
    rclcpp::QoS(10),
    [&sub2_msg_count](test_msgs::msg::Empty::ConstSharedPtr) {
      sub2_msg_count++;
    });

  // Wait for the subscription to be matched
  tries = 10000;
  while (this->publisher->get_subscription_count() < 3 && tries-- > 0) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  ASSERT_EQ(this->publisher->get_subscription_count(), 3);

  // Publish a message and verify it's received by both subscriptions
  this->publisher->publish(test_msgs::msg::Empty());
  start = std::chrono::steady_clock::now();
  while (
    (sub1_msg_count == 1 || sub2_msg_count == 0) &&
    (std::chrono::steady_clock::now() - start) < 10s)
  {
    std::this_thread::sleep_for(1ms);
  }
  EXPECT_EQ(sub1_msg_count, 2u);
  EXPECT_EQ(sub2_msg_count, 1u);

  // Cancel needs to be called before join, so that executor.spin() returns.
  executor.cancel();
  spinner.join();
}

// A ROS time timer created before the clock has started must not keep the shutdown of the
// executor's context from completing. The test runs on its own context, so the executor has
// to return from spin() on that context's shutdown alone.
TYPED_TEST(TestExecutors, shutdownCompletesWithRosTimeNotStarted)
{
  using ExecutorType = TypeParam;

  auto context = std::make_shared<rclcpp::Context>();
  context->init(0, nullptr);

  auto node = std::make_shared<rclcpp::Node>(
    "sim_time_node",
    rclcpp::NodeOptions().context(context).parameter_overrides({{"use_sim_time", true}}));
  auto clock = node->get_clock();
  ASSERT_FALSE(clock->started());
  auto timer = node->create_timer(100ms, []() {});

  rclcpp::ExecutorOptions options;
  options.context = context;
  ExecutorType executor(options);
  executor.add_node(node);

  auto spin_future = std::async(std::launch::async, [&executor]() {executor.spin();});
  while (!executor.is_spinning()) {
    std::this_thread::sleep_for(1ms);
  }
  // give the executor time to start waiting for the timer
  std::this_thread::sleep_for(100ms);

  auto shutdown_future = std::async(
    std::launch::async, [&context]() {context->shutdown("test");});
  if (shutdown_future.wait_for(5s) != std::future_status::ready) {
    ADD_FAILURE() << "context shutdown did not complete";
    // start the clock, so that a waiting timer thread wakes up and the test does not hang
    std::lock_guard<std::mutex> lock(clock->get_clock_mutex());
    EXPECT_EQ(RCL_RET_OK, rcl_set_ros_time_override(clock->get_clock_handle(), 1));
  }
  shutdown_future.get();
  EXPECT_EQ(spin_future.wait_for(5s), std::future_status::ready);
}

// Same setup, but spin is cancelled and the executor is destroyed while its context is still
// valid. Destroying the executor has to complete without the clock ever starting.
TYPED_TEST(TestExecutors, destructionCompletesWithRosTimeNotStarted)
{
  using ExecutorType = TypeParam;

  auto context = std::make_shared<rclcpp::Context>();
  context->init(0, nullptr);

  auto node = std::make_shared<rclcpp::Node>(
    "sim_time_node",
    rclcpp::NodeOptions().context(context).parameter_overrides({{"use_sim_time", true}}));
  auto clock = node->get_clock();
  ASSERT_FALSE(clock->started());
  auto timer = node->create_timer(100ms, []() {});

  rclcpp::ExecutorOptions options;
  options.context = context;
  // plain new and delete, as a smart pointer to the deprecated EventsExecutor can cause a
  // deprecation warning on Windows (see #2692)
  auto executor = new ExecutorType(options);
  executor->add_node(node);

  auto spin_future = std::async(std::launch::async, [executor]() {executor->spin();});
  while (!executor->is_spinning()) {
    std::this_thread::sleep_for(1ms);
  }
  // give the executor time to start waiting for the timer
  std::this_thread::sleep_for(100ms);

  executor->cancel();
  EXPECT_EQ(spin_future.wait_for(5s), std::future_status::ready);
  spin_future.get();

  auto destroy_future = std::async(std::launch::async, [executor]() {delete executor;});
  if (destroy_future.wait_for(5s) != std::future_status::ready) {
    ADD_FAILURE() << "executor destruction did not complete";
    // start the clock, so that a waiting timer thread wakes up and the test does not hang
    std::lock_guard<std::mutex> lock(clock->get_clock_mutex());
    EXPECT_EQ(RCL_RET_OK, rcl_set_ros_time_override(clock->get_clock_handle(), 1));
  }
  destroy_future.get();
  context->shutdown("test");
}
