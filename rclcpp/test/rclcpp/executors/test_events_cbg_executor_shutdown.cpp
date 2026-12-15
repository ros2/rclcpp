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

#include <chrono>
#include <future>
#include <memory>
#include <mutex>
#include <thread>

#include "rcl/time.h"
#include "rclcpp/callback_group.hpp"
#include "rclcpp/context.hpp"
#include "rclcpp/create_timer.hpp"
#include "rclcpp/executor_options.hpp"
#include "rclcpp/executors/events_cbg_executor/events_cbg_executor.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/node_options.hpp"
#include "rclcpp/utilities.hpp"

using namespace std::chrono_literals;

// shutdown() is protected; the destructor is its only public caller.
class ShutdownExecutor : public rclcpp::executors::EventsCBGExecutor
{
public:
  using rclcpp::executors::EventsCBGExecutor::shutdown;
};

class TestEventsCBGExecutorShutdown : public testing::Test
{
protected:
  static void SetUpTestCase() {rclcpp::init(0, nullptr);}

  static void TearDownTestCase() {rclcpp::shutdown();}

  static bool is_associated(const rclcpp::Node::SharedPtr & node)
  {
    return node->get_node_base_interface()->get_associated_with_executor_atomic().load();
  }

  // Puts the entity in the state its removal rejects: still listed by the executor, but no
  // longer flagged as associated with one. Removing it through another executor leaves it the
  // same way, since remove_node() checks the flag and not membership.
  static void disassociate(const rclcpp::Node::SharedPtr & node)
  {
    node->get_node_base_interface()->get_associated_with_executor_atomic().store(false);
  }

  static void disassociate(const rclcpp::CallbackGroup::SharedPtr & group)
  {
    group->get_associated_with_executor_atomic().store(false);
  }
};

/*
 * shutdown() must tear the executor down even when a node and a callback group can no longer
 * be removed: it does not throw, a second call is a no-op, and the node that could be removed
 * is free for another executor.
 */
TEST_F(TestEventsCBGExecutorShutdown, shutdown_completes_when_removals_fail)
{
  auto stale_node = std::make_shared<rclcpp::Node>("stale_node");
  auto other_node = std::make_shared<rclcpp::Node>("other_node");
  // A registered timer is what the executor's callback group cache hands back to its timer
  // manager on teardown.
  auto timer = stale_node->create_wall_timer(1s, []() {});
  auto stale_group = other_node->create_callback_group(
    rclcpp::CallbackGroupType::MutuallyExclusive, false);

  ShutdownExecutor executor;
  executor.add_node(stale_node);
  executor.add_node(other_node);
  executor.add_callback_group(stale_group, other_node->get_node_base_interface());
  ASSERT_FALSE(executor.get_all_callback_groups().empty());

  disassociate(stale_node);
  disassociate(stale_group);

  EXPECT_NO_THROW(executor.shutdown());
  EXPECT_NO_THROW(executor.shutdown());
  EXPECT_FALSE(is_associated(other_node));

  rclcpp::executors::EventsCBGExecutor next_executor;
  EXPECT_NO_THROW(next_executor.add_node(other_node));
}

/*
 * Destroying the executor in the same state must neither terminate the process nor touch
 * the timer manager after it is gone. The nodes outlive the executor so that the callback
 * group cache does run its timer cleanup. Without a sanitizer only the released node is
 * observable; the use-after-free shows up under AddressSanitizer.
 */
TEST_F(TestEventsCBGExecutorShutdown, destructor_completes_when_removals_fail)
{
  auto stale_node = std::make_shared<rclcpp::Node>("stale_node");
  auto other_node = std::make_shared<rclcpp::Node>("other_node");
  auto timer = stale_node->create_wall_timer(1s, []() {});

  {
    rclcpp::executors::EventsCBGExecutor executor;
    executor.add_node(stale_node);
    executor.add_node(other_node);
    ASSERT_FALSE(executor.get_all_callback_groups().empty());

    disassociate(stale_node);
  }

  EXPECT_FALSE(is_associated(other_node));
}

/*
 * A ROS time timer created before the clock has started must not keep the context shutdown
 * from completing. The executor runs on its own context and stops its timer thread from that
 * context's on shutdown callback, so the thread has to wake up from that stop() alone.
 */
TEST_F(TestEventsCBGExecutorShutdown, shutdown_completes_with_ros_time_not_started)
{
  auto context = std::make_shared<rclcpp::Context>();
  context->init(0, nullptr);

  auto node = std::make_shared<rclcpp::Node>(
    "sim_time_node",
    rclcpp::NodeOptions().context(context).parameter_overrides({{"use_sim_time", true}}));
  auto clock = node->get_clock();
  ASSERT_FALSE(clock->started());
  auto timer = rclcpp::create_timer(node, clock, 100ms, []() {});

  rclcpp::ExecutorOptions options;
  options.context = context;
  rclcpp::executors::EventsCBGExecutor executor(options);
  executor.add_node(node);

  auto spin_future = std::async(std::launch::async, [&executor]() {executor.spin();});
  while (!executor.is_spinning()) {
    std::this_thread::sleep_for(1ms);
  }
  // give the timer thread time to start waiting for the clock
  std::this_thread::sleep_for(100ms);

  auto shutdown_future = std::async(
    std::launch::async, [&context]() {context->shutdown("test");});
  if (shutdown_future.wait_for(5s) != std::future_status::ready) {
    ADD_FAILURE() << "context shutdown did not complete";
    // start the clock, so that the timer thread wakes up and the test does not hang
    std::lock_guard<std::mutex> lock(clock->get_clock_mutex());
    EXPECT_EQ(RCL_RET_OK, rcl_set_ros_time_override(clock->get_clock_handle(), 1));
  }
  shutdown_future.get();
  EXPECT_EQ(spin_future.wait_for(5s), std::future_status::ready);
}

/*
 * Same setup, but spin is cancelled and the executor is destroyed while the context is
 * still valid. The destructor stops the timer thread, which has to wake up from that alone.
 */
TEST_F(TestEventsCBGExecutorShutdown, destruction_completes_with_ros_time_not_started)
{
  auto context = std::make_shared<rclcpp::Context>();
  context->init(0, nullptr);

  auto node = std::make_shared<rclcpp::Node>(
    "sim_time_node",
    rclcpp::NodeOptions().context(context).parameter_overrides({{"use_sim_time", true}}));
  auto clock = node->get_clock();
  ASSERT_FALSE(clock->started());
  auto timer = rclcpp::create_timer(node, clock, 100ms, []() {});

  rclcpp::ExecutorOptions options;
  options.context = context;
  auto executor = std::make_unique<rclcpp::executors::EventsCBGExecutor>(options);
  executor->add_node(node);

  auto spin_future = std::async(std::launch::async, [&executor]() {executor->spin();});
  while (!executor->is_spinning()) {
    std::this_thread::sleep_for(1ms);
  }
  // give the timer thread time to start waiting for the clock
  std::this_thread::sleep_for(100ms);

  executor->cancel();
  EXPECT_EQ(spin_future.wait_for(5s), std::future_status::ready);
  spin_future.get();

  auto destroy_future = std::async(std::launch::async, [&executor]() {executor.reset();});
  if (destroy_future.wait_for(5s) != std::future_status::ready) {
    ADD_FAILURE() << "executor destruction did not complete";
    // start the clock, so that the timer thread wakes up and the test does not hang
    std::lock_guard<std::mutex> lock(clock->get_clock_mutex());
    EXPECT_EQ(RCL_RET_OK, rcl_set_ros_time_override(clock->get_clock_handle(), 1));
  }
  destroy_future.get();
  context->shutdown("test");
}
