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
#include <memory>
#include <thread>

#include "rclcpp/context.hpp"
#include "rclcpp/create_timer.hpp"
#include "rclcpp/executors/events_cbg_executor/events_cbg_executor.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/utilities.hpp"

using namespace std::chrono_literals;

/*
 * Timers must fire when the executor and the node use their own context,
 * and the default context is not initialized.
 */
TEST(TestEventsCBGExecutorContext, timers_fire_with_own_context)
{
  ASSERT_FALSE(rclcpp::ok());
  auto context = std::make_shared<rclcpp::Context>();
  context->init(0, nullptr);

  auto node = std::make_shared<rclcpp::Node>(
    "node", rclcpp::NodeOptions().context(context));
  std::atomic_int timer_calls{0};
  auto timer = node->create_wall_timer(1ms, [&timer_calls]() {timer_calls++;});
  // A ROS time timer also waits for its clock to start, using the executor's context.
  std::atomic_int ros_timer_calls{0};
  auto ros_timer = rclcpp::create_timer(
    node, node->get_clock(), rclcpp::Duration(1ms), [&ros_timer_calls]() {ros_timer_calls++;});

  rclcpp::ExecutorOptions options;
  options.context = context;
  rclcpp::executors::EventsCBGExecutor executor(options, 1);
  executor.add_node(node);
  std::thread spin_thread([&executor]() {executor.spin();});
  auto start = std::chrono::steady_clock::now();
  while ((timer_calls < 5 || ros_timer_calls < 5) &&
    std::chrono::steady_clock::now() - start < 5s)
  {
    std::this_thread::sleep_for(10ms);
  }
  executor.cancel();
  spin_thread.join();

  EXPECT_GE(timer_calls.load(), 5);
  EXPECT_GE(ros_timer_calls.load(), 5);
  context->shutdown("test done");
}
