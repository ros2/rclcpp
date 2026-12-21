// Copyright 2026 Muhammad Ahmad Masood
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

#include "rclcpp/rclcpp.hpp"
#include "rclcpp/executors/events_cbg_executor/events_cbg_executor.hpp"

using namespace std::chrono_literals;

/*
 * A timer is reset on one thread while another thread removes its node from a
 * spinning executor, or shuts down the context. TimerBase::reset() and the
 * timer queue must not take their mutexes in opposite orders, otherwise both
 * threads block forever. A deadlock makes the test exceed its timeout.
 */
namespace
{

enum class Removal { RemoveNode, Shutdown };

void reset_while_removing(Removal removal)
{
  for (int iteration = 0; iteration < 50; ++iteration) {
    rclcpp::init(0, nullptr);
    auto node = std::make_shared<rclcpp::Node>("test_events_cbg_executor_timer_reset");
    auto timer = node->create_wall_timer(1h, []() {});

    auto executor = std::make_unique<rclcpp::executors::EventsCBGExecutor>(
      rclcpp::ExecutorOptions(), 1);
    executor->add_node(node);
    std::thread spin_thread([&executor]() {executor->spin();});

    std::atomic_bool resetting{true};
    std::thread reset_thread([&]() {
        while (resetting) {
          timer->reset();
        }
      });
    std::this_thread::sleep_for(1ms);

    if (removal == Removal::RemoveNode) {
      executor->remove_node(node);
    } else {
      rclcpp::shutdown();
    }

    resetting = false;
    reset_thread.join();
    if (removal == Removal::RemoveNode) {
      executor->cancel();
      spin_thread.join();
      rclcpp::shutdown();
    } else {
      spin_thread.join();
    }
  }
}

}  // namespace

TEST(TestEventsCBGExecutorTimerReset, reset_while_removing_node)
{
  reset_while_removing(Removal::RemoveNode);
}

TEST(TestEventsCBGExecutorTimerReset, reset_while_shutting_down)
{
  reset_while_removing(Removal::Shutdown);
}
