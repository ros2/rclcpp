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
#include <ctime>
#include <memory>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp/executors/events_cbg_executor/events_cbg_executor.hpp"

using namespace std::chrono_literals;

class TestEventsCBGExecutorWorkers : public testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    node = std::make_shared<rclcpp::Node>("test_events_cbg_executor_workers");
    executor = std::make_unique<rclcpp::executors::EventsCBGExecutor>(
      rclcpp::ExecutorOptions(), 4);
    executor->add_node(node);
  }

  void TearDown() override
  {
    executor.reset();
    node.reset();
    rclcpp::shutdown();
  }

  rclcpp::Node::SharedPtr node;
  std::unique_ptr<rclcpp::executors::EventsCBGExecutor> executor;
};

/// The workers must also block, if the executor was canceled before.
///
/// This test measures the CPU time of the process, and not the wall clock time. Therefore it
/// is expected to work on slow or overloaded runners as well: Less CPU for the process only
/// lowers the measured value. With blocked workers about 1 ms of CPU time is used.
TEST_F(TestEventsCBGExecutorWorkers, no_busy_waiting_after_cancel)
{
#if defined(_WIN32)
  // std::clock() returns the wall clock time on Windows, and not the CPU time of the process
  GTEST_SKIP() << "the CPU time can not be measured with std::clock() on Windows";
#else
  for (int i = 0; i < 3; i++) {
    std::thread spin_thread([this]() {executor->spin();});
    while (!executor->is_spinning()) {
      std::this_thread::sleep_for(1ms);
    }
    // give the workers time to block
    std::this_thread::sleep_for(50ms);

    const std::clock_t cpu_start = std::clock();
    std::this_thread::sleep_for(300ms);
    const double cpu_seconds = static_cast<double>(std::clock() - cpu_start) / CLOCKS_PER_SEC;
    // a single busy worker would need 0.3 s
    EXPECT_LT(cpu_seconds, 0.1) << "spin " << i;

    executor->cancel();
    spin_thread.join();
  }
#endif
}

/// Cancel must not be lost, if the workers are about to block
TEST_F(TestEventsCBGExecutorWorkers, cancel_while_workers_start_to_block)
{
  for (int i = 0; i < 500; i++) {
    std::thread spin_thread([this]() {executor->spin();});
    while (!executor->is_spinning()) {
      std::this_thread::yield();
    }
    executor->cancel();
    spin_thread.join();
  }
}

/// A wakeup that races with the timeout of spin_once must neither access a destroyed
/// worker, nor hit the next call of spin_once. Mainly useful with a sanitizer.
TEST_F(TestEventsCBGExecutorWorkers, spin_once_timeout_races_with_wakeup)
{
  auto guard_condition = node->get_node_base_interface()->get_shared_notify_guard_condition();
  std::atomic_bool done{false};
  std::thread trigger_thread(
    [&]() {
      while (!done) {
        guard_condition->trigger();
        std::this_thread::sleep_for(20us);
      }
    });

  for (int i = 0; i < 10000; i++) {
    executor->spin_once(std::chrono::microseconds(i % 100));
  }
  done = true;
  trigger_thread.join();
}
