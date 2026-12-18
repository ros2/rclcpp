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
#include <mutex>
#include <set>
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

/// The workers must also block, if the executor was canceled before
TEST_F(TestEventsCBGExecutorWorkers, no_busy_waiting_after_cancel)
{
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

/// The worker that blocked last is woken up first. With a single callback group only one
/// worker has work at a time, therefore all callbacks must be executed by the same thread,
/// even if the executor has several threads. Otherwise the callbacks would wander over
/// all threads, and each of them would run with cold caches.
TEST_F(TestEventsCBGExecutorWorkers, single_callback_group_uses_one_thread)
{
  std::mutex mutex;
  std::set<std::thread::id> threads;
  size_t callback_count = 0;
  bool record = false;

  // the node has only its default callback group
  auto timer = node->create_wall_timer(
    1ms, [&]() {
      std::lock_guard lk(mutex);
      if (record) {
        threads.insert(std::this_thread::get_id());
        callback_count++;
      }
    });

  std::thread spin_thread([this]() {executor->spin();});

  // The workers start in parallel. Until all of them
  // blocked once, it is not defined which one is used.
  std::this_thread::sleep_for(200ms);
  {
    std::lock_guard lk(mutex);
    record = true;
  }

  const auto timeout = std::chrono::steady_clock::now() + 10s;
  while (std::chrono::steady_clock::now() < timeout) {
    {
      std::lock_guard lk(mutex);
      if (callback_count >= 300) {
        break;
      }
    }
    std::this_thread::sleep_for(1ms);
  }

  executor->cancel();
  spin_thread.join();

  EXPECT_GE(callback_count, 300u);
  EXPECT_EQ(threads.size(), 1u);
}
