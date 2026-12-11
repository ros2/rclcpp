// Copyright 2018 Open Source Robotics Foundation, Inc.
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
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "rclcpp/callback_group.hpp"
#include "rclcpp/clock.hpp"
#include "rclcpp/detail/add_guard_condition_to_rcl_wait_set.hpp"
#include "rclcpp/exceptions.hpp"
#include "rclcpp/executor_options.hpp"
#include "rclcpp/executors.hpp"
#include "rclcpp/executors/multi_threaded_executor.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp/utilities.hpp"
#include "rclcpp/waitable.hpp"

using namespace std::chrono_literals;

class TestMultiThreadedExecutor : public ::testing::Test
{
protected:
  static void SetUpTestCase()
  {
    rclcpp::init(0, nullptr);
  }

  static void TearDownTestCase()
  {
    rclcpp::shutdown();
  }
};

constexpr std::chrono::milliseconds PERIOD_MS = 1000ms;
constexpr double PERIOD = PERIOD_MS.count() / 1000.0;
constexpr double TOLERANCE = PERIOD / 4.0;

/*
   Test that timers are not taken multiple times when using reentrant callback groups.
 */
TEST_F(TestMultiThreadedExecutor, timer_over_take) {
#ifdef __linux__
  // This seems to be the most effective way to force the bug to happen on Linux.
  // This is unnecessary on MacOS, since the default scheduler causes it.
  struct sched_param param;
  param.sched_priority = 0;
  if (sched_setscheduler(0, SCHED_BATCH, &param) != 0) {
    perror("sched_setscheduler");
  }
#endif

  bool yield_before_execute = true;

  rclcpp::executors::MultiThreadedExecutor executor(
    rclcpp::ExecutorOptions(), 2u, yield_before_execute);

  ASSERT_GT(executor.get_number_of_threads(), 1u);

  std::shared_ptr<rclcpp::Node> node =
    std::make_shared<rclcpp::Node>("test_multi_threaded_executor_timer_over_take");

  auto cbg = node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);

  rclcpp::Clock system_clock(RCL_STEADY_TIME);
  std::mutex last_mutex;
  auto last = system_clock.now();

  std::atomic_int timer_count {0};

  auto timer_callback = [&timer_count, &executor, &system_clock, &last_mutex, &last]() {
      // While this tolerance is a little wide, if the bug occurs, the next step will
      // happen almost instantly. The purpose of this test is not to measure the jitter
      // in timers, just assert that a reasonable amount of time has passed.
      rclcpp::Time now = system_clock.now();
      timer_count++;

      if (timer_count > 5) {
        executor.cancel();
      }

      {
        std::lock_guard<std::mutex> lock(last_mutex);
        double diff = static_cast<double>(std::abs((now - last).nanoseconds())) / 1.0e9;
        last = now;

        if (diff < PERIOD - TOLERANCE) {
          executor.cancel();
          ASSERT_GT(diff, PERIOD - TOLERANCE);
        }
      }
    };

  auto timer = node->create_wall_timer(PERIOD_MS, timer_callback, cbg);
  executor.add_node(node);
  executor.spin();
}

// A waitable that cancels the executor the first time its data is taken. The executor takes
// the data right after taking the waitable from its callback group, so it is canceled while it
// holds the waitable, before executing it.
class CancelOnTakeWaitable : public rclcpp::Waitable
{
public:
  explicit CancelOnTakeWaitable(rclcpp::Executor & executor)
  : executor_(executor) {}

  void trigger()
  {
    pending_ = true;
    gc_.trigger();
  }

  void add_to_wait_set(rcl_wait_set_t & wait_set) override
  {
    // Stay ready until executed, also after the executor was canceled.
    if (pending_) {
      gc_.trigger();
    }
    rclcpp::detail::add_guard_condition_to_rcl_wait_set(wait_set, gc_);
  }

  bool is_ready(const rcl_wait_set_t & wait_set) override
  {
    for (size_t i = 0; i < wait_set.size_of_guard_conditions; ++i) {
      if (&gc_.get_rcl_guard_condition() == wait_set.guard_conditions[i]) {
        return true;
      }
    }
    return false;
  }

  std::shared_ptr<void> take_data() override
  {
    if (!canceled_.exchange(true)) {
      executor_.cancel();
    }
    return nullptr;
  }

  std::shared_ptr<void> take_data_by_entity_id(size_t) override
  {
    return nullptr;
  }

  void execute(const std::shared_ptr<void> &) override
  {
    pending_ = false;
    ++executions_;
  }

  void set_on_ready_callback(std::function<void(size_t, int)>) override {}

  void clear_on_ready_callback() override {}

  size_t get_number_of_ready_guard_conditions() override
  {
    return 1;
  }

  std::vector<std::shared_ptr<rclcpp::TimerBase>> get_timers() const override
  {
    return {};
  }

  size_t get_executions() const
  {
    return executions_;
  }

private:
  rclcpp::Executor & executor_;
  rclcpp::GuardCondition gc_;
  std::atomic_bool pending_{false};
  std::atomic_bool canceled_{false};
  std::atomic_size_t executions_{0};
};

/*
   Test that a MutuallyExclusive callback group can be taken again after the executor
   was canceled while it held an executable from that group.
 */
TEST_F(TestMultiThreadedExecutor, cancel_while_holding_mutually_exclusive_executable) {
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2u);
  auto node = std::make_shared<rclcpp::Node>("test_multi_threaded_executor_cancel_while_holding");
  auto group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  auto waitable = std::make_shared<CancelOnTakeWaitable>(executor);
  node->get_node_waitables_interface()->add_waitable(waitable, group);
  executor.add_node(node);

  // The executor takes the waitable from the group and is canceled before executing it.
  waitable->trigger();
  executor.spin();
  ASSERT_EQ(0u, waitable->get_executions());

  // When spinning again, the waitable is still ready, so it runs if its group can be taken.
  std::thread canceler(
    [&executor, &waitable]() {
      auto start = std::chrono::steady_clock::now();
      while (waitable->get_executions() == 0u && std::chrono::steady_clock::now() - start < 10s) {
        std::this_thread::sleep_for(10ms);
      }
      executor.cancel();
    });
  executor.spin();
  canceler.join();
  EXPECT_EQ(1u, waitable->get_executions());
  EXPECT_TRUE(group->can_be_taken_from().load());
}
