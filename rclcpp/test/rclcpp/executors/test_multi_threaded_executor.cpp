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

#include "rclcpp/callback_group.hpp"
#include "rclcpp/clock.hpp"
#include "rclcpp/exceptions.hpp"
#include "rclcpp/executor_options.hpp"
#include "rclcpp/executors.hpp"
#include "rclcpp/executors/multi_threaded_executor.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp/utilities.hpp"

#include "test_waitable.hpp"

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

/*
   Test that two timers in the same mutually exclusive callback group are both executed
   if their callbacks take longer than the timer period.
 */
TEST_F(TestMultiThreadedExecutor, mutually_exclusive_timers_starvation) {
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2u);

  std::shared_ptr<rclcpp::Node> node =
    std::make_shared<rclcpp::Node>("test_multi_threaded_executor_timer_starvation");

  auto cbg = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  std::atomic_int count_one {0};
  std::atomic_int count_two {0};

  auto timer_callback = [&executor, &count_one, &count_two](std::atomic_int & count) {
      std::this_thread::sleep_for(20ms);
      count++;
      if (count_one + count_two >= 20) {
        executor.cancel();
      }
    };

  auto timer_one = node->create_wall_timer(5ms, [&]() {timer_callback(count_one);}, cbg);
  auto timer_two = node->create_wall_timer(5ms, [&]() {timer_callback(count_two);}, cbg);
  executor.add_node(node);
  executor.spin();

  EXPECT_GE(count_one, 5);
  EXPECT_GE(count_two, 5);
}

/*
   Test that a timer which was blocked by its mutually exclusive callback group is not
   executed any more after the callback group was removed from the executor.
 */
TEST_F(TestMultiThreadedExecutor, blocked_timer_of_removed_callback_group) {
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2u);

  std::shared_ptr<rclcpp::Node> node =
    std::make_shared<rclcpp::Node>("test_multi_threaded_executor_removed_callback_group");

  auto cbg = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);

  std::atomic_bool removed {false};
  std::atomic_int count_after_removal {0};

  auto timer_callback = [&executor, &cbg, &removed, &count_after_removal]() {
      if (removed) {
        count_after_removal++;
        return;
      }
      // Both timers become ready again and are blocked while this callback runs.
      std::this_thread::sleep_for(50ms);
      executor.remove_callback_group(cbg);
      removed = true;
      std::this_thread::sleep_for(50ms);
    };

  auto timer_one = node->create_wall_timer(5ms, timer_callback, cbg);
  auto timer_two = node->create_wall_timer(5ms, timer_callback, cbg);
  auto cancel_timer = node->create_wall_timer(300ms, [&executor]() {executor.cancel();});
  executor.add_node(node);
  executor.add_callback_group(cbg, node->get_node_base_interface());
  executor.spin();

  EXPECT_TRUE(removed);
  EXPECT_EQ(count_after_removal, 0);
}

/*
   Test that a waitable which was blocked by its mutually exclusive callback group is not
   executed any more after it was removed from the callback group.
 */
TEST_F(TestMultiThreadedExecutor, blocked_waitable_removed_from_callback_group) {
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2u);

  std::shared_ptr<rclcpp::Node> node =
    std::make_shared<rclcpp::Node>("test_multi_threaded_executor_removed_waitable");

  auto cbg = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  std::atomic_bool removed {false};
  std::atomic_int count_after_removal {0};

  auto waitable = std::make_shared<TestWaitable>();
  waitable->set_on_execute_callback(
    [&removed, &count_after_removal]() {
      if (removed) {
        count_after_removal++;
      }
    });
  node->get_node_waitables_interface()->add_waitable(waitable, cbg);

  std::atomic_bool first {true};
  auto timer_callback = [&node, &cbg, &waitable, &removed, &first]() {
      if (!first.exchange(false)) {
        return;
      }
      // The waitable becomes ready and is blocked while this callback runs.
      waitable->trigger();
      std::this_thread::sleep_for(50ms);
      node->get_node_waitables_interface()->remove_waitable(waitable, cbg);
      removed = true;
      std::this_thread::sleep_for(50ms);
    };

  auto timer = node->create_wall_timer(5ms, timer_callback, cbg);
  auto cancel_timer = node->create_wall_timer(300ms, [&executor]() {executor.cancel();});
  executor.add_node(node);
  executor.spin();

  EXPECT_TRUE(removed);
  EXPECT_EQ(count_after_removal, 0);
}

/*
   Test that waitables in the same mutually exclusive callback group are all executed
   if they are members of one object and their shared pointers have the same owner.
 */
TEST_F(TestMultiThreadedExecutor, mutually_exclusive_waitables_with_same_owner) {
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2u);

  std::shared_ptr<rclcpp::Node> node =
    std::make_shared<rclcpp::Node>("test_multi_threaded_executor_waitables_same_owner");

  auto cbg = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  struct Waitables
  {
    TestWaitable members[3];
  };
  auto owner = std::make_shared<Waitables>();
  std::shared_ptr<TestWaitable> waitables[3];
  std::atomic_int counts[3] = {{0}, {0}, {0}};

  for (size_t i = 0; i < 3; ++i) {
    waitables[i] = std::shared_ptr<TestWaitable>(owner, &owner->members[i]);
    waitables[i]->set_on_execute_callback(
      [&executor, &waitables, &counts, i]() {
        std::this_thread::sleep_for(20ms);
        counts[i]++;
        if (counts[0] + counts[1] + counts[2] >= 30) {
          executor.cancel();
        }
        waitables[i]->trigger();
      });
    node->get_node_waitables_interface()->add_waitable(waitables[i], cbg);
    waitables[i]->trigger();
  }

  executor.add_node(node);
  executor.spin();

  for (size_t i = 0; i < 3; ++i) {
    node->get_node_waitables_interface()->remove_waitable(waitables[i], cbg);
    EXPECT_GE(counts[i], 5);
  }
}
