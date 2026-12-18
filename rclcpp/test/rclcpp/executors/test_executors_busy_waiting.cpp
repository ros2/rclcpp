// Copyright 2024 Open Source Robotics Foundation, Inc.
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
#include <condition_variable>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <sstream>
#include <thread>

#include "rcpputils/scope_exit.hpp"

#include "rclcpp/callback_group.hpp"
#include "rclcpp/executor_options.hpp"
#include "rclcpp/executors/events_cbg_executor/events_cbg_executor.hpp"
#include "rclcpp/executors/multi_threaded_executor.hpp"
#include "rclcpp/future_return_code.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/utilities.hpp"

#include "./executor_types.hpp"
#include "./test_waitable.hpp"

using namespace std::chrono_literals;

template<typename T>
class TestBusyWaiting : public ::testing::Test
{
public:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);

    const auto test_info = ::testing::UnitTest::GetInstance()->current_test_info();
    std::stringstream test_name;
    test_name << test_info->test_case_name() << "_" << test_info->name();
    node = std::make_shared<rclcpp::Node>("node", test_name.str());
    callback_group = node->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive,
      /* automatically_add_to_executor_with_node =*/ false);

    auto waitable_interfaces = node->get_node_waitables_interface();
    waitable = std::make_shared<TestWaitable>();
    waitable_interfaces->add_waitable(waitable, callback_group);
  }

  void TearDown() override
  {
    rclcpp::shutdown();
  }

  void
  set_up_and_trigger_waitable(std::function<void()> extra_callback = nullptr)
  {
    {
      std::scoped_lock l(this->executed_mutex);
      this->has_executed = false;
    }
    this->waitable->set_on_execute_callback([this, extra_callback]() {
        {
          std::scoped_lock l(this->executed_mutex);

          if (!this->has_executed) {
          // trigger once to see if the second trigger is handled or not
          // this follow up trigger simulates new entities becoming ready while
          // the executor is executing something else, e.g. subscription got data
          // or a timer expired, etc.
          // spin_some would not handle this second trigger, since it collects
          // work only once, whereas spin_all should handle it since it
          // collects work multiple times
            this->waitable->trigger();
            this->has_executed = true;
          }
        }
        if (nullptr != extra_callback) {
          extra_callback();
        }
    });
    this->waitable->trigger();
  }

  void
  check_for_busy_waits(std::chrono::steady_clock::time_point start_time)
  {
    // rough time based check, since the work to be done was very small it
    // should be safe to check that we didn't use more than half the
    // max duration, which itself is much larger than necessary
    // however, it could still produce a false-positive
    EXPECT_LT(
      std::chrono::steady_clock::now() - start_time,
      max_duration / 2)
      << "executor took a long time to execute when it should have done "
      << "nothing and should not have blocked either, but this could be a "
      << "false negative if the computer is really slow";

    // this check is making some assumptions about the implementation of the
    // executors, but it should be safe to say that a busy wait may result in
    // hundreds or thousands of calls to is_ready(), but "normal" executor
    // behavior should be within an order of magnitude of the number of
    // times that the waitable was executed
    ASSERT_LT(waitable->get_is_ready_call_count(), 10u * this->waitable->get_count());
  }

  static constexpr auto max_duration = 10s;

  rclcpp::Node::SharedPtr node;
  rclcpp::CallbackGroup::SharedPtr callback_group;
  std::shared_ptr<TestWaitable> waitable;
  std::chrono::steady_clock::time_point start_time;
  std::mutex executed_mutex;
  bool has_executed;
};

TYPED_TEST_SUITE(TestBusyWaiting, ExecutorTypes, ExecutorTypeNames);

// Expects that an executor without ready work blocks in spin_once(100ms).
// A few early returns are allowed for what an earlier cancel() can leave
// behind: a cancel request that the next spin consumes, and internal wakeups.
// Two blocking calls are required, so that a single scheduling hiccup of a
// busy waiting executor on a loaded host cannot pass as blocking.
template<typename ExecutorType>
void
expect_idle_spin_once_blocks(ExecutorType & executor)
{
  size_t blocked_count = 0u;
  std::chrono::nanoseconds max_elapsed{0};
  for (size_t i = 0; i < 10u && blocked_count < 2u; ++i) {
    const auto start = std::chrono::steady_clock::now();
    executor.spin_once(100ms);
    const auto elapsed = std::chrono::steady_clock::now() - start;
    if (elapsed > max_elapsed) {
      max_elapsed = elapsed;
    }
    if (elapsed >= 50ms) {
      ++blocked_count;
    }
  }
  EXPECT_GE(blocked_count, 2u) << "only " << blocked_count <<
    " of up to 10 spin_once(100ms) calls blocked, the longest took " <<
    std::chrono::duration_cast<std::chrono::milliseconds>(max_elapsed).count() << " ms";
}

TYPED_TEST(TestBusyWaiting, test_spin_all)
{
  using ExecutorType = TypeParam;
  ExecutorType executor;
  executor.add_callback_group(
    this->callback_group,
    this->node->get_node_base_interface());

  this->set_up_and_trigger_waitable();

  auto start_time = std::chrono::steady_clock::now();
  executor.spin_all(this->max_duration);
  this->check_for_busy_waits(start_time);
  // this should get the initial trigger, and the follow up from in the callback
  ASSERT_EQ(this->waitable->get_count(), 2u);
}

TYPED_TEST(TestBusyWaiting, test_spin_some)
{
  using ExecutorType = TypeParam;
  ExecutorType executor;
  executor.add_callback_group(
    this->callback_group,
    this->node->get_node_base_interface());

  this->set_up_and_trigger_waitable();

  auto start_time = std::chrono::steady_clock::now();
  executor.spin_some(this->max_duration);
  this->check_for_busy_waits(start_time);
  // this should get the inital trigger, but not the follow up in the callback
  ASSERT_EQ(this->waitable->get_count(), 1u);
}

TYPED_TEST(TestBusyWaiting, test_spin)
{
  using ExecutorType = TypeParam;
  ExecutorType executor;
  executor.add_callback_group(
    this->callback_group,
    this->node->get_node_base_interface());

  std::condition_variable cv_main;
  std::condition_variable cv_executor;
  std::mutex cv_m;
  bool first_check_passed = false;

  this->set_up_and_trigger_waitable([&cv_main, &cv_executor, &cv_m, &first_check_passed]() {
      // notify the main thread that we increased count
      cv_main.notify_one();

      // Explicitly block the executor thread until the first check
      // has passed
      std::unique_lock<std::mutex> lk(cv_m);
      cv_executor.wait_for(lk, 1s, [&]() {return first_check_passed;});
  });

  auto start_time = std::chrono::steady_clock::now();
  std::thread t([&executor]() {
      executor.spin();
    });

  // wait until thread has started (first execute of waitable)
  {
    std::unique_lock<std::mutex> lk(cv_m);
    // We either wait for the notify, or in case of a race skip
    // the wait if the callback was already done. If we missed the
    // callback the count is bigger than 0.
    cv_main.wait_for(lk, 10s, [this] () {return this->waitable->get_count() > 0;});
  }
  EXPECT_GT(this->waitable->get_count(), 0u);

  {
    std::unique_lock<std::mutex> lk(cv_m);
    first_check_passed = true;
  }
  cv_executor.notify_one();

  // wait until the executor has finished (second execute of waitable)
  {
    std::unique_lock<std::mutex> lk(cv_m);
    cv_main.wait_for(lk, 10s, [this] () {return this->waitable->get_count() > 1;});
  }
  EXPECT_EQ(this->waitable->get_count(), 2u);

  executor.cancel();
  t.join();

  this->check_for_busy_waits(start_time);
  // this should get the initial trigger, and the follow up from in the callback
  ASSERT_EQ(this->waitable->get_count(), 2u);
}

// A cancel() of a running spin() must not leave anything behind that keeps a
// later spin from blocking while there is no work.
TYPED_TEST(TestBusyWaiting, test_spin_once_blocks_after_cancel_of_spin)
{
  using ExecutorType = TypeParam;
  ExecutorType executor;
  executor.add_callback_group(
    this->callback_group,
    this->node->get_node_base_interface());

  // Cancel the active spin() from inside a one-shot callback so cancel()
  // runs while spin() is active without a startup poll or extra thread.
  this->waitable->set_on_execute_callback([&executor]() {
      executor.cancel();
    });
  this->waitable->trigger();

  // If cancel() fails to wake spin(), the test TIMEOUT in CMakeLists.txt bounds it.
  executor.spin();
  ASSERT_EQ(this->waitable->get_count(), 1u);

  // Nothing else is ready, so from here on the executor has to block.
  expect_idle_spin_once_blocks(executor);
  EXPECT_EQ(this->waitable->get_count(), 1u);
}

// A cancel() while no spin is active is kept for the next spin, which has to
// return without taking any work and consume it. The spin after that must
// work again, and block once there is nothing left to do.
TYPED_TEST(TestBusyWaiting, test_spin_once_blocks_after_cancel_before_spin)
{
  using ExecutorType = TypeParam;
  ExecutorType executor;
  executor.add_callback_group(
    this->callback_group,
    this->node->get_node_base_interface());

  // Work that is ready before the cancel(). It tells a spin that was ended
  // by the kept cancel request apart from one that an internal wakeup of
  // cancel() ended: only the first leaves the work alone.
  std::promise<void> work_executed;
  this->waitable->set_on_execute_callback([&work_executed]() {
      work_executed.set_value();
    });
  this->waitable->trigger();
  executor.cancel();

  executor.spin_once(this->max_duration);
  EXPECT_EQ(this->waitable->get_count(), 0u) <<
    "spin_once() executed work despite the cancel() issued before it";

  // The cancel request was consumed, so the next spin executes the work.
  // Spinning until the work is done does not depend on how many internal
  // wakeups of cancel() an executor handles first. A cancel request that is
  // still set shows up as INTERRUPTED, work that is never executed as TIMEOUT.
  const rclcpp::FutureReturnCode ret =
    executor.spin_until_future_complete(work_executed.get_future(), this->max_duration);
  EXPECT_EQ(ret, rclcpp::FutureReturnCode::SUCCESS) <<
    "the spin after the cancelled one returned " << rclcpp::to_string(ret);
  EXPECT_EQ(this->waitable->get_count(), 1u);

  expect_idle_spin_once_blocks(executor);
  EXPECT_EQ(this->waitable->get_count(), 1u);
}

// Checks how a cancel() and a returning spin of the EventsCBGExecutor hand
// over to the next spin: first with one cancel() at a known point, then with
// many cancels that race the returning spins.
TEST(TestBusyWaitingEventsCBG, spin_exit_racing_cancel)
{
  rclcpp::init(0, nullptr);
  {
    auto node = std::make_shared<rclcpp::Node>(
      "node", "TestBusyWaitingEventsCBG_spin_exit_racing_cancel");
    auto callback_group = node->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive,
      /* automatically_add_to_executor_with_node =*/ false);
    auto waitable = std::make_shared<TestWaitable>();
    node->get_node_waitables_interface()->add_waitable(waitable, callback_group);

    rclcpp::executors::EventsCBGExecutor executor(rclcpp::ExecutorOptions(), 2);
    executor.add_callback_group(callback_group, node->get_node_base_interface());

    // One cancel() at a known point: it is called, and has returned, while a
    // callback keeps spin() active. This spin() has to consume it.
    {
      std::promise<void> callback_entered;
      std::promise<void> callback_gate;
      waitable->set_on_execute_callback(
        [&callback_entered, gate = callback_gate.get_future().share()]() {
          callback_entered.set_value();
          gate.wait();
        });
      waitable->trigger();

      std::thread spinner([&executor]() {executor.spin();});
      {
        // Lets the callback return and joins the thread on every way out.
        RCPPUTILS_SCOPE_EXIT(callback_gate.set_value(); spinner.join(); );

        EXPECT_TRUE(callback_entered.get_future().wait_for(10s) == std::future_status::ready) <<
          "spin() did not execute the waitable";
        // Also ends spin() if the callback was not entered, so join() returns.
        executor.cancel();
      }
      // The callback refers to variables of this scope.
      waitable->set_on_execute_callback(nullptr);
    }
    EXPECT_FALSE(executor.is_spinning());
    EXPECT_EQ(waitable->get_count(), 1u);

    // New work is ready and no cancel() was called since spin() returned, so
    // spinning until that work is done has to succeed. A cancel request that
    // outlived spin() would end this spin right away with INTERRUPTED.
    {
      std::promise<void> work_executed;
      waitable->set_on_execute_callback([&work_executed]() {
          work_executed.set_value();
        });
      waitable->trigger();
      const rclcpp::FutureReturnCode ret =
        executor.spin_until_future_complete(work_executed.get_future(), 10s);
      EXPECT_EQ(ret, rclcpp::FutureReturnCode::SUCCESS) <<
        "the spin after the cancelled spin() returned " << rclcpp::to_string(ret);
      // The callback refers to a variable of this scope.
      waitable->set_on_execute_callback(nullptr);
    }
    EXPECT_EQ(waitable->get_count(), 2u);
    expect_idle_spin_once_blocks(executor);

    // Many cancels that race the returning spins. Each cancel() either still
    // reaches the active spin, which consumes it when it returns, or it is
    // kept for the next spin. As any later cancel() ends a spin as well, this
    // part cannot tell which spin a cancel() ended. It is stress coverage:
    // no spin may hang, and once the cancels stop the executor has to block.
    std::promise<void> never_set;
    const std::shared_future<void> never_ready = never_set.get_future().share();

    {
      std::atomic_bool stop{false};
      std::thread canceller([&executor, &stop]() {
          // The pause between two cancels sweeps from 0 to 1.5 ms, so that
          // they arrive before, during and right at the end of 1 ms spins.
          for (size_t i = 0; !stop.load(); ++i) {
            executor.cancel();
            const auto pause = (i % 16u) * 100us;
            if (pause > 0us) {
              std::this_thread::sleep_until(std::chrono::steady_clock::now() + pause);
            }
          }
        });
      // Joins the thread on every way out of this scope.
      RCPPUTILS_SCOPE_EXIT(stop.store(true); canceller.join(); );

      // Every spin variant that waits takes its turn. spin() only returns on
      // a cancel(), the other two also return on their own after 1 ms.
      for (size_t i = 0; i < 300u; ++i) {
        switch (i % 3u) {
          case 0u:
            executor.spin_once(1ms);
            break;
          case 1u:
            EXPECT_NE(
              executor.spin_until_future_complete(never_ready, 1ms),
              rclcpp::FutureReturnCode::SUCCESS);
            break;
          default:
            executor.spin();
            break;
        }
      }
    }

    EXPECT_FALSE(executor.is_spinning());
    expect_idle_spin_once_blocks(executor);
    EXPECT_EQ(waitable->get_count(), 2u);
  }
  rclcpp::shutdown();
}

// Regression test for a busy wait in the MultiThreadedExecutor: if an entity
// becomes ready while its mutually exclusive callback group is executing in
// another thread, the idle threads must not spin on it until the group is
// released.
TEST(TestBusyWaitingMultiThreaded, no_busy_wait_while_callback_group_is_executing)
{
  rclcpp::init(0, nullptr);
  {
    auto node = std::make_shared<rclcpp::Node>(
      "node", "TestBusyWaitingMultiThreaded_no_busy_wait_while_callback_group_is_executing");
    auto callback_group = node->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive,
      /* automatically_add_to_executor_with_node =*/ false);
    auto waitable = std::make_shared<TestWaitable>();
    node->get_node_waitables_interface()->add_waitable(waitable, callback_group);

    std::atomic_bool has_executed{false};
    waitable->set_on_execute_callback([&waitable, &has_executed]() {
        if (!has_executed.exchange(true)) {
          // Make the waitable ready again while its callback group is still
          // executing, and keep the group busy for a while. During this time
          // the other executor thread must block instead of busy waiting.
          waitable->trigger();
          std::this_thread::sleep_for(100ms);
        }
      });

    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
    executor.add_callback_group(callback_group, node->get_node_base_interface());

    std::thread spinner([&executor]() {executor.spin();});

    // Let the executor settle, so that the waitable is triggered while the
    // executor threads are idle and their entities collection is up to date.
    const auto settle_deadline = std::chrono::steady_clock::now() + 10s;
    while (!executor.is_spinning() && std::chrono::steady_clock::now() < settle_deadline) {
      std::this_thread::sleep_for(1ms);
    }
    std::this_thread::sleep_for(100ms);

    waitable->trigger();

    const auto deadline = std::chrono::steady_clock::now() + 10s;
    while (waitable->get_count() < 2u && std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(1ms);
    }

    executor.cancel();
    spinner.join();

    EXPECT_EQ(waitable->get_count(), 2u);
    EXPECT_LT(waitable->get_is_ready_call_count(), 10u * waitable->get_count());
  }
  rclcpp::shutdown();
}
