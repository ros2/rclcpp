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

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <future>
#include <memory>
#include <stdexcept>
#include <thread>
#include <type_traits>
#include <vector>

#include "rclcpp/callback_group.hpp"
#include "rclcpp/context.hpp"
#include "rclcpp/executor_options.hpp"
#include "rclcpp/executors.hpp"
#include "rclcpp/future_return_code.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/node_options.hpp"
#include "rclcpp/utilities.hpp"

#include "test_msgs/msg/empty.hpp"

#include "./executor_types.hpp"
#include "./test_executors_fixture.hpp"
#include "./test_waitable.hpp"

using namespace std::chrono_literals;

TYPED_TEST_SUITE(TestExecutors, ExecutorTypes, ExecutorTypeNames);

TYPED_TEST_SUITE(TestExecutorsStable, StandardExecutors, ExecutorTypeNames);

// Check simple spin example
TYPED_TEST(TestExecutors, spinWithTimer)
{
  using ExecutorType = TypeParam;
  ExecutorType executor;

  std::atomic<bool> timer_completed = false;
  auto timer = this->node->create_wall_timer(1ms, [&]() {timer_completed = true;});
  executor.add_node(this->node);

  std::thread spinner([&]() {executor.spin();});

  auto start = std::chrono::steady_clock::now();
  while (!timer_completed && (std::chrono::steady_clock::now() - start) < 10s) {
    std::this_thread::sleep_for(1ms);
  }

  EXPECT_TRUE(timer_completed);
  // Cancel needs to be called before join, so that executor.spin() returns.
  executor.cancel();
  spinner.join();
  executor.remove_node(this->node, true);
}

// If cancel() is called *before* spin() begins (e.g. a test fixture's
// TearDown() races with a background thread that has not yet entered
// spin()), the executor must not block forever on wait_for_work().
// Each spin variant must consume the pending cancel and return promptly.
TYPED_TEST(TestExecutors, cancelBeforeSpinDoesNotHang)
{
  using ExecutorType = TypeParam;
  ExecutorType executor;
  executor.add_node(this->node);

  // Cancel before any spin has been issued.  The cancel must be "held" until
  // the next spin consumes it.
  executor.cancel();

  std::atomic<bool> spin_returned{false};
  std::thread spinner(
    [&]() {
      EXPECT_NO_THROW(executor.spin());
      spin_returned.store(true);
    });

  // Without the fix, spin() would block in wait_for_work() forever and the
  // join below would deadlock. With the fix, spin() returns immediately.
  auto start = std::chrono::steady_clock::now();
  while (!spin_returned.load() && (std::chrono::steady_clock::now() - start) < 5s) {
    std::this_thread::sleep_for(1ms);
  }
  EXPECT_TRUE(spin_returned.load())
    << "spin() did not return after cancel() was called before spin start";

  // If spin did not return, cancel again from the main thread to unblock the
  // (now broken) test before joining, otherwise the test process hangs.
  if (!spin_returned.load()) {
    executor.cancel();
  }
  spinner.join();
  executor.remove_node(this->node, true);
}

// If cancel() is called while spin() is racing to enter wait_for_work(),
// the executor must not block forever on wait_for_work().
TYPED_TEST(TestExecutors, cancelRacingSpinDoesNotHang)
{
  using ExecutorType = TypeParam;

  // Repeat the race a few times to increase the chance of hitting the bad
  // interleaving on machines where the threads tend to schedule the same way.
  for (int i = 0; i < 10; ++i) {
    ExecutorType executor;
    executor.add_node(this->node);

    std::atomic<bool> spin_returned{false};
    std::thread spinner(
      [&]() {
        EXPECT_NO_THROW(executor.spin());
        spin_returned.store(true);
      });

    // Issue cancel from the main thread without sleeping; depending on
    // scheduling, cancel may fire before or after spin() entered its loop.
    executor.cancel();

    // Spin must return within a short, generous timeout in either case.
    auto start = std::chrono::steady_clock::now();
    while (!spin_returned.load() && (std::chrono::steady_clock::now() - start) < 5s) {
      std::this_thread::sleep_for(1ms);
    }
    EXPECT_TRUE(spin_returned.load())
      << "spin() did not return on iteration " << i
      << " when cancel() raced with spin()";

    // Defensive cleanup so a failing iteration does not deadlock the suite.
    if (!spin_returned.load()) {
      executor.cancel();
    }
    spinner.join();
    executor.remove_node(this->node, true);
  }
}

// After cancel() consumed by an early-exit spin(), a subsequent spin() must
// behave normally (no stale cancel state leaks across spin invocations).
TYPED_TEST(TestExecutors, spinAfterCancelBeforeSpin)
{
  using ExecutorType = TypeParam;
  ExecutorType executor;

  std::atomic<bool> timer_completed{false};
  auto timer = this->node->create_wall_timer(
    1ms, [&]() {timer_completed.store(true);});
  executor.add_node(this->node);

  // First, exercise the cancel-before-spin path: spin() must return promptly.
  executor.cancel();
  std::thread first_spinner([&]() {EXPECT_NO_THROW(executor.spin());});
  first_spinner.join();
  EXPECT_FALSE(timer_completed.load())
    << "timer should not have fired during a cancel-before-spin no-op spin";

  // Now spin again; the previous cancel must have been consumed and the
  // executor should run normally.
  std::thread second_spinner([&]() {EXPECT_NO_THROW(executor.spin());});

  auto start = std::chrono::steady_clock::now();
  while (!timer_completed.load() && (std::chrono::steady_clock::now() - start) < 10s) {
    std::this_thread::sleep_for(1ms);
  }
  EXPECT_TRUE(timer_completed.load())
    << "timer did not fire on the spin that followed a cancel-before-spin";

  executor.cancel();
  second_spinner.join();
  executor.remove_node(this->node, true);
}

// Cancel-before-spin must also be honored by spin_some(), spin_all(),
// spin_once(), and spin_until_future_complete().
TYPED_TEST(TestExecutors, cancelBeforeNonBlockingSpinVariantsDoNotHang)
{
  using ExecutorType = TypeParam;
  ExecutorType executor;
  executor.add_node(this->node);

  // spin_some()
  {
    executor.cancel();
    auto start = std::chrono::steady_clock::now();
    EXPECT_NO_THROW(executor.spin_some(10s));
    EXPECT_LT(std::chrono::steady_clock::now() - start, 1s)
      << "spin_some() blocked after cancel() was called before it";
  }

  // spin_all()
  {
    executor.cancel();
    auto start = std::chrono::steady_clock::now();
    EXPECT_NO_THROW(executor.spin_all(10s));
    EXPECT_LT(std::chrono::steady_clock::now() - start, 1s)
      << "spin_all() blocked after cancel() was called before it";
  }

  // spin_once()
  {
    executor.cancel();
    auto start = std::chrono::steady_clock::now();
    EXPECT_NO_THROW(executor.spin_once(10s));
    EXPECT_LT(std::chrono::steady_clock::now() - start, 1s)
      << "spin_once() blocked after cancel() was called before it";
  }

  // spin_until_future_complete() must report INTERRUPTED, not block.
  {
    std::promise<bool> never_set;
    auto future = never_set.get_future().share();
    executor.cancel();
    auto start = std::chrono::steady_clock::now();
    rclcpp::FutureReturnCode ret = rclcpp::FutureReturnCode::TIMEOUT;
    EXPECT_NO_THROW(ret = executor.spin_until_future_complete(future, 10s));
    EXPECT_LT(std::chrono::steady_clock::now() - start, 1s)
      << "spin_until_future_complete() blocked after cancel() was called before it";
    EXPECT_EQ(ret, rclcpp::FutureReturnCode::INTERRUPTED);
  }

  executor.remove_node(this->node, true);
}

// cancel() must not clear the spinning state itself; is_spinning() has to
// stay true until the spin function actually returns, even if the executor
// is still busy executing a callback when cancel() is issued.
TYPED_TEST(TestExecutors, isSpinningRemainsTrueUntilSpinReturns)
{
  using ExecutorType = TypeParam;
  ExecutorType executor;

  std::promise<void> callback_started;
  std::promise<void> release_callback;
  std::future<void> release_future = release_callback.get_future();
  std::atomic<bool> callback_entered{false};
  auto timer = this->node->create_wall_timer(
    1ms,
    [&]() {
      if (callback_entered.exchange(true)) {
        return;
      }
      callback_started.set_value();
      // Block inside the callback until the test releases it.
      release_future.wait();
    });
  executor.add_node(this->node);

  std::thread spinner([&]() {EXPECT_NO_THROW(executor.spin());});

  // Wait until the executor is busy inside the timer callback.
  callback_started.get_future().wait();

  executor.cancel();

  // The spin thread is still blocked inside the callback, so the executor
  // must still report that it is spinning.
  EXPECT_TRUE(executor.is_spinning())
    << "is_spinning() returned false after cancel() while a callback was still running";

  release_callback.set_value();
  spinner.join();
  EXPECT_FALSE(executor.is_spinning());
  executor.remove_node(this->node, true);
}

TYPED_TEST(TestExecutors, spinWhileAlreadySpinning)
{
  using ExecutorType = TypeParam;
  ExecutorType executor;

  std::atomic_bool timer_completed = false;
  auto timer = this->node->create_wall_timer(
    1ms, [&]() {
      timer_completed.store(true);
    });

  executor.add_node(this->node);
  std::thread spinner([&]() {executor.spin();});

  // Sleep for a short time to verify executor.spin() is going, and didn't throw.
  auto start = std::chrono::steady_clock::now();
  while (!timer_completed.load() && (std::chrono::steady_clock::now() - start) < 10s) {
    std::this_thread::sleep_for(1ms);
  }

  EXPECT_TRUE(timer_completed);
  EXPECT_THROW(executor.spin(), std::runtime_error);

  // Shutdown needs to be called before join, so that executor.spin() returns.
  executor.cancel();
  spinner.join();
  executor.remove_node(this->node, true);
}

// Check executor exits immediately if future is complete.
TYPED_TEST(TestExecutors, testSpinUntilFutureComplete)
{
  using ExecutorType = TypeParam;
  ExecutorType executor;
  executor.add_node(this->node);

  // test success of an immediately finishing future
  std::promise<bool> promise;
  std::future<bool> future = promise.get_future();
  promise.set_value(true);

  // spin_until_future_complete is expected to exit immediately, but would block up until its
  // timeout if the future is not checked before spin_once_impl.
  auto start = std::chrono::steady_clock::now();
  auto shared_future = future.share();
  auto ret = executor.spin_until_future_complete(shared_future, 1s);
  executor.remove_node(this->node, true);
  // Check it didn't reach timeout
  EXPECT_GT(500ms, (std::chrono::steady_clock::now() - start));
  EXPECT_EQ(rclcpp::FutureReturnCode::SUCCESS, ret);
}

// Same test, but uses a shared future.
TYPED_TEST(TestExecutors, testSpinUntilSharedFutureComplete)
{
  using ExecutorType = TypeParam;
  ExecutorType executor;
  executor.add_node(this->node);

  // test success of an immediately finishing future
  std::promise<bool> promise;
  std::future<bool> future = promise.get_future();
  promise.set_value(true);

  // spin_until_future_complete is expected to exit immediately, but would block up until its
  // timeout if the future is not checked before spin_once_impl.
  auto shared_future = future.share();
  auto start = std::chrono::steady_clock::now();
  auto ret = executor.spin_until_future_complete(shared_future, 1s);
  executor.remove_node(this->node, true);

  // Check it didn't reach timeout
  EXPECT_GT(500ms, (std::chrono::steady_clock::now() - start));
  EXPECT_EQ(rclcpp::FutureReturnCode::SUCCESS, ret);
}

// For a longer running future that should require several iterations of spin_once
TYPED_TEST(TestExecutors, testSpinUntilFutureCompleteNoTimeout)
{
  using ExecutorType = TypeParam;
  ExecutorType executor;
  executor.add_node(this->node);

  // This future doesn't immediately terminate, so some work gets performed.
  std::future<void> future = std::async(
    std::launch::async,
    [this]() {
      auto start = std::chrono::steady_clock::now();
      while (this->callback_count < 1 && (std::chrono::steady_clock::now() - start) < 1s) {
        std::this_thread::sleep_for(1ms);
      }
    });

  std::atomic<bool> spin_exited = false;

  // Timeout set to negative for no timeout.
  std::thread spinner([&]() {
      auto ret = executor.spin_until_future_complete(future, -1s);
      EXPECT_EQ(rclcpp::FutureReturnCode::SUCCESS, ret);
      executor.remove_node(this->node, true);
      executor.cancel();
      spin_exited = true;
    });

  // Do some work for longer than the future needs.
  for (int i = 0; i < 100; ++i) {
    this->publisher->publish(test_msgs::msg::Empty());
    std::this_thread::sleep_for(1ms);
    if (spin_exited) {
      break;
    }
  }

  // Not testing accuracy, just want to make sure that some work occurred.
  EXPECT_LT(0, this->callback_count);

  // If this fails, the test will probably crash because spinner goes out of scope while the thread
  // is active. However, it beats letting this run until the gtest timeout.
  ASSERT_TRUE(spin_exited);
  executor.cancel();
  spinner.join();
}

// Check spin_until_future_complete timeout works as expected
TYPED_TEST(TestExecutors, testSpinUntilFutureCompleteWithTimeout)
{
  using ExecutorType = TypeParam;
  ExecutorType executor;
  executor.add_node(this->node);

  std::atomic<bool> spin_exited = false;

  // Needs to run longer than spin_until_future_complete's timeout.
  std::future<void> future = std::async(
    std::launch::async,
    [&spin_exited]() {
      auto start = std::chrono::steady_clock::now();
      while (!spin_exited && (std::chrono::steady_clock::now() - start) < 1s) {
        std::this_thread::sleep_for(1ms);
      }
    });

  // Short timeout
  std::thread spinner([&]() {
      auto ret = executor.spin_until_future_complete(future, 1ms);
      EXPECT_EQ(rclcpp::FutureReturnCode::TIMEOUT, ret);
      executor.remove_node(this->node, true);
      spin_exited = true;
    });

  // Do some work for longer than timeout needs.
  for (int i = 0; i < 100; ++i) {
    this->publisher->publish(test_msgs::msg::Empty());
    std::this_thread::sleep_for(1ms);
    if (spin_exited) {
      break;
    }
  }

  EXPECT_TRUE(spin_exited);
  spinner.join();
}

// Helper function to convert chrono durations into a scalar that GoogleTest
// can more easily compare and print.
template<typename DurationT>
auto
to_nanoseconds_helper(DurationT duration)
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(duration).count();
}

// The purpose of this test is to check that the ExecutorT.spin_some() method:
//   - works nominally (it can execute entities)
//   - it can execute multiple items at once
//   - it does not wait for work to be available before returning
TYPED_TEST(TestExecutors, spinSome)
{
  using ExecutorType = TypeParam;

  // Use an isolated callback group to avoid interference from any housekeeping
  // items that may be in the default callback group of the node.
  constexpr bool automatically_add_to_executor_with_node = false;
  auto isolated_callback_group = this->node->create_callback_group(
    rclcpp::CallbackGroupType::MutuallyExclusive,
    automatically_add_to_executor_with_node);

  // Check that spin_some() returns quickly when there is no work to be done.
  // This can be a false positive if there is somehow some work for the executor
  // to do that has not been considered, but the isolated callback group should
  // avoid that.
  {
    ExecutorType executor;
    executor.add_callback_group(isolated_callback_group, this->node->get_node_base_interface());

    auto start = std::chrono::steady_clock::now();
    // spin_some with some non-trival "max_duration" and check that it does not
    // take anywhere near that long to execute.
    constexpr auto max_duration = 10s;
    executor.spin_some(max_duration);
    EXPECT_LT(
      to_nanoseconds_helper(std::chrono::steady_clock::now() - start),
      to_nanoseconds_helper(max_duration / 2))
      << "spin_some() took a long time to execute when it should have done "
      << "nothing and should not have blocked either, but this could be a "
      << "false negative if the computer is really slow";
  }

  // Check that having one thing ready gets executed by spin_some().
  auto waitable_interfaces = this->node->get_node_waitables_interface();
  auto my_waitable1 = std::make_shared<TestWaitable>();
  waitable_interfaces->add_waitable(my_waitable1, isolated_callback_group);
  {
    ExecutorType executor;
    executor.add_callback_group(isolated_callback_group, this->node->get_node_base_interface());

    my_waitable1->trigger();

    // The long duration should not matter, as executing the waitable is
    // non-blocking, and spin_some() should exit after completing the available
    // work.
    auto start = std::chrono::steady_clock::now();
    constexpr auto max_duration = 10s;
    executor.spin_some(max_duration);
    EXPECT_LT(
      to_nanoseconds_helper(std::chrono::steady_clock::now() - start),
      to_nanoseconds_helper(max_duration / 2))
      << "spin_some() took a long time to execute when it should have very "
      << "little to do and should not have blocked either, but this could be a "
      << "false negative if the computer is really slow";

    EXPECT_EQ(my_waitable1->get_count(), 1u)
      << "spin_some() failed to execute a waitable that was triggered";
  }

  // Check that multiple things being ready are executed by spin_some().
  auto my_waitable2 = std::make_shared<TestWaitable>();
  waitable_interfaces->add_waitable(my_waitable2, isolated_callback_group);
  {
    ExecutorType executor;
    executor.add_callback_group(isolated_callback_group, this->node->get_node_base_interface());

    const size_t original_my_waitable1_count = my_waitable1->get_count();
    my_waitable1->trigger();
    my_waitable2->trigger();

    // The long duration should not matter, as executing the waitable is
    // non-blocking, and spin_some() should exit after completing the available
    // work.
    auto start = std::chrono::steady_clock::now();
    constexpr auto max_duration = 10s;
    executor.spin_some(max_duration);
    EXPECT_LT(
      to_nanoseconds_helper(std::chrono::steady_clock::now() - start),
      to_nanoseconds_helper(max_duration / 2))
      << "spin_some() took a long time to execute when it should have very "
      << "little to do and should not have blocked either, but this could be a "
      << "false negative if the computer is really slow";

    EXPECT_EQ(my_waitable1->get_count(), original_my_waitable1_count + 1)
      << "spin_some() failed to execute a waitable that was triggered";
    EXPECT_EQ(my_waitable2->get_count(), 1u)
      << "spin_some() failed to execute a waitable that was triggered";
  }
}

// The purpose of this test is to check that a max_duration of 0 means "no limit":
//   - spin_some() executes all the work that was ready when it was called
//   - spin_all(0) executes work until none is left
TYPED_TEST(TestExecutors, spinSomeAndSpinAllWithoutMaxDuration)
{
  using ExecutorType = TypeParam;

  // Use an isolated callback group to avoid interference from any housekeeping
  // items that may be in the default callback group of the node.
  constexpr bool automatically_add_to_executor_with_node = false;
  auto isolated_callback_group = this->node->create_callback_group(
    rclcpp::CallbackGroupType::MutuallyExclusive,
    automatically_add_to_executor_with_node);

  // The callbacks take some time, so that the clock has always advanced
  // after the first one was executed.
  auto slow_callback = []() {
      std::this_thread::sleep_for(1ms);
    };

  constexpr size_t number_of_waitables = 5u;
  auto waitable_interfaces = this->node->get_node_waitables_interface();
  std::vector<std::shared_ptr<TestWaitable>> waitables;
  for (size_t i = 0; i < number_of_waitables; ++i) {
    waitables.push_back(std::make_shared<TestWaitable>());
    waitables.back()->set_on_execute_callback(slow_callback);
    waitable_interfaces->add_waitable(waitables.back(), isolated_callback_group);
  }

  auto number_of_waitables_executed = [&waitables]() {
      size_t count = 0;
      for (const auto & waitable : waitables) {
        count += waitable->get_count();
      }
      return count;
    };

  ExecutorType executor;
  executor.add_callback_group(isolated_callback_group, this->node->get_node_base_interface());

  for (const auto & waitable : waitables) {
    waitable->trigger();
  }
  executor.spin_some();
  EXPECT_EQ(number_of_waitables_executed(), number_of_waitables)
    << "spin_some() without a max_duration did not execute all the ready waitables";

  // The deprecated EventsExecutor rejects a max_duration of 0 in spin_all()
  RCPPUTILS_DEPRECATION_WARNING_OFF_START
  if (std::is_same<ExecutorType, rclcpp::experimental::executors::EventsExecutor>()) {
    return;
  }
  RCPPUTILS_DEPRECATION_WARNING_OFF_STOP

  for (const auto & waitable : waitables) {
    waitable->trigger();
  }
  executor.spin_all(0ns);
  EXPECT_EQ(number_of_waitables_executed(), 2u * number_of_waitables)
    << "spin_all() with a max_duration of 0 did not execute all the ready waitables";
}

// The purpose of this test is to check that the ExecutorT.spin_some() method:
//   - does not continue executing after max_duration has elapsed
TYPED_TEST(TestExecutorsStable, spinSomeMaxDuration)
{
  using ExecutorType = TypeParam;

  // Use an isolated callback group to avoid interference from any housekeeping
  // items that may be in the default callback group of the node.
  constexpr bool automatically_add_to_executor_with_node = false;
  auto isolated_callback_group = this->node->create_callback_group(
    rclcpp::CallbackGroupType::MutuallyExclusive,
    automatically_add_to_executor_with_node);

  // Set up a situation with two waitables that take time to execute, such that
  // the time it takes to execute two waitables far exceeds the max_duration
  // given to spin_some(), which should result in spin_some() starting to
  // execute one of them, have the max duration elapse, finish executing one
  // of them, then returning before starting on the second.
  constexpr auto max_duration = 100ms;  // relatively short because we expect to exceed it
  constexpr auto waitable_callback_duration = max_duration * 2;
  auto long_running_callback = [&waitable_callback_duration]() {
      std::this_thread::sleep_for(waitable_callback_duration);
    };

  auto waitable_interfaces = this->node->get_node_waitables_interface();

  auto my_waitable1 = std::make_shared<TestWaitable>();
  my_waitable1->set_on_execute_callback(long_running_callback);
  waitable_interfaces->add_waitable(my_waitable1, isolated_callback_group);

  auto my_waitable2 = std::make_shared<TestWaitable>();
  my_waitable2->set_on_execute_callback(long_running_callback);
  waitable_interfaces->add_waitable(my_waitable2, isolated_callback_group);

  my_waitable1->trigger();
  my_waitable2->trigger();

  ExecutorType executor;
  executor.add_callback_group(isolated_callback_group, this->node->get_node_base_interface());

  auto start = std::chrono::steady_clock::now();
  // spin_some and check that it does not take longer than two of waitable_callback_duration,
  // nor significantly less than a single waitable_callback_duration.
  executor.spin_some(max_duration);
  auto spin_some_run_time = std::chrono::steady_clock::now() - start;
  EXPECT_GT(
    to_nanoseconds_helper(spin_some_run_time),
    to_nanoseconds_helper(waitable_callback_duration / 2))
    << "spin_some() took less than half the expected time to execute a single "
    << "waitable, which implies it did not actually execute one when it was "
    << "expected to";
  EXPECT_LT(
    to_nanoseconds_helper(spin_some_run_time),
    to_nanoseconds_helper(waitable_callback_duration * 2))
    << "spin_some() took longer than expected to execute by a significant margin, but "
    << "this could be a false positive on a very slow computer";

  // check that exactly one of the waitables were executed (do not depend on a specific order)
  size_t number_of_waitables_executed = my_waitable1->get_count() + my_waitable2->get_count();
  EXPECT_EQ(number_of_waitables_executed, 1u)
    << "expected exactly one of the two waitables to be executed, but "
    << "my_waitable1->get_count(): " << my_waitable1->get_count() << " and "
    << "my_waitable2->get_count(): " << my_waitable2->get_count();
}

// Check spin_node_until_future_complete with node base pointer
TYPED_TEST(TestExecutors, testSpinNodeUntilFutureCompleteNodeBasePtr)
{
  using ExecutorType = TypeParam;
  ExecutorType executor;

  std::promise<bool> promise;
  std::future<bool> future = promise.get_future();
  promise.set_value(true);

  auto shared_future = future.share();
  auto ret = rclcpp::executors::spin_node_until_future_complete(
    executor, this->node->get_node_base_interface(), shared_future, 1s);
  EXPECT_EQ(rclcpp::FutureReturnCode::SUCCESS, ret);
}

// Check spin_node_until_future_complete with node pointer
TYPED_TEST(TestExecutors, testSpinNodeUntilFutureCompleteNodePtr)
{
  using ExecutorType = TypeParam;
  ExecutorType executor;

  std::promise<bool> promise;
  std::future<bool> future = promise.get_future();
  promise.set_value(true);

  auto shared_future = future.share();
  auto ret = rclcpp::executors::spin_node_until_future_complete(
    executor, this->node, shared_future, 1s);
  EXPECT_EQ(rclcpp::FutureReturnCode::SUCCESS, ret);
}

// Check spin_until_future_complete can be properly interrupted.
TYPED_TEST(TestExecutors, testSpinUntilFutureCompleteInterrupted)
{
  using ExecutorType = TypeParam;
  ExecutorType executor;
  executor.add_node(this->node);

  std::atomic<bool> spin_exited = false;

  // This needs to block longer than it takes to get to the shutdown call below and for
  // spin_until_future_complete to return
  std::future<void> future = std::async(
    std::launch::async,
    [&spin_exited]() {
      auto start = std::chrono::steady_clock::now();
      while (!spin_exited && (std::chrono::steady_clock::now() - start) < 1s) {
        std::this_thread::sleep_for(1ms);
      }
    });

  // Long timeout
  std::thread spinner([&spin_exited, &executor, &future]() {
      auto ret = executor.spin_until_future_complete(future, 1s);
      EXPECT_EQ(rclcpp::FutureReturnCode::INTERRUPTED, ret);
      spin_exited = true;
    });

  // Do some minimal work
  this->publisher->publish(test_msgs::msg::Empty());
  std::this_thread::sleep_for(1ms);

  // Force interruption
  rclcpp::shutdown();

  // Give it time to exit
  auto start = std::chrono::steady_clock::now();
  while (!spin_exited && (std::chrono::steady_clock::now() - start) < 1s) {
    std::this_thread::sleep_for(1ms);
  }

  EXPECT_TRUE(spin_exited);
  spinner.join();
}

// Check spin_until_future_complete with node base pointer (instantiates its own executor)
TEST(TestExecutors, testSpinUntilFutureCompleteNodeBasePtr)
{
  rclcpp::init(0, nullptr);

  {
    auto node = std::make_shared<rclcpp::Node>("node");

    std::promise<bool> promise;
    std::future<bool> future = promise.get_future();
    promise.set_value(true);

    auto shared_future = future.share();
    auto ret = rclcpp::spin_until_future_complete(
      node->get_node_base_interface(), shared_future, 1s);
    EXPECT_EQ(rclcpp::FutureReturnCode::SUCCESS, ret);
  }

  rclcpp::shutdown();
}

// Check spin_until_future_complete with node pointer (instantiates its own executor)
TEST(TestExecutors, testSpinUntilFutureCompleteNodePtr)
{
  rclcpp::init(0, nullptr);

  {
    auto node = std::make_shared<rclcpp::Node>("node");

    std::promise<bool> promise;
    std::future<bool> future = promise.get_future();
    promise.set_value(true);

    auto shared_future = future.share();
    auto ret = rclcpp::spin_until_future_complete(node, shared_future, 1s);
    EXPECT_EQ(rclcpp::FutureReturnCode::SUCCESS, ret);
  }

  rclcpp::shutdown();
}

// Check spin functions with non default context
TYPED_TEST(TestExecutors, testSpinWithNonDefaultContext)
{
  using ExecutorType = TypeParam;

  auto non_default_context = std::make_shared<rclcpp::Context>();
  non_default_context->init(0, nullptr);

  {
    auto node =
      std::make_unique<rclcpp::Node>("node", rclcpp::NodeOptions().context(non_default_context));

    rclcpp::ExecutorOptions options;
    options.context = non_default_context;
    ExecutorType executor(options);
    EXPECT_NO_THROW(executor.add_node(node->get_node_base_interface()));

    EXPECT_NO_THROW(executor.spin_some());

    EXPECT_NO_THROW(executor.spin_all(1s));

    auto check_spin_until_future_complete = [&]() {
        std::promise<bool> promise;
        std::future<bool> future = promise.get_future();
        promise.set_value(true);

        auto shared_future = future.share();
        auto ret = executor.spin_until_future_complete(shared_future, 1s);
        EXPECT_EQ(rclcpp::FutureReturnCode::SUCCESS, ret);
      };
    EXPECT_NO_THROW(check_spin_until_future_complete());
  }

  rclcpp::shutdown(non_default_context);
}
