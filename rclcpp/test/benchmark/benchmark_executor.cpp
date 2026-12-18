// Copyright 2020 Open Source Robotics Foundation, Inc.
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

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "performance_test_fixture/performance_test_fixture.hpp"

#include "rclcpp/callback_group.hpp"
#include "rclcpp/exceptions.hpp"
#include "rclcpp/executors.hpp"
#include "rclcpp/executors/events_cbg_executor/events_cbg_executor.hpp"
#include "rclcpp/executors/multi_threaded_executor.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/future_return_code.hpp"
#include "rclcpp/guard_condition.hpp"
#include "rclcpp/node.hpp"
#include "rclcpp/publisher.hpp"
#include "rclcpp/publisher_base.hpp"
#include "rclcpp/publisher_options.hpp"
#include "rclcpp/qos.hpp"
#include "rclcpp/subscription.hpp"
#include "rclcpp/subscription_options.hpp"
#include "rclcpp/timer.hpp"
#include "rclcpp/utilities.hpp"
#include "rclcpp/waitable.hpp"
#include "rcpputils/scope_exit.hpp"
#include "test_msgs/msg/empty.hpp"

using namespace std::chrono_literals;
using performance_test_fixture::PerformanceTest;

constexpr unsigned int kNumberOfNodes = 1;
constexpr unsigned int kNumberOfPubSubs = 10;

class PerformanceTestExecutor : public PerformanceTest
{
public:
  void SetUp(benchmark::State & st)
  {
    rclcpp::init(0, nullptr);
    callback_count = 0;
    for (unsigned int i = 0u; i < kNumberOfNodes; i++) {
      nodes.push_back(std::make_shared<rclcpp::Node>("my_node_" + std::to_string(i)));

      for (unsigned int j = 0u; j < kNumberOfPubSubs; j++) {
        publishers.push_back(
          nodes[i]->create_publisher<test_msgs::msg::Empty>(
            "/thread" + std::to_string(st.thread_index()) + "/empty_msgs_" + std::to_string(i) +
            "_" + std::to_string(j), rclcpp::QoS(10)));

        auto callback = [this](test_msgs::msg::Empty::ConstSharedPtr) {this->callback_count++;};
        subscriptions.push_back(
          nodes[i]->create_subscription<test_msgs::msg::Empty>(
            "/thread" + std::to_string(st.thread_index()) + "/empty_msgs_" + std::to_string(i) +
            "_" + std::to_string(j), rclcpp::QoS(10), std::move(callback)));
      }
    }
    PerformanceTest::SetUp(st);
  }
  void TearDown(benchmark::State & st)
  {
    PerformanceTest::TearDown(st);
    subscriptions.clear();
    publishers.clear();
    nodes.clear();
    rclcpp::shutdown();
  }

  template<class Executor>
  void executor_spin_some(benchmark::State & st)
  {
    Executor executor;
    for (unsigned int i = 0u; i < kNumberOfNodes; i++) {
      executor.add_node(nodes[i]);
    }
    while (subscriptions.front()->get_publisher_count() == 0) {
      std::this_thread::sleep_for(10ms);
    }

    // precompute executer internals
    publishers[0]->publish(empty_msgs);
    executor.spin_some(100ms);

    if (callback_count == 0) {
      st.SkipWithError("No message was received");
    }

    callback_count = 0;
    reset_heap_counters();

    for (auto _ : st) {
      (void)_;
      st.PauseTiming();
      for (auto & pub : publishers) {
        pub->publish(empty_msgs);
      }
      std::this_thread::yield();
      st.ResumeTiming();

      callback_count = 0;
      executor.spin_some(1000ms);
      if (callback_count < publishers.size()) {
        st.SkipWithError("Not all messages were received");
      }
    }
    if (callback_count == 0) {
      st.SkipWithError("No message was received");
    }
  }

  template<class Executor>
  void benchmark_wait_for_work(benchmark::State & st)
  {
    class ExecutorDerived : public Executor
    {
public:
      void call_wait_for_work(std::chrono::nanoseconds timeout)
      {
        Executor::wait_for_work(timeout);
      }
    };

    ExecutorDerived executor;
    for (unsigned int i = 0u; i < kNumberOfNodes; i++) {
      executor.add_node(nodes[i]);
    }
    while (subscriptions.front()->get_publisher_count() == 0) {
      std::this_thread::sleep_for(10ms);
    }
    // we need one ready event
    publishers[0]->publish(empty_msgs);
    executor.spin_some(100ms);
    if (callback_count == 0) {
      st.SkipWithError("No message was received");
    }

    reset_heap_counters();

    for (auto _ : st) {
      (void)_;

      st.PauseTiming();
      // we need one ready event
      publishers[0]->publish(empty_msgs);
      st.ResumeTiming();


      executor.call_wait_for_work(100ms);
      st.PauseTiming();
      executor.spin_some(100ms);
      st.ResumeTiming();
    }
  }

  template<class Executer>
  void benchmark_wait_for_work_force_rebuild(benchmark::State & st)
  {
    class ExecuterDerived : public Executer
    {
public:
      void call_wait_for_work(std::chrono::nanoseconds timeout)
      {
        Executer::wait_for_work(timeout);
      }
    };

    ExecuterDerived executor;
    for (unsigned int i = 0u; i < kNumberOfNodes; i++) {
      executor.add_node(nodes[i]);
    }

    while (subscriptions.front()->get_publisher_count() == 0) {
      std::this_thread::sleep_for(10ms);
    }

    // we need one ready event
    publishers[0]->publish(empty_msgs);

    executor.spin_some(100ms);
    if (callback_count == 0) {
      st.SkipWithError("No message was received");
    }

    // only need to force a waitset rebuild
    rclcpp::PublisherBase::SharedPtr somePub;

    reset_heap_counters();

    for (auto _ : st) {
      (void)_;

      st.PauseTiming();
      somePub = nodes[0]->create_publisher<test_msgs::msg::Empty>(
        "/foo", rclcpp::QoS(10));
      // we need one ready event
      publishers[0]->publish(empty_msgs);
      st.ResumeTiming();


      executor.call_wait_for_work(std::chrono::nanoseconds::zero());
      st.PauseTiming();
      executor.spin_some(100ms);
      st.ResumeTiming();
    }
  }
  test_msgs::msg::Empty empty_msgs;
  std::vector<rclcpp::Node::SharedPtr> nodes;
  std::vector<rclcpp::Publisher<test_msgs::msg::Empty>::SharedPtr> publishers;
  std::vector<rclcpp::Subscription<test_msgs::msg::Empty>::SharedPtr> subscriptions;
  size_t callback_count;
};


BENCHMARK_F(PerformanceTestExecutor, single_thread_executor_spin_some)(benchmark::State & st)
{
  executor_spin_some<rclcpp::executors::SingleThreadedExecutor>(st);
}

BENCHMARK_F(PerformanceTestExecutor, multi_thread_executor_spin_some)(benchmark::State & st)
{
  executor_spin_some<rclcpp::executors::MultiThreadedExecutor>(st);
}

BENCHMARK_F(PerformanceTestExecutor, cbg_executor_spin_some)(benchmark::State & st)
{
  executor_spin_some<rclcpp::executors::EventsCBGExecutor>(st);
}


BENCHMARK_F(PerformanceTestExecutor, single_thread_executor_wait_for_work)(benchmark::State & st)
{
  benchmark_wait_for_work<rclcpp::executors::SingleThreadedExecutor>(st);
}

BENCHMARK_F(PerformanceTestExecutor, multi_thread_executor_wait_for_work)(benchmark::State & st)
{
  benchmark_wait_for_work<rclcpp::executors::MultiThreadedExecutor>(st);
}

BENCHMARK_F(
  PerformanceTestExecutor,
  single_thread_executor_wait_for_work_rebuild)(benchmark::State & st)
{
  benchmark_wait_for_work_force_rebuild<rclcpp::executors::SingleThreadedExecutor>(st);
}

BENCHMARK_F(
  PerformanceTestExecutor,
  multi_thread_executor_wait_for_work_rebuild)(benchmark::State & st)
{
  benchmark_wait_for_work_force_rebuild<rclcpp::executors::MultiThreadedExecutor>(st);
}

class CallbackWaitable : public rclcpp::Waitable
{
public:
  CallbackWaitable() = default;

  void
  add_to_wait_set(rcl_wait_set_t & wait_set) override
  {
    rcl_ret_t ret = rcl_wait_set_add_guard_condition(
      &wait_set,
      &gc.get_rcl_guard_condition(), &gc_waitset_idx);
    if (RCL_RET_OK != ret) {
      rclcpp::exceptions::throw_from_rcl_error(
        ret, "failed to add guard condition to wait set");
    }

    if (has_trigger) {
      gc.trigger();
    }
  }

  void trigger()
  {
    has_trigger = true;
    gc.trigger();
  }

  bool
  is_ready(const rcl_wait_set_t & wait_set) override
  {
    return wait_set.guard_conditions[gc_waitset_idx];
  }

  std::shared_ptr<void>
  take_data() override
  {
    return nullptr;
  }

  std::shared_ptr<void>
  take_data_by_entity_id(size_t id) override
  {
    (void) id;
    return nullptr;
  }

  void
  execute(const std::shared_ptr<void> & data) override
  {
    has_trigger = false;
    (void) data;
    if (cb_fun) {
      cb_fun();
    }
  }

  void set_execute_callback_function(std::function<void(void)> cb_fun_in)
  {
    cb_fun = std::move(cb_fun_in);
  }

  size_t
  get_number_of_ready_guard_conditions() override {return 1;}


  void
  set_on_ready_callback(std::function<void(size_t, int)> callback) override
  {
    auto gc_callback = [callback](size_t count) {
        callback(count, 0);
      };
    gc.set_on_trigger_callback(gc_callback);
  }

  void
  clear_on_ready_callback() override
  {
    gc.set_on_trigger_callback(nullptr);
  }

  std::vector<std::shared_ptr<rclcpp::TimerBase>>
  get_timers() const override
  {
    return {};
  }

private:
  std::atomic<bool> has_trigger = false;
  std::function<void(void)> cb_fun;
  size_t gc_waitset_idx = 0;
  rclcpp::GuardCondition gc;
};

class CascadedPerformanceTestExecutor : public PerformanceTest
{
  std::mutex cond_mutex;
  std::condition_variable cascade_done;
  std::vector<std::shared_ptr<CallbackWaitable>> waitables;
  bool last_cb_triggered;

public:
  void SetUp(benchmark::State & st)
  {
    rclcpp::init(0, nullptr);
    callback_count = 0;
    for (unsigned int i = 0u; i < kNumberOfNodes; i++) {
      nodes.push_back(std::make_shared<rclcpp::Node>("my_node_" + std::to_string(i)));

      for (unsigned int j = 0u; j < kNumberOfPubSubs; j++) {
        std::string topicName = "/thread" + std::to_string(st.thread_index()) + "/empty_msgs_" +
          std::to_string(i) +
          "_" + std::to_string(j);


        publishers.push_back(
          nodes[i]->create_publisher<test_msgs::msg::Empty>(topicName,
              rclcpp::QoS(10)));

        auto callback = [this, i, j](test_msgs::msg::Empty::ConstSharedPtr) {
            if(j == kNumberOfPubSubs - 1) {
              if (i == kNumberOfNodes - 1) {
                this->callback_count++;
                {
                  std::unique_lock<std::mutex> lk(cond_mutex);

                  last_cb_triggered = true;
                }
                cascade_done.notify_all();
                return;
              }
            }

            size_t next = i * kNumberOfPubSubs + j + 1;
            publishers[next]->publish(empty_msgs);
          };
        subscriptions.push_back(
          nodes[i]->create_subscription<test_msgs::msg::Empty>(topicName, rclcpp::QoS(10),
          std::move(callback)));
      }

      auto waitable_interfaces = nodes.back()->get_node_waitables_interface();

      for(size_t i = 0; i < 5; i++) {
        auto callback_waitable = std::make_shared<CallbackWaitable>();
        waitables.push_back(callback_waitable);
        waitable_interfaces->add_waitable(callback_waitable, nullptr);
      }
    }
    for (unsigned int i = 0u; i < waitables.size(); i++) {
      if (i == waitables.size() - 1) {
        waitables[i]->set_execute_callback_function(
          [this]() {
            {
              std::unique_lock<std::mutex> lk(cond_mutex);
              last_cb_triggered = true;
            }
            cascade_done.notify_all();
          });
      } else {
        waitables[i]->set_execute_callback_function(
          [this, i]() {
            waitables[i + 1]->trigger();
          });
      }
    }
    PerformanceTest::SetUp(st);
  }
  void TearDown(benchmark::State & st)
  {
    PerformanceTest::TearDown(st);
    subscriptions.clear();
    publishers.clear();
    nodes.clear();
    waitables.clear();
    last_cb_triggered = false;
    rclcpp::shutdown();
  }

  template<class Executer>
  void executor_spin_some(benchmark::State & st)
  {
    Executer executor;
    for (unsigned int i = 0u; i < kNumberOfNodes; i++) {
      executor.add_node(nodes[i]);
    }

    // precompute the executor internals
    executor.spin_some(100ms);

    while (subscriptions.front()->get_publisher_count() == 0) {
      std::this_thread::sleep_for(10ms);
    }

    callback_count = 0;
    reset_heap_counters();

    std::mutex cond_mutex;
    std::unique_lock<std::mutex> lk(cond_mutex);
    auto thread = std::thread(
      [&executor] {
        executor.spin();
      });

    for (auto _ : st) {
      (void)_;
      last_cb_triggered = false;

      // start the cascasde
      waitables[0]->trigger();

      cascade_done.wait_for(lk, 500ms);

      if (!last_cb_triggered) {
        st.SkipWithError("No message was received");
      }
    }

    executor.cancel();

    thread.join();

    if (!last_cb_triggered) {
      st.SkipWithError("No message was received");
    }
  }

  test_msgs::msg::Empty empty_msgs;
  std::vector<rclcpp::Node::SharedPtr> nodes;
  std::vector<rclcpp::Publisher<test_msgs::msg::Empty>::SharedPtr> publishers;
  std::vector<rclcpp::Subscription<test_msgs::msg::Empty>::SharedPtr> subscriptions;
  size_t callback_count;
};


BENCHMARK_F(
  CascadedPerformanceTestExecutor,
  single_thread_executor_spin)(benchmark::State & st)
{
  executor_spin_some<rclcpp::executors::SingleThreadedExecutor>(st);
}

BENCHMARK_F(CascadedPerformanceTestExecutor, multi_thread_executor_spin)(benchmark::State & st)
{
  executor_spin_some<rclcpp::executors::MultiThreadedExecutor>(st);
}

BENCHMARK_F(CascadedPerformanceTestExecutor, cbg_executor_spin)(benchmark::State & st)
{
  executor_spin_some<rclcpp::executors::EventsCBGExecutor>(st);
}

class PerformanceTestExecutorMultipleCallbackGroups : public PerformanceTest
{
public:
//   static constexpr unsigned int kNumberOfNodes = 20;

  void SetUp(benchmark::State & st)
  {
    rclcpp::init(0, nullptr);
    callback_count = 0;
    for (unsigned int i = 0u; i < kNumberOfNodes; i++) {
      nodes.push_back(std::make_shared<rclcpp::Node>("my_node_" + std::to_string(i)));
      for (unsigned int j = 0u; j < kNumberOfPubSubs; j++) {
        callback_groups.push_back(
          nodes[i]->create_callback_group(
            rclcpp::CallbackGroupType::
            MutuallyExclusive));

        rclcpp::PublisherOptions pubOps;
        pubOps.callback_group = callback_groups.back();

        publishers.push_back(
          nodes[i]->create_publisher<test_msgs::msg::Empty>(
            "/thread" + std::to_string(st.thread_index()) + "/empty_msgs_" + std::to_string(i) +
            "_" + std::to_string(j), rclcpp::QoS(10), pubOps));

        rclcpp::SubscriptionOptions subOps;
        subOps.callback_group = callback_groups.back();

        auto callback = [this](test_msgs::msg::Empty::ConstSharedPtr) {this->callback_count++;};
        subscriptions.push_back(
          nodes[i]->create_subscription<test_msgs::msg::Empty>(
            "/thread" + std::to_string(st.thread_index()) + "/empty_msgs_" + std::to_string(i) +
            "_" + std::to_string(j), rclcpp::QoS(10), std::move(callback), subOps));
      }
    }
    PerformanceTest::SetUp(st);
  }
  void TearDown(benchmark::State & st)
  {
    PerformanceTest::TearDown(st);
    subscriptions.clear();
    publishers.clear();
    callback_groups.clear();
    nodes.clear();
    rclcpp::shutdown();
  }

  template<class Executer>
  void executor_spin_some(benchmark::State & st)
  {
    Executer executor;
    for (unsigned int i = 0u; i < kNumberOfNodes; i++) {
      executor.add_node(nodes[i]);
    }

    publishers.front()->publish(empty_msgs);
    executor.spin_some(100ms);

    callback_count = 0;
    reset_heap_counters();

    for (auto _ : st) {
      (void)_;
      st.PauseTiming();
      for (auto & pub : publishers) {
        pub->publish(empty_msgs);
      }
      // wait for the messages to arrive
      std::this_thread::yield();
      st.ResumeTiming();

      callback_count = 0;
      executor.spin_some(500ms);
      if (callback_count != publishers.size()) {
        st.SkipWithError("Not all message were received");
      }
    }
    if (callback_count == 0) {
      st.SkipWithError("No message was received");
    }
  }

  test_msgs::msg::Empty empty_msgs;
  std::vector<rclcpp::Node::SharedPtr> nodes;
  std::vector<rclcpp::Publisher<test_msgs::msg::Empty>::SharedPtr> publishers;
  std::vector<rclcpp::Subscription<test_msgs::msg::Empty>::SharedPtr> subscriptions;
  std::vector<rclcpp::CallbackGroup::SharedPtr> callback_groups;
  size_t callback_count;
};


BENCHMARK_F(
  PerformanceTestExecutorMultipleCallbackGroups,
  single_thread_executor_spin_some)(benchmark::State & st)
{
  executor_spin_some<rclcpp::executors::SingleThreadedExecutor>(st);
}

BENCHMARK_F(
  PerformanceTestExecutorMultipleCallbackGroups,
  multi_thread_executor_spin_some)(benchmark::State & st)
{
  executor_spin_some<rclcpp::executors::MultiThreadedExecutor>(st);
}

BENCHMARK_F(
  PerformanceTestExecutorMultipleCallbackGroups,
  cbg_executor_spin_some)(benchmark::State & st)
{
  executor_spin_some<rclcpp::executors::EventsCBGExecutor>(st);
}

class PerformanceTestExecutorSimple : public PerformanceTest
{
public:
  void SetUp(benchmark::State & st)
  {
    rclcpp::init(0, nullptr);
    node = std::make_shared<rclcpp::Node>("my_node");

    PerformanceTest::SetUp(st);
  }
  void TearDown(benchmark::State & st)
  {
    PerformanceTest::TearDown(st);
    node.reset();
    rclcpp::shutdown();
  }

  template<class Executor>
  void add_node(benchmark::State & st)
  {
    Executor executor;
    for (auto _ : st) {
      (void)_;
      executor.add_node(node);
      st.PauseTiming();
      executor.remove_node(node);
      st.ResumeTiming();
    }
  }

  template<class Executor>
  void remove_node(benchmark::State & st)
  {
    Executor executor;
    for (auto _ : st) {
      (void)_;
      st.PauseTiming();
      executor.add_node(node);
      st.ResumeTiming();
      executor.remove_node(node);
    }
  }


  template<class Executor>
  void spin_until_future_complete(benchmark::State & st)
  {
    Executor executor;
    // test success of an immediately finishing future
    std::promise<bool> promise;
    std::future<bool> future = promise.get_future();
    promise.set_value(true);
    auto shared_future = future.share();

    auto ret = executor.spin_until_future_complete(shared_future, 100ms);
    if (ret != rclcpp::FutureReturnCode::SUCCESS) {
      st.SkipWithError(rcutils_get_error_string().str);
    }

    reset_heap_counters();

    for (auto _ : st) {
      (void)_;
      ret = executor.spin_until_future_complete(shared_future, 100ms);
      if (ret != rclcpp::FutureReturnCode::SUCCESS) {
        st.SkipWithError(rcutils_get_error_string().str);
        break;
      }
    }
  }

  template<class Executor>
  void spin_node_until_future_complete(benchmark::State & st)
  {
    Executor executor;
    // test success of an immediately finishing future
    std::promise<bool> promise;
    std::future<bool> future = promise.get_future();
    promise.set_value(true);
    auto shared_future = future.share();

    auto ret = rclcpp::executors::spin_node_until_future_complete(
      executor, node, shared_future, 1s);
    if (ret != rclcpp::FutureReturnCode::SUCCESS) {
      st.SkipWithError(rcutils_get_error_string().str);
    }

    reset_heap_counters();

    for (auto _ : st) {
      (void)_;
      ret = rclcpp::executors::spin_node_until_future_complete(
        executor, node, shared_future, 1s);
      if (ret != rclcpp::FutureReturnCode::SUCCESS) {
        st.SkipWithError(rcutils_get_error_string().str);
        break;
      }
    }
  }

  rclcpp::Node::SharedPtr node;
};


BENCHMARK_F(PerformanceTestExecutorSimple, single_thread_executor_add_node)(benchmark::State & st)
{
  add_node<rclcpp::executors::SingleThreadedExecutor>(st);
}

BENCHMARK_F(
  PerformanceTestExecutorSimple, single_thread_executor_remove_node)(benchmark::State & st)
{
  remove_node<rclcpp::executors::SingleThreadedExecutor>(st);
}

BENCHMARK_F(PerformanceTestExecutorSimple, multi_thread_executor_add_node)(benchmark::State & st)
{
  add_node<rclcpp::executors::MultiThreadedExecutor>(st);
}

BENCHMARK_F(PerformanceTestExecutorSimple, multi_thread_executor_remove_node)(benchmark::State & st)
{
  remove_node<rclcpp::executors::MultiThreadedExecutor>(st);
}

BENCHMARK_F(PerformanceTestExecutorSimple, cbg_executor_add_node)(benchmark::State & st)
{
  add_node<rclcpp::executors::EventsCBGExecutor>(st);
}

BENCHMARK_F(PerformanceTestExecutorSimple, cbg_executor_remove_node)(benchmark::State & st)
{
  remove_node<rclcpp::executors::EventsCBGExecutor>(st);
}

BENCHMARK_F(
  PerformanceTestExecutorSimple,
  single_thread_executor_spin_node_until_future_complete)(benchmark::State & st)
{
  spin_node_until_future_complete<rclcpp::executors::SingleThreadedExecutor>(st);
}

BENCHMARK_F(
  PerformanceTestExecutorSimple,
  multi_thread_executor_spin_node_until_future_complete)(benchmark::State & st)
{
  spin_node_until_future_complete<rclcpp::executors::MultiThreadedExecutor>(st);
}

BENCHMARK_F(
  PerformanceTestExecutorSimple,
  cbg_executor_spin_node_until_future_complete)(benchmark::State & st)
{
  spin_node_until_future_complete<rclcpp::executors::EventsCBGExecutor>(st);
}

BENCHMARK_F(PerformanceTestExecutorSimple, spin_until_future_complete)(benchmark::State & st)
{
  // test success of an immediately finishing future
  std::promise<bool> promise;
  std::future<bool> future = promise.get_future();
  promise.set_value(true);
  auto shared_future = future.share();

  auto ret = rclcpp::spin_until_future_complete(node, shared_future, 1s);
  if (ret != rclcpp::FutureReturnCode::SUCCESS) {
    st.SkipWithError(rcutils_get_error_string().str);
  }

  reset_heap_counters();

  for (auto _ : st) {
    (void)_;
    ret = rclcpp::spin_until_future_complete(node, shared_future, 1s);
    if (ret != rclcpp::FutureReturnCode::SUCCESS) {
      st.SkipWithError(rcutils_get_error_string().str);
      break;
    }
  }
}

/// Events that arrive while the executor is spinning. Compared to the benchmarks above, the
/// events are spread over several callback groups, the callbacks take some time, and the
/// thread that creates the events sleeps while it waits. This is closer to a real system,
/// in which the events originate from the middleware or from timers.
class PerformanceTestExecutorLoad : public PerformanceTest
{
public:
  void SetUp(benchmark::State & st)
  {
    rclcpp::init(0, nullptr);
    node = std::make_shared<rclcpp::Node>("my_node");

    PerformanceTest::SetUp(st);
  }
  void TearDown(benchmark::State & st)
  {
    PerformanceTest::TearDown(st);
    node.reset();
    rclcpp::shutdown();
  }

  /**
   * One iteration creates one event in each callback group, and waits until all of them were
   * executed.
   *
   * @param num_groups number of mutually exclusive callback groups, with one waitable each
   * @param work time that every callback is busy
   * @param pause time between two iterations, that is not measured. The threads of the
   *   executor block during the pause, therefore every iteration starts with waking them up.
   */
  template<class Executor>
  void spin_under_load(
    benchmark::State & st, size_t num_groups, std::chrono::nanoseconds work,
    std::chrono::nanoseconds pause)
  {
    std::mutex mutex;
    std::condition_variable all_executed;
    size_t pending = 0;
    // The waitset based executors may execute the waitable twice for
    // one trigger, therefore only the first execution is counted.
    std::vector<bool> expected(num_groups, false);

    std::vector<rclcpp::CallbackGroup::SharedPtr> callback_groups;
    std::vector<std::shared_ptr<CallbackWaitable>> waitables;
    for (size_t i = 0; i < num_groups; i++) {
      callback_groups.push_back(
        node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive));
      waitables.push_back(std::make_shared<CallbackWaitable>());
      waitables.back()->set_execute_callback_function(
        [&mutex, &all_executed, &pending, &expected, work, i]() {
          const auto end = std::chrono::steady_clock::now() + work;
          while (std::chrono::steady_clock::now() < end) {
          }
          bool done = false;
          {
            std::lock_guard<std::mutex> lk(mutex);
            if (expected[i]) {
              expected[i] = false;
              done = --pending == 0;
            }
          }
          if (done) {
            all_executed.notify_one();
          }
        });
      node->get_node_waitables_interface()->add_waitable(
        waitables.back(), callback_groups.back());
    }

    Executor executor;
    executor.add_node(node);
    std::thread spin_thread([&executor]() {executor.spin();});
    while (!executor.is_spinning()) {
      std::this_thread::sleep_for(1ms);
    }

    reset_heap_counters();

    for (auto _ : st) {
      (void)_;
      {
        std::lock_guard<std::mutex> lk(mutex);
        pending = num_groups;
        expected.assign(num_groups, true);
      }
      for (auto & waitable : waitables) {
        waitable->trigger();
      }
      {
        std::unique_lock<std::mutex> lk(mutex);
        if (!all_executed.wait_for(lk, 500ms, [&pending]() {return pending == 0;})) {
          st.SkipWithError("The events were not executed");
          break;
        }
      }
      if (pause > 0ns) {
        st.PauseTiming();
        std::this_thread::sleep_for(pause);
        st.ResumeTiming();
      }
    }

    executor.cancel();
    spin_thread.join();
    for (size_t i = 0; i < num_groups; i++) {
      node->get_node_waitables_interface()->remove_waitable(waitables[i], callback_groups[i]);
    }
  }

  /**
   * One iteration creates callback groups with one waitable each, at a node that belongs to a
   * spinning executor. It ends, after the executor executed an event of each of them.
   */
  template<class Executor>
  void add_callback_groups_while_spinning(benchmark::State & st, size_t num_groups)
  {
    std::mutex mutex;
    std::condition_variable all_executed;
    size_t pending = 0;
    // see spin_under_load
    std::vector<bool> expected(num_groups, false);

    Executor executor;
    executor.add_node(node);
    std::thread spin_thread([&executor]() {executor.spin();});
    while (!executor.is_spinning()) {
      std::this_thread::sleep_for(1ms);
    }

    reset_heap_counters();

    for (auto _ : st) {
      (void)_;
      st.PauseTiming();
      // a fresh node, as a node never forgets its callback groups
      auto dynamic_node = std::make_shared<rclcpp::Node>("my_dynamic_node");
      executor.add_node(dynamic_node);
      std::vector<rclcpp::CallbackGroup::SharedPtr> callback_groups;
      std::vector<std::shared_ptr<CallbackWaitable>> waitables;
      callback_groups.reserve(num_groups);
      waitables.reserve(num_groups);
      {
        std::lock_guard<std::mutex> lk(mutex);
        pending = num_groups;
        expected.assign(num_groups, true);
      }
      st.ResumeTiming();

      for (size_t i = 0; i < num_groups; i++) {
        callback_groups.push_back(
          dynamic_node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive));
        waitables.push_back(std::make_shared<CallbackWaitable>());
        waitables.back()->set_execute_callback_function(
          [&mutex, &all_executed, &pending, &expected, i]() {
            bool done = false;
            {
              std::lock_guard<std::mutex> lk(mutex);
              if (expected[i]) {
                expected[i] = false;
                done = --pending == 0;
              }
            }
            if (done) {
              all_executed.notify_one();
            }
          });
        dynamic_node->get_node_waitables_interface()->add_waitable(
          waitables.back(), callback_groups.back());
        waitables.back()->trigger();
      }
      bool executed = false;
      {
        std::unique_lock<std::mutex> lk(mutex);
        executed = all_executed.wait_for(lk, 30s, [&pending]() {return pending == 0;});
      }

      st.PauseTiming();
      executor.remove_node(dynamic_node);
      for (size_t i = 0; i < num_groups; i++) {
        dynamic_node->get_node_waitables_interface()->remove_waitable(
          waitables[i], callback_groups[i]);
      }
      st.ResumeTiming();

      if (!executed) {
        st.SkipWithError("The events of the new callback groups were not executed");
        break;
      }
    }

    executor.cancel();
    spin_thread.join();
  }

  rclcpp::Node::SharedPtr node;
};

// The number of iterations is fixed for the benchmarks with a pause, and for the ones that
// add callback groups, as most of their runtime is not measured.

// a single source of events, with enough time in between for the executor to fall asleep
BENCHMARK_DEFINE_F(PerformanceTestExecutorLoad,
  single_thread_executor_one_group_sporadic)(benchmark::State & st)
{
  spin_under_load<rclcpp::executors::SingleThreadedExecutor>(st, 1, 0us, 50us);
}
BENCHMARK_REGISTER_F(PerformanceTestExecutorLoad,
  single_thread_executor_one_group_sporadic)->Iterations(10000);

BENCHMARK_DEFINE_F(PerformanceTestExecutorLoad,
  multi_thread_executor_one_group_sporadic)(benchmark::State & st)
{
  spin_under_load<rclcpp::executors::MultiThreadedExecutor>(st, 1, 0us, 50us);
}
BENCHMARK_REGISTER_F(PerformanceTestExecutorLoad,
  multi_thread_executor_one_group_sporadic)->Iterations(10000);

BENCHMARK_DEFINE_F(PerformanceTestExecutorLoad,
  cbg_executor_one_group_sporadic)(benchmark::State & st)
{
  spin_under_load<rclcpp::executors::EventsCBGExecutor>(st, 1, 0us, 50us);
}
BENCHMARK_REGISTER_F(PerformanceTestExecutorLoad,
  cbg_executor_one_group_sporadic)->Iterations(10000);

// several callback groups get work at the same time, e.g. synchronized sensors
BENCHMARK_DEFINE_F(PerformanceTestExecutorLoad,
  single_thread_executor_four_groups_sporadic)(benchmark::State & st)
{
  spin_under_load<rclcpp::executors::SingleThreadedExecutor>(st, 4, 10us, 50us);
}
BENCHMARK_REGISTER_F(PerformanceTestExecutorLoad,
  single_thread_executor_four_groups_sporadic)->Iterations(10000);

BENCHMARK_DEFINE_F(PerformanceTestExecutorLoad,
  multi_thread_executor_four_groups_sporadic)(benchmark::State & st)
{
  spin_under_load<rclcpp::executors::MultiThreadedExecutor>(st, 4, 10us, 50us);
}
BENCHMARK_REGISTER_F(PerformanceTestExecutorLoad,
  multi_thread_executor_four_groups_sporadic)->Iterations(10000);

BENCHMARK_DEFINE_F(PerformanceTestExecutorLoad,
  cbg_executor_four_groups_sporadic)(benchmark::State & st)
{
  spin_under_load<rclcpp::executors::EventsCBGExecutor>(st, 4, 10us, 50us);
}
BENCHMARK_REGISTER_F(PerformanceTestExecutorLoad,
  cbg_executor_four_groups_sporadic)->Iterations(10000);

// the same without a pause, the executor is permanently busy
BENCHMARK_F(
  PerformanceTestExecutorLoad,
  single_thread_executor_four_groups_continuous)(benchmark::State & st)
{
  spin_under_load<rclcpp::executors::SingleThreadedExecutor>(st, 4, 10us, 0us);
}

BENCHMARK_F(
  PerformanceTestExecutorLoad, multi_thread_executor_four_groups_continuous)(benchmark::State & st)
{
  spin_under_load<rclcpp::executors::MultiThreadedExecutor>(st, 4, 10us, 0us);
}

BENCHMARK_F(
  PerformanceTestExecutorLoad, cbg_executor_four_groups_continuous)(benchmark::State & st)
{
  spin_under_load<rclcpp::executors::EventsCBGExecutor>(st, 4, 10us, 0us);
}

BENCHMARK_DEFINE_F(PerformanceTestExecutorLoad,
  single_thread_executor_add_100_callback_groups)(benchmark::State & st)
{
  add_callback_groups_while_spinning<rclcpp::executors::SingleThreadedExecutor>(st, 100);
}
BENCHMARK_REGISTER_F(PerformanceTestExecutorLoad,
  single_thread_executor_add_100_callback_groups)->Iterations(50);

BENCHMARK_DEFINE_F(PerformanceTestExecutorLoad,
  multi_thread_executor_add_100_callback_groups)(benchmark::State & st)
{
  add_callback_groups_while_spinning<rclcpp::executors::MultiThreadedExecutor>(st, 100);
}
BENCHMARK_REGISTER_F(PerformanceTestExecutorLoad,
  multi_thread_executor_add_100_callback_groups)->Iterations(50);

BENCHMARK_DEFINE_F(PerformanceTestExecutorLoad,
  cbg_executor_add_100_callback_groups)(benchmark::State & st)
{
  add_callback_groups_while_spinning<rclcpp::executors::EventsCBGExecutor>(st, 100);
}
BENCHMARK_REGISTER_F(PerformanceTestExecutorLoad,
  cbg_executor_add_100_callback_groups)->Iterations(50);

BENCHMARK_DEFINE_F(PerformanceTestExecutorLoad,
  cbg_executor_add_1000_callback_groups)(benchmark::State & st)
{
  add_callback_groups_while_spinning<rclcpp::executors::EventsCBGExecutor>(st, 1000);
}
BENCHMARK_REGISTER_F(PerformanceTestExecutorLoad,
  cbg_executor_add_1000_callback_groups)->Iterations(5);
