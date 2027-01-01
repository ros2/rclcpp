// Copyright 2023 iRobot Corporation.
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

#include "rclcpp/experimental/timers_manager.hpp"

#include <inttypes.h>

#include <algorithm>
#include <ctime>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <utility>
#include <vector>

#include "rclcpp/utilities.hpp"
#include "rcpputils/scope_exit.hpp"

using rclcpp::experimental::TimersManager;

TimersManager::TimersManager(
  std::shared_ptr<rclcpp::Context> context,
  std::function<void(const rclcpp::TimerBase *, const std::shared_ptr<void> &)> on_ready_callback)
: on_ready_callback_(on_ready_callback),
  context_(std::move(context))
{
}

TimersManager::~TimersManager()
{
  // Remove all timers
  this->clear();

  // Make sure timers thread is stopped before destroying this object
  this->stop();
}

TimersManager::WeakTimersHeap *
TimersManager::find_heap_for_timer_unsafe(const TimerPtr & timer)
{
  const auto & clock = timer->get_clock();
  if (!clock) {
    return &steady_timers_heap_;
  }
  switch (clock->get_clock_type()) {
    case RCL_SYSTEM_TIME:
      return &system_timers_heap_;
    case RCL_ROS_TIME:
      {
        auto it = ros_timers_heaps_.find(clock.get());
        if (it != ros_timers_heaps_.end() && it->second.clock.lock() == clock) {
          return &it->second.heap;
        }
        return nullptr;
      }
    case RCL_STEADY_TIME:
    default:
      return &steady_timers_heap_;
  }
}

void TimersManager::prune_empty_ros_heaps_unsafe(
  std::vector<rclcpp::JumpHandler::SharedPtr> & removed_jump_handlers)
{
  for (auto it = ros_timers_heaps_.begin(); it != ros_timers_heaps_.end(); ) {
    it->second.heap.validate_and_lock();
    if (it->second.heap.empty() || it->second.clock.expired()) {
      if (it->second.jump_handler) {
        removed_jump_handlers.push_back(std::move(it->second.jump_handler));
      }
      it = ros_timers_heaps_.erase(it);
    } else {
      ++it;
    }
  }
}

void TimersManager::add_timer(const rclcpp::TimerBase::SharedPtr & timer)
{
  if (!timer) {
    throw std::invalid_argument("TimersManager::add_timer() trying to add nullptr timer");
  }

  const auto & clock = timer->get_clock();
  rclcpp::JumpHandler::SharedPtr new_jump_handler;
  rclcpp::JumpHandler::SharedPtr unused_jump_handler;

  if (clock && clock->get_clock_type() == RCL_ROS_TIME) {
    bool needs_jump_handler = false;
    {
      std::unique_lock<std::mutex> lock(timers_mutex_);
      auto it = ros_timers_heaps_.find(clock.get());
      needs_jump_handler =
        (it == ros_timers_heaps_.end()) ||
        (it->second.clock.lock() != clock) ||
        !it->second.jump_handler;
    }

    // Create jump handler outside timers_mutex_ to preserve lock ordering (clock_mutex_ ->
    // timers_mutex_).
    if (needs_jump_handler) {
      rcl_jump_threshold_t threshold;
      threshold.on_clock_change = true;
      threshold.min_forward.nanoseconds = 1;
      threshold.min_backward.nanoseconds = -1;
      new_jump_handler = clock->create_jump_callback(
        nullptr,
        [this](const rcl_time_jump_t &) {
          timers_updated_.store(true);
          // Use try_to_lock to avoid self-deadlock if a timer callback updates ROS time while
          // timers_mutex_ is held; timers_updated_ is already true so run_timers() won't sleep.
          std::unique_lock<std::mutex> lock(timers_mutex_, std::try_to_lock);
          timers_cv_.notify_one();
        },
        threshold);
    }
  }

  bool added = false;
  {
    std::unique_lock<std::mutex> lock(timers_mutex_);
    WeakTimersHeap * target_heap = find_heap_for_timer_unsafe(timer);
    if (!target_heap && clock && clock->get_clock_type() == RCL_ROS_TIME) {
      auto it = ros_timers_heaps_.find(clock.get());
      if (it != ros_timers_heaps_.end() && it->second.clock.lock() != clock) {
        if (it->second.jump_handler) {
          unused_jump_handler = std::move(it->second.jump_handler);
        }
        ros_timers_heaps_.erase(it);
      }
      auto & entry = ros_timers_heaps_[clock.get()];
      entry.clock = clock;
      if (!entry.jump_handler && new_jump_handler) {
        entry.jump_handler = std::move(new_jump_handler);
      } else {
        unused_jump_handler = std::move(new_jump_handler);
      }
      target_heap = &entry.heap;
    } else {
      unused_jump_handler = std::move(new_jump_handler);
    }

    added = target_heap->add_timer(timer);
    timers_updated_ = timers_updated_.load() || added;
  }

  timer->set_on_reset_callback(
    [this](size_t arg) {
      {
        (void)arg;
        std::unique_lock<std::mutex> lock(timers_mutex_);
        timers_updated_ = true;
      }
      timers_cv_.notify_one();
    });

  if (added) {
    // Notify that a timer has been added
    timers_cv_.notify_one();
  }
}

void TimersManager::start()
{
  // Make sure that the thread is not already running
  if (running_.exchange(true)) {
    throw std::runtime_error("TimersManager::start() can't start timers thread as already running");
  }

  timers_thread_ = std::thread(&TimersManager::run_timers, this);
}

void TimersManager::stop()
{
  // Lock stop() function to prevent race condition in destructor
  std::unique_lock<std::mutex> lock(stop_mutex_);
  running_ = false;

  // Notify the timers manager thread to wake up
  {
    std::unique_lock<std::mutex> lock(timers_mutex_);
    timers_updated_ = true;
  }
  timers_cv_.notify_one();

  // Join timers thread if it's running
  if (timers_thread_.joinable()) {
    timers_thread_.join();
  }
}

std::optional<std::chrono::nanoseconds> TimersManager::get_head_timeout()
{
  // Do not allow to interfere with the thread running
  if (running_) {
    throw std::runtime_error(
            "get_head_timeout() can't be used while timers thread is running");
  }

  std::unique_lock<std::mutex> lock(timers_mutex_);
  return this->get_head_timeout_unsafe();
}

size_t TimersManager::get_number_ready_timers()
{
  // Do not allow to interfere with the thread running
  if (running_) {
    throw std::runtime_error(
            "get_number_ready_timers() can't be used while timers thread is running");
  }

  std::unique_lock<std::mutex> lock(timers_mutex_);
  size_t ready_timers = 0;
  ready_timers += steady_timers_heap_.validate_and_lock().get_number_ready_timers();
  ready_timers += system_timers_heap_.validate_and_lock().get_number_ready_timers();
  for (auto & [clock_ptr, ros_timers] : ros_timers_heaps_) {
    (void)clock_ptr;
    ready_timers += ros_timers.heap.validate_and_lock().get_number_ready_timers();
  }
  return ready_timers;
}

bool TimersManager::execute_heap_head_timer_unsafe(WeakTimersHeap & weak_heap)
{
  TimersHeap timers_heap = weak_heap.validate_and_lock();

  // Nothing to do if we don't have any timer
  if (timers_heap.empty()) {
    return false;
  }

  TimerPtr head_timer = timers_heap.front();
  bool timer_ready = head_timer->is_ready();
  if (!timer_ready && timers_heap.get_number_ready_timers() > 0) {
    // Re-heapify in case a ROS time jump or cancellation left a ready timer below the head.
    timers_heap.heapify();
    weak_heap.store(timers_heap);
    head_timer = timers_heap.front();
    timer_ready = head_timer->is_ready();
  }

  if (timer_ready) {
    // NOTE: here we always execute the timer, regardless of whether the
    // on_ready_callback is set or not.
    auto data = head_timer->call();
    if (!data) {
      // someone canceled the timer between is_ready and call
      return false;
    }
    head_timer->execute_callback(data);
    timers_heap.heapify_root();
    weak_heap.store(timers_heap);
  }

  return timer_ready;
}

bool TimersManager::execute_head_timer()
{
  // Do not allow to interfere with the thread running
  if (running_) {
    throw std::runtime_error(
            "execute_head_timer() can't be used while timers thread is running");
  }

  std::unique_lock<std::mutex> lock(timers_mutex_);
  if (execute_heap_head_timer_unsafe(steady_timers_heap_)) {
    return true;
  }
  if (execute_heap_head_timer_unsafe(system_timers_heap_)) {
    return true;
  }
  for (auto & [clock_ptr, ros_timers] : ros_timers_heaps_) {
    (void)clock_ptr;
    if (execute_heap_head_timer_unsafe(ros_timers.heap)) {
      return true;
    }
  }
  return false;
}

void TimersManager::execute_ready_timer(
  const rclcpp::TimerBase * timer_id,
  const std::shared_ptr<void> & data)
{
  TimerPtr ready_timer;
  {
    std::unique_lock<std::mutex> lock(timers_mutex_);
    ready_timer = steady_timers_heap_.get_timer(timer_id);
    if (!ready_timer) {
      ready_timer = system_timers_heap_.get_timer(timer_id);
    }
    if (!ready_timer) {
      for (auto & [clock_ptr, ros_timers] : ros_timers_heaps_) {
        (void)clock_ptr;
        ready_timer = ros_timers.heap.get_timer(timer_id);
        if (ready_timer) {
          break;
        }
      }
    }
  }
  if (ready_timer) {
    ready_timer->execute_callback(data);
  }
}

std::optional<std::chrono::nanoseconds> TimersManager::get_heap_head_timeout_unsafe(
  WeakTimersHeap & weak_heap)
{
  // If we don't have any weak pointer, then we just return maximum timeout
  if (weak_heap.empty()) {
    return std::chrono::nanoseconds::max();
  }
  // Weak heap is not empty, so try to lock the first element.
  // If it is still a valid pointer, it is guaranteed to be the correct head
  TimerPtr head_timer = weak_heap.front().lock();

  if (!head_timer) {
    // The first element has expired, we can't make other assumptions on the heap
    // and we need to entirely validate it.
    TimersHeap locked_heap = weak_heap.validate_and_lock();
    // NOTE: the following operations will not modify any element in the heap, so we
    // don't have to call `weak_heap.store(locked_heap)` at the end.

    if (locked_heap.empty()) {
      return std::chrono::nanoseconds::max();
    }
    head_timer = locked_heap.front();
  }
  if (head_timer->is_canceled()) {
    // Re-heap to (possibly) move cancelled timer from head of heap. If
    // entire heap is cancelled, this will still result in a nullopt.
    TimersHeap locked_heap = weak_heap.validate_and_lock();
    locked_heap.heapify();
    weak_heap.store(locked_heap);
    if (locked_heap.empty()) {
      return std::chrono::nanoseconds::max();
    }
    head_timer = locked_heap.front();
    if (head_timer->is_canceled()) {
      return std::nullopt;
    }
  }
  return head_timer->time_until_trigger();
}

std::optional<std::chrono::nanoseconds> TimersManager::get_head_timeout_unsafe(
  bool include_active_ros_time)
{
  bool has_timers = false;
  bool has_non_cancelled = false;
  std::chrono::nanoseconds min_timeout = std::chrono::nanoseconds::max();

  auto consider_timeout = [&](
    std::optional<std::chrono::nanoseconds> timeout,
    bool active_ros_time)
    {
      if (!timeout.has_value()) {
        has_timers = true;
        return;
      }
      if (timeout.value() == std::chrono::nanoseconds::max()) {
        return;
      }
      has_timers = true;
      if (active_ros_time && !include_active_ros_time) {
        if (timeout.value() <= std::chrono::nanoseconds::zero()) {
          has_non_cancelled = true;
          min_timeout = std::chrono::nanoseconds::zero();
        }
        return;
      }
      has_non_cancelled = true;
      min_timeout = std::min(min_timeout, timeout.value());
    };

  consider_timeout(get_heap_head_timeout_unsafe(steady_timers_heap_), false);
  consider_timeout(get_heap_head_timeout_unsafe(system_timers_heap_), false);
  for (auto & [clock_ptr, ros_timers] : ros_timers_heaps_) {
    (void)clock_ptr;
    auto clock = ros_timers.clock.lock();
    const bool active_ros_time = clock && clock->ros_time_is_active();
    consider_timeout(get_heap_head_timeout_unsafe(ros_timers.heap), active_ros_time);
  }

  if (!has_timers) {
    return std::chrono::nanoseconds::max();
  }
  if (!has_non_cancelled) {
    return std::nullopt;
  }
  return min_timeout;
}

void TimersManager::execute_heap_ready_timers_unsafe(WeakTimersHeap & weak_heap, bool reheapify)
{
  // We start by locking the timers
  TimersHeap locked_heap = weak_heap.validate_and_lock();

  // Nothing to do if we don't have any timer
  if (locked_heap.empty()) {
    return;
  }

  if (reheapify) {
    locked_heap.heapify();
  }

  // Keep executing timers until they are ready and they were already ready when we started.
  // The two checks prevent this function from blocking indefinitely if the
  // time required for executing the timers is longer than their period.

  TimerPtr head_timer = locked_heap.front();
  const size_t number_ready_timers = locked_heap.get_number_ready_timers();
  size_t executed_timers = 0;
  while (executed_timers < number_ready_timers && head_timer->is_ready()) {
    auto data = head_timer->call();
    if (data) {
      if (on_ready_callback_) {
        on_ready_callback_(head_timer.get(), data);
      } else {
        head_timer->execute_callback(data);
      }
    } else {
      // someone canceled the timer between is_ready and call
      // we don't do anything, as the timer is now 'processed'
    }

    executed_timers++;
    // Executing a timer will result in updating its time_until_trigger, so re-heapify
    locked_heap.heapify_root();
    // Get new head timer
    head_timer = locked_heap.front();
  }

  // After having performed work on the locked heap we reflect the changes to weak one.
  // Timers will be already sorted the next time we need them if none went out of scope.
  weak_heap.store(locked_heap);
}

void TimersManager::execute_ready_timers_unsafe(bool reheapify)
{
  execute_heap_ready_timers_unsafe(steady_timers_heap_, reheapify);
  execute_heap_ready_timers_unsafe(system_timers_heap_, reheapify);
  for (auto & [clock_ptr, ros_timers] : ros_timers_heaps_) {
    (void)clock_ptr;
    execute_heap_ready_timers_unsafe(ros_timers.heap, reheapify);
  }
}

void TimersManager::run_timers()
{
  // Make sure the running flag is set to false when we exit from this function
  // to allow restarting the timers thread.
  RCPPUTILS_SCOPE_EXIT(this->running_.store(false); );

  while (rclcpp::ok(context_) && running_) {
    std::vector<rclcpp::JumpHandler::SharedPtr> removed_jump_handlers;
    {
      // Lock mutex
      std::unique_lock<std::mutex> lock(timers_mutex_);
      prune_empty_ros_heaps_unsafe(removed_jump_handlers);

      std::optional<std::chrono::nanoseconds> time_to_sleep =
        get_head_timeout_unsafe(/*include_active_ros_time=*/false);

      // If no timers, all timers cancelled, or only waiting on active ROS time, wait for an update.
      if (
        !time_to_sleep.has_value() ||
        (time_to_sleep.value() == std::chrono::nanoseconds::max()))
      {
        // Wait until notification that timers have been updated
        timers_cv_.wait(lock, [this]() {return timers_updated_.load();});
      } else if (time_to_sleep.value() > std::chrono::nanoseconds::zero()) {
        // If time_to_sleep is <= 0, we immediately execute. Otherwise, wait
        // until timeout or notification that timers have been updated.
        timers_cv_.wait_for(
          lock, time_to_sleep.value(), [this]() {return timers_updated_.load();});
      }

      // Reset timers updated flag
      const bool reheapify = timers_updated_.exchange(false);

      // Execute timers
      this->execute_ready_timers_unsafe(reheapify);
    }
  }
}

void TimersManager::clear()
{
  std::vector<rclcpp::JumpHandler::SharedPtr> removed_jump_handlers;
  {
    // Lock mutex and then clear all data structures
    std::unique_lock<std::mutex> lock(timers_mutex_);

    steady_timers_heap_.validate_and_lock().clear_timers_on_reset_callbacks();
    steady_timers_heap_.clear();

    system_timers_heap_.validate_and_lock().clear_timers_on_reset_callbacks();
    system_timers_heap_.clear();

    for (auto & [clock_ptr, ros_timers] : ros_timers_heaps_) {
      (void)clock_ptr;
      ros_timers.heap.validate_and_lock().clear_timers_on_reset_callbacks();
      ros_timers.heap.clear();
      if (ros_timers.jump_handler) {
        removed_jump_handlers.push_back(std::move(ros_timers.jump_handler));
      }
    }
    ros_timers_heaps_.clear();

    timers_updated_ = true;
  }

  // Notify timers thread such that it can re-compute its timeout
  timers_cv_.notify_one();
}

void TimersManager::remove_timer(const TimerPtr & timer)
{
  if (!timer) {
    return;
  }

  bool removed = false;
  rclcpp::JumpHandler::SharedPtr removed_jump_handler;
  {
    std::unique_lock<std::mutex> lock(timers_mutex_);
    WeakTimersHeap * target_heap = find_heap_for_timer_unsafe(timer);
    if (target_heap) {
      removed = target_heap->remove_timer(timer);
    }

    const auto & clock = timer->get_clock();
    if (removed && clock && clock->get_clock_type() == RCL_ROS_TIME) {
      auto it = ros_timers_heaps_.find(clock.get());
      if (it != ros_timers_heaps_.end() && it->second.heap.empty()) {
        removed_jump_handler = std::move(it->second.jump_handler);
        ros_timers_heaps_.erase(it);
      }
    }

    timers_updated_ = timers_updated_.load() || removed;
  }

  if (removed) {
    // Notify timers thread such that it can re-compute its timeout
    timers_cv_.notify_one();
    timer->clear_on_reset_callback();
  }
}
