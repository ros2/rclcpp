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

#ifndef UTILS__ADDRESS_REUSE_HPP_
#define UTILS__ADDRESS_REUSE_HPP_

#include <atomic>
#include <cstddef>
#include <functional>
#include <memory>
#include <mutex>
#include <new>
#include <stdexcept>
#include <utility>
#include <vector>

#include "rclcpp/timer.hpp"
#include "rclcpp/waitable.hpp"

namespace address_reuse
{

/// Storage for one object, to create an object at the address of a destroyed one.
/**
 * It must outlive the shared_ptrs and weak_ptrs of the objects created in it.
 */
template<typename T>
class ObjectSlot
{
public:
  template<typename ... Args>
  std::shared_ptr<T>
  emplace(Args && ... args)
  {
    if (occupied_) {
      throw std::runtime_error("the previous object has not been destroyed");
    }
    T * object = new (storage_) T(std::forward<Args>(args)...);
    occupied_ = true;
    return std::shared_ptr<T>(
      object, [this](T * ptr) {
        ptr->~T();
        occupied_ = false;
      });
  }

  /// True if there is no object, its destructor included.
  bool empty() const {return !occupied_;}

private:
  alignas(T) unsigned char storage_[sizeof(T)];
  std::atomic_bool occupied_{false};
};

/// Waitable which becomes ready when trigger() is called.
class CountingWaitable : public rclcpp::Waitable
{
public:
  void add_to_wait_set(rcl_wait_set_t &) override {}

  bool is_ready(const rcl_wait_set_t &) override {return false;}

  std::shared_ptr<void> take_data() override {return take_data_by_entity_id(0);}

  std::shared_ptr<void> take_data_by_entity_id(size_t) override
  {
    ++take_count;
    return nullptr;
  }

  void execute(const std::shared_ptr<void> &) override {++execute_count;}

  void set_on_ready_callback(std::function<void(size_t, int)> callback) override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    callback_ = std::move(callback);
  }

  void clear_on_ready_callback() override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    callback_ = nullptr;
  }

  std::vector<std::shared_ptr<rclcpp::TimerBase>> get_timers() const override {return {};}

  size_t get_number_of_ready_guard_conditions() override {return 0;}

  /// True if an executor has registered itself.
  bool has_callback() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return static_cast<bool>(callback_);
  }

  void trigger()
  {
    std::function<void(size_t, int)> callback;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      callback = callback_;
    }
    if (!callback) {
      throw std::runtime_error("no executor has registered itself");
    }
    callback(1, 0);
  }

  std::atomic_size_t take_count{0};
  std::atomic_size_t execute_count{0};

private:
  mutable std::mutex mutex_;
  std::function<void(size_t, int)> callback_;
};

}  // namespace address_reuse

#endif  // UTILS__ADDRESS_REUSE_HPP_
