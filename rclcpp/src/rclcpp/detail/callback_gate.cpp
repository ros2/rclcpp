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

#include "rclcpp/detail/callback_gate.hpp"

#include <algorithm>
#include <mutex>
#include <thread>

namespace rclcpp
{
namespace detail
{

CallbackGate::Execution::~Execution()
{
  if (gate_) {
    gate_->leave();
  }
}

CallbackGate::Execution
CallbackGate::try_enter()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (closed_) {
    return Execution(nullptr);
  }
  running_.push_back(std::this_thread::get_id());
  return Execution(this);
}

void
CallbackGate::leave() noexcept
{
  std::lock_guard<std::mutex> lock(mutex_);
  auto it = std::find(running_.begin(), running_.end(), std::this_thread::get_id());
  if (it != running_.end()) {
    *it = running_.back();
    running_.pop_back();
  }
  if (running_.empty()) {
    // Notify while holding the mutex, the gate may be destroyed as soon as close() returned
    all_finished_.notify_all();
  }
}

bool
CallbackGate::close()
{
  return close_impl(false);
}

bool
CallbackGate::shutdown()
{
  return close_impl(true);
}

bool
CallbackGate::close_impl(bool permanent)
{
  std::unique_lock<std::mutex> lock(mutex_);
  closed_ = true;
  shutdown_ = shutdown_ || permanent;
  if (std::find(running_.begin(), running_.end(), std::this_thread::get_id()) != running_.end()) {
    return false;
  }
  all_finished_.wait(lock, [this]() {return running_.empty();});
  return true;
}

void
CallbackGate::open()
{
  std::lock_guard<std::mutex> lock(mutex_);
  closed_ = shutdown_;
}

bool
CallbackGate::is_open() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return !closed_;
}

}  // namespace detail
}  // namespace rclcpp
