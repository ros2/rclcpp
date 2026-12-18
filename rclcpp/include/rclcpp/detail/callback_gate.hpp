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

#ifndef RCLCPP__DETAIL__CALLBACK_GATE_HPP_
#define RCLCPP__DETAIL__CALLBACK_GATE_HPP_

#include <condition_variable>
#include <mutex>
#include <thread>
#include <vector>

#include "rclcpp/visibility_control.hpp"

namespace rclcpp
{
namespace detail
{

/// Gate that every execution of the user callbacks of an entity has to pass.
/**
 * Closing the gate guarantees that no callback is started afterwards, and waits for the
 * callbacks that are currently being executed.
 *
 * In contrast to a mutex held during the callback, the gate does not serialize the callbacks.
 * Therefore callbacks in a reentrant callback group can still be executed in parallel.
 */
class CallbackGate
{
public:
  /// RAII object representing one execution of a callback.
  /**
   * Evaluates to false if the gate was closed, in this case the callback must not be executed.
   * Must be destroyed by the thread that created it, and must not outlive the gate.
   */
  class [[nodiscard]] Execution
  {
public:
    RCLCPP_PUBLIC
    ~Execution();

    Execution(const Execution &) = delete;
    Execution & operator=(const Execution &) = delete;

    explicit operator bool() const noexcept
    {
      return gate_ != nullptr;
    }

private:
    friend class CallbackGate;

    explicit Execution(CallbackGate * gate) noexcept
    : gate_(gate) {}

    CallbackGate * gate_;
  };

  CallbackGate() = default;
  CallbackGate(const CallbackGate &) = delete;
  CallbackGate & operator=(const CallbackGate &) = delete;

  /// Try to start the execution of a callback.
  RCLCPP_PUBLIC
  Execution
  try_enter();

  /// Prevent new executions, and wait until the running ones are finished.
  /**
   * If called from within an execution of this gate, the call does not wait at all. It could
   * never wait for its own execution, and waiting for the others would deadlock as soon as
   * two of them close the gate at the same time.
   *
   * \return true if no execution is running anymore, false if called from within an execution.
   */
  RCLCPP_PUBLIC
  bool
  close();

  /// Same as close(), but the gate can not be opened again.
  RCLCPP_PUBLIC
  bool
  shutdown();

  /// Permit executions again, has no effect after shutdown().
  RCLCPP_PUBLIC
  void
  open();

  /// Return true if executions are currently permitted.
  RCLCPP_PUBLIC
  bool
  is_open() const;

private:
  bool
  close_impl(bool permanent);

  void
  leave() noexcept;

  mutable std::mutex mutex_;
  std::condition_variable all_finished_;
  // One entry per running execution, nested executions of a thread are listed multiple times
  std::vector<std::thread::id> running_;
  bool closed_{false};
  bool shutdown_{false};
};

}  // namespace detail
}  // namespace rclcpp

#endif  // RCLCPP__DETAIL__CALLBACK_GATE_HPP_
