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

#ifndef RCLCPP__DETAIL__ADOPT_IN_LIBRARY_HPP_
#define RCLCPP__DETAIL__ADOPT_IN_LIBRARY_HPP_

#include <memory>

#include "rcl/timer.h"

#include "rclcpp/visibility_control.hpp"

namespace rclcpp
{

class CallbackGroup;
class ClientBase;
class ServiceBase;
class SubscriptionBase;
class TimerBase;
class Waitable;

namespace node_interfaces
{
class NodeWaitablesInterface;
}  // namespace node_interfaces

namespace detail
{

// Callback groups and executors keep weak_ptrs to entities, which keep the control block of the
// shared_ptr alive after the entity has been destroyed.
// Releasing the last weak_ptr runs code of the control block, so that code must not be part of a
// library which may be unloaded by then, e.g. a plugin which created the entity.
// These functions take ownership of an entity and create its control block in rclcpp.
//
// The destructor of the entity still runs code of the library which created it, therefore that
// library must not be unloaded while the entity is alive, e.g. because an executor is using it.

/// Take ownership of a client, creating the control block in rclcpp.
RCLCPP_PUBLIC
std::shared_ptr<rclcpp::ClientBase>
adopt_in_library(std::unique_ptr<rclcpp::ClientBase> client);

/// Take ownership of a service, creating the control block in rclcpp.
RCLCPP_PUBLIC
std::shared_ptr<rclcpp::ServiceBase>
adopt_in_library(std::unique_ptr<rclcpp::ServiceBase> service);

/// Take ownership of a subscription, creating the control block in rclcpp.
RCLCPP_PUBLIC
std::shared_ptr<rclcpp::SubscriptionBase>
adopt_in_library(std::unique_ptr<rclcpp::SubscriptionBase> subscription);

/// Take ownership of a timer, creating the control block in rclcpp.
RCLCPP_PUBLIC
std::shared_ptr<rclcpp::TimerBase>
adopt_in_library(std::unique_ptr<rclcpp::TimerBase> timer);

/// Take ownership of the data of a timer call, creating the control block in rclcpp.
/**
 * Executors keep this data in queued events, which can be released after the library which
 * created the timer has been unloaded.
 */
RCLCPP_PUBLIC
std::shared_ptr<rcl_timer_call_info_t>
adopt_in_library(std::unique_ptr<rcl_timer_call_info_t> call_info);

/// Take ownership of a waitable, creating the control block in rclcpp.
RCLCPP_PUBLIC
std::shared_ptr<rclcpp::Waitable>
adopt_in_library(std::unique_ptr<rclcpp::Waitable> waitable);

/// Like adopt_in_library(), for a waitable which is removed from its node before it is destroyed.
/**
 * \param[in] waitable waitable to take ownership of.
 * \param[in] node_waitables node interface the waitable is going to be added to.
 * \param[in] group callback group the waitable is going to be added to, or nullptr for the
 *   default callback group.
 */
RCLCPP_PUBLIC
std::shared_ptr<rclcpp::Waitable>
adopt_node_waitable_in_library(
  std::unique_ptr<rclcpp::Waitable> waitable,
  const std::shared_ptr<rclcpp::node_interfaces::NodeWaitablesInterface> & node_waitables,
  const std::shared_ptr<rclcpp::CallbackGroup> & group);

}  // namespace detail
}  // namespace rclcpp

#endif  // RCLCPP__DETAIL__ADOPT_IN_LIBRARY_HPP_
