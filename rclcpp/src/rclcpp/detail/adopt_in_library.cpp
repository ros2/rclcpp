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

#include "rclcpp/detail/adopt_in_library.hpp"

#include <memory>
#include <utility>

#include "rclcpp/callback_group.hpp"
#include "rclcpp/client.hpp"
#include "rclcpp/node_interfaces/node_waitables_interface.hpp"
#include "rclcpp/service.hpp"
#include "rclcpp/subscription_base.hpp"
#include "rclcpp/timer.hpp"
#include "rclcpp/waitable.hpp"

namespace
{

// The deleters are local to this file.
// The control blocks using them are therefore always the ones compiled into rclcpp, the dynamic
// linker can't replace them with the ones of another library.
struct LibraryDeleter
{
  template<typename EntityT>
  void operator()(EntityT * entity) const
  {
    delete entity;
  }
};

struct NodeWaitableDeleter
{
  std::weak_ptr<rclcpp::node_interfaces::NodeWaitablesInterface> weak_node;
  std::weak_ptr<rclcpp::CallbackGroup> weak_group;
  bool group_is_null;

  void operator()(rclcpp::Waitable * waitable) const
  {
    if (nullptr == waitable) {
      return;
    }
    auto shared_node = weak_node.lock();
    if (shared_node) {
      // API expects a shared pointer, give it one with a deleter that does nothing.
      std::shared_ptr<rclcpp::Waitable> fake_shared_ptr(waitable, [](rclcpp::Waitable *) {});

      if (group_is_null) {
        // Was added to default group
        shared_node->remove_waitable(fake_shared_ptr, nullptr);
      } else {
        // Was added to a specific group
        auto shared_group = weak_group.lock();
        if (shared_group) {
          shared_node->remove_waitable(fake_shared_ptr, shared_group);
        }
      }
    }
    delete waitable;
  }
};

// The pointer must have the type of the base class, otherwise the control block type would depend
// on the derived class. enable_shared_from_this of the base class is set up by the constructor.
template<typename EntityT>
std::shared_ptr<EntityT>
adopt(std::unique_ptr<EntityT> entity)
{
  return std::shared_ptr<EntityT>(entity.release(), LibraryDeleter{});
}

}  // namespace

namespace rclcpp
{
namespace detail
{

std::shared_ptr<rclcpp::ClientBase>
adopt_in_library(std::unique_ptr<rclcpp::ClientBase> client)
{
  return adopt(std::move(client));
}

std::shared_ptr<rclcpp::ServiceBase>
adopt_in_library(std::unique_ptr<rclcpp::ServiceBase> service)
{
  return adopt(std::move(service));
}

std::shared_ptr<rclcpp::SubscriptionBase>
adopt_in_library(std::unique_ptr<rclcpp::SubscriptionBase> subscription)
{
  return adopt(std::move(subscription));
}

std::shared_ptr<rclcpp::TimerBase>
adopt_in_library(std::unique_ptr<rclcpp::TimerBase> timer)
{
  return adopt(std::move(timer));
}

std::shared_ptr<rcl_timer_call_info_t>
adopt_in_library(std::unique_ptr<rcl_timer_call_info_t> call_info)
{
  return adopt(std::move(call_info));
}

std::shared_ptr<rclcpp::Waitable>
adopt_in_library(std::unique_ptr<rclcpp::Waitable> waitable)
{
  return adopt(std::move(waitable));
}

std::shared_ptr<rclcpp::Waitable>
adopt_node_waitable_in_library(
  std::unique_ptr<rclcpp::Waitable> waitable,
  const std::shared_ptr<rclcpp::node_interfaces::NodeWaitablesInterface> & node_waitables,
  const std::shared_ptr<rclcpp::CallbackGroup> & group)
{
  return std::shared_ptr<rclcpp::Waitable>(
    waitable.release(), NodeWaitableDeleter{node_waitables, group, nullptr == group});
}

}  // namespace detail
}  // namespace rclcpp
