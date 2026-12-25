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

// Library which is unloaded by test_plugin_unload.cpp. It is the only place where the templates
// of these action clients are instantiated, so that their code is gone once it has been unloaded.

#include <memory>
#include <stdexcept>
#include <string>

#include "rclcpp/node.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

#include "test_msgs/action/fibonacci.hpp"

extern "C"
{
/// Create an action client of the given kind, and add it to the callback group.
void test_plugin_create(
  const std::string & kind,
  const rclcpp::Node::SharedPtr & node,
  const rclcpp::CallbackGroup::SharedPtr & group,
  std::shared_ptr<void> & entity)
{
  if (kind == "client") {
    entity = rclcpp_action::create_client<test_msgs::action::Fibonacci>(node, "action", group);
  } else if (kind == "generic_client") {
    entity = rclcpp_action::create_generic_client(
      node, "action", "test_msgs/action/Fibonacci", group);
  } else {
    throw std::invalid_argument("unknown kind " + kind);
  }
}
}  // extern "C"
