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
// of these entities are instantiated, so that their code is gone once it has been unloaded.

#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>

#include "rclcpp/rclcpp.hpp"

#include "test_msgs/msg/empty.hpp"
#include "test_msgs/srv/empty.hpp"

using namespace std::chrono_literals;

extern "C"
{
/// Create an entity of the given kind, and add it to the callback group.
void test_plugin_create(
  const std::string & kind,
  const rclcpp::Node::SharedPtr & node,
  const rclcpp::CallbackGroup::SharedPtr & group,
  std::shared_ptr<void> & entity)
{
  auto service_callback = [](
    const test_msgs::srv::Empty::Request::SharedPtr,
    test_msgs::srv::Empty::Response::SharedPtr) {};
  auto message_callback = [](test_msgs::msg::Empty::ConstSharedPtr) {};
  rclcpp::SubscriptionOptions subscription_options;
  subscription_options.callback_group = group;

  if (kind == "service") {
    entity = node->create_service<test_msgs::srv::Empty>(
      "service", service_callback, rclcpp::ServicesQoS(), group);
  } else if (kind == "generic_service") {
    entity = node->create_generic_service(
      "generic_service", "test_msgs/srv/Empty",
      [](rclcpp::GenericService::SharedRequest, rclcpp::GenericService::SharedResponse) {},
      rclcpp::ServicesQoS(), group);
  } else if (kind == "client") {
    entity = node->create_client<test_msgs::srv::Empty>("client", rclcpp::ServicesQoS(), group);
  } else if (kind == "timer") {
    entity = rclcpp::create_timer(
      node, node->get_clock(), rclcpp::Duration(1h), []() {}, group);
  } else if (kind == "wall_timer") {
    entity = node->create_wall_timer(1h, []() {}, group);
  } else if (kind == "fast_wall_timer") {
    entity = node->create_wall_timer(1ms, []() {}, group);
  } else if (kind == "subscription") {
    entity = node->create_subscription<test_msgs::msg::Empty>(
      "topic", 10, message_callback, subscription_options);
  } else if (kind == "intra_process_subscription") {
    subscription_options.use_intra_process_comm = rclcpp::IntraProcessSetting::Enable;
    entity = node->create_subscription<test_msgs::msg::Empty>(
      "topic", 10, message_callback, subscription_options);
  } else if (kind == "generic_subscription") {
    entity = node->create_generic_subscription(
      "topic", "test_msgs/msg/Empty", rclcpp::QoS(10),
      [](std::shared_ptr<const rclcpp::SerializedMessage>) {}, subscription_options);
  } else {
    throw std::invalid_argument("unknown kind " + kind);
  }
}

/// Publish an intra-process message, so that an executor gets an event.
void test_plugin_publish(const rclcpp::Node::SharedPtr & node)
{
  rclcpp::PublisherOptions options;
  options.use_intra_process_comm = rclcpp::IntraProcessSetting::Enable;
  auto publisher = node->create_publisher<test_msgs::msg::Empty>("topic", 10, options);
  publisher->publish(std::make_unique<test_msgs::msg::Empty>());
}
}  // extern "C"
