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

// Use the generic client: the action type is given as a string at run time.

#include <chrono>
#include <memory>

#include "example_interfaces/action/fibonacci.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/create_generic_client.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

using namespace std::chrono_literals;
using Fibonacci = example_interfaces::action::Fibonacci;

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("generic_fibonacci_client");
  auto client = rclcpp_action::create_generic_client(
    node, "fibonacci", "example_interfaces/action/Fibonacci");
  if (!client->wait_for_action_server(5s)) {
    RCLCPP_ERROR(node->get_logger(), "The action server is not available");
    return 1;
  }

  // The goal is passed as a pointer to a message of the right type and its size.
  Fibonacci::Goal goal;
  goal.order = 5;

  rclcpp_action::GenericClient::SendGoalOptions options;
  options.feedback_callback = [&node](
    rclcpp_action::GenericClientGoalHandle::SharedPtr, const void * feedback) {
      const auto * msg = static_cast<const Fibonacci::Feedback *>(feedback);
      RCLCPP_INFO(node->get_logger(), "Feedback: %zu numbers", msg->sequence.size());
    };
  auto goal_future = client->async_send_goal(&goal, sizeof(goal), options);
  rclcpp::spin_until_future_complete(node, goal_future);
  auto goal_handle = goal_future.get();
  if (!goal_handle) {
    RCLCPP_ERROR(node->get_logger(), "Goal was rejected by the server");
    return 1;
  }

  auto result_future = client->async_get_result(goal_handle);
  rclcpp::spin_until_future_complete(node, result_future);
  const auto wrapped = result_future.get();
  const auto * result = static_cast<const Fibonacci::Result *>(wrapped.result);
  RCLCPP_INFO(
    node->get_logger(), "Result code %d, last number %d",
    static_cast<int>(wrapped.code), result->sequence.back());

  rclcpp::shutdown();
  return 0;
}
