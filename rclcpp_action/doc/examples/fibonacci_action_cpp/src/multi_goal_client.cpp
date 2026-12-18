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

// Send three goals without callbacks, wait with futures, then cancel all of them.

#include <chrono>
#include <memory>
#include <vector>

#include "example_interfaces/action/fibonacci.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

using namespace std::chrono_literals;
using Fibonacci = example_interfaces::action::Fibonacci;
using GoalHandle = rclcpp_action::ClientGoalHandle<Fibonacci>;

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("multi_goal_client");
  auto client = rclcpp_action::create_client<Fibonacci>(node, "fibonacci");
  if (!client->wait_for_action_server(5s)) {
    RCLCPP_ERROR(node->get_logger(), "The action server is not available");
    return 1;
  }

  // Send the goals. Each future is set when the server accepts or rejects the goal.
  std::vector<GoalHandle::SharedPtr> goal_handles;
  for (const int order : {3, 20, 30}) {
    Fibonacci::Goal goal;
    goal.order = order;
    auto goal_future = client->async_send_goal(goal);
    if (rclcpp::spin_until_future_complete(node, goal_future, 2s) !=
      rclcpp::FutureReturnCode::SUCCESS)
    {
      RCLCPP_ERROR(node->get_logger(), "No answer for the goal with order %d", order);
      return 1;
    }
    auto goal_handle = goal_future.get();
    RCLCPP_INFO(
      node->get_logger(), "Goal %s (order %d) accepted, status %d",
      rclcpp_action::to_string(goal_handle->get_goal_id()).c_str(), order,
      goal_handle->get_status());
    goal_handles.push_back(goal_handle);
  }

  // Ask for the results, wait until the first goal is done, then cancel every goal
  // that is still running.
  std::vector<std::shared_future<GoalHandle::WrappedResult>> result_futures;
  for (const auto & goal_handle : goal_handles) {
    result_futures.push_back(client->async_get_result(goal_handle));
  }
  rclcpp::spin_until_future_complete(node, result_futures[0], 2s);

  auto cancel_future = client->async_cancel_all_goals();
  rclcpp::spin_until_future_complete(node, cancel_future, 2s);
  RCLCPP_INFO(
    node->get_logger(), "Cancel request: %zu goals are canceling",
    cancel_future.get()->goals_canceling.size());

  for (size_t i = 0; i < result_futures.size(); ++i) {
    rclcpp::spin_until_future_complete(node, result_futures[i], 5s);
    const auto result = result_futures[i].get();
    RCLCPP_INFO(
      node->get_logger(), "Goal %zu: result code %d, %zu numbers, status %d", i,
      static_cast<int>(result.code), result.result->sequence.size(),
      goal_handles[i]->get_status());
  }

  rclcpp::shutdown();
  return 0;
}
