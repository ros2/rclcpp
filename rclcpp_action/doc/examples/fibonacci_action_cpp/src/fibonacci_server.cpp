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

#include <chrono>
#include <cstdint>
#include <limits>
#include <memory>
#include <thread>

#include "example_interfaces/action/fibonacci.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

using Fibonacci = example_interfaces::action::Fibonacci;
using GoalHandle = rclcpp_action::ServerGoalHandle<Fibonacci>;

class FibonacciServer : public rclcpp::Node
{
public:
  FibonacciServer()
  : Node("fibonacci_server")
  {
    period_ = std::chrono::milliseconds(declare_parameter("period_ms", 500));
    blocking_ = declare_parameter("blocking", false);

    server_ = rclcpp_action::create_server<Fibonacci>(
      this, "fibonacci",
      [this](const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const Fibonacci::Goal> goal) {
        return handle_goal(uuid, goal);
      },
      [this](const std::shared_ptr<GoalHandle> goal_handle) {
        return handle_cancel(goal_handle);
      },
      [this](const std::shared_ptr<GoalHandle> goal_handle) {
        handle_accepted(goal_handle);
      });

    if (declare_parameter("introspection", false)) {
      // Publish the goal, cancel and result service calls so `ros2 action echo` can show them.
      server_->configure_introspection(
        get_clock(), rclcpp::SystemDefaultsQoS(), RCL_SERVICE_INTROSPECTION_CONTENTS);
    }
  }

private:
  rclcpp_action::GoalResponse handle_goal(
    const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const Fibonacci::Goal> goal)
  {
    RCLCPP_INFO(
      get_logger(), "Goal request %s: order %d",
      rclcpp_action::to_string(uuid).c_str(), goal->order);
    if (goal->order < 1 || goal->order > 100) {
      RCLCPP_WARN(get_logger(), "Rejecting the goal: order must be between 1 and 100");
      return rclcpp_action::GoalResponse::REJECT;
    }
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handle_cancel(const std::shared_ptr<GoalHandle>)
  {
    RCLCPP_INFO(get_logger(), "Cancel request received, accepting it");
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handle_accepted(const std::shared_ptr<GoalHandle> goal_handle)
  {
    if (blocking_) {
      // Don't do this: it blocks the executor until the goal is done.
      execute(goal_handle);
    } else {
      // Run the goal in its own thread so the executor keeps serving requests.
      std::thread{[this, goal_handle]() {execute(goal_handle);}}.detach();
    }
  }

  void execute(const std::shared_ptr<GoalHandle> goal_handle)
  {
    const auto goal = goal_handle->get_goal();
    auto feedback = std::make_shared<Fibonacci::Feedback>();
    auto result = std::make_shared<Fibonacci::Result>();
    auto & sequence = feedback->sequence;
    sequence = {0, 1};

    for (int i = 1; i < goal->order && rclcpp::ok(); ++i) {
      if (goal_handle->is_canceling()) {
        result->sequence = sequence;
        goal_handle->canceled(result);
        RCLCPP_INFO(get_logger(), "Goal canceled");
        return;
      }
      const int64_t next = static_cast<int64_t>(sequence[i]) + sequence[i - 1];
      if (next > std::numeric_limits<int32_t>::max()) {
        result->sequence = sequence;
        goal_handle->abort(result);
        RCLCPP_ERROR(get_logger(), "Goal aborted: the next number doesn't fit in an int32");
        return;
      }
      sequence.push_back(static_cast<int32_t>(next));
      goal_handle->publish_feedback(feedback);
      RCLCPP_INFO(get_logger(), "Feedback: %zu numbers", sequence.size());
      std::this_thread::sleep_for(period_);
    }

    if (rclcpp::ok()) {
      result->sequence = sequence;
      goal_handle->succeed(result);
      RCLCPP_INFO(get_logger(), "Goal succeeded");
    }
  }

  rclcpp_action::Server<Fibonacci>::SharedPtr server_;
  std::chrono::milliseconds period_;
  bool blocking_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FibonacciServer>());
  rclcpp::shutdown();
  return 0;
}
