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
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "example_interfaces/action/fibonacci.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

using namespace std::chrono_literals;
using Fibonacci = example_interfaces::action::Fibonacci;
using GoalHandle = rclcpp_action::ClientGoalHandle<Fibonacci>;

std::string to_string(const std::vector<int32_t> & sequence)
{
  std::ostringstream out;
  for (const auto number : sequence) {
    out << number << " ";
  }
  return out.str();
}

class FibonacciClient : public rclcpp::Node
{
public:
  FibonacciClient()
  : Node("fibonacci_client")
  {
    order_ = declare_parameter("order", 10);
    cancel_after_ = declare_parameter("cancel_after", 0.0);
    client_ = rclcpp_action::create_client<Fibonacci>(this, "fibonacci");
    timer_ = create_wall_timer(0s, [this]() {send_goal();});
  }

private:
  void send_goal()
  {
    timer_->cancel();
    if (!client_->wait_for_action_server(5s)) {
      RCLCPP_ERROR(get_logger(), "The action server is not available");
      rclcpp::shutdown();
      return;
    }

    Fibonacci::Goal goal;
    goal.order = order_;
    RCLCPP_INFO(get_logger(), "Sending goal: order %d", goal.order);

    rclcpp_action::Client<Fibonacci>::SendGoalOptions options;
    options.goal_response_callback = [this](GoalHandle::SharedPtr goal_handle) {
        if (!goal_handle) {
          RCLCPP_ERROR(get_logger(), "Goal was rejected by the server");
          rclcpp::shutdown();
          return;
        }
        RCLCPP_INFO(get_logger(), "Goal accepted, waiting for the result");
        if (cancel_after_ > 0.0) {
          cancel_timer_ = create_wall_timer(
            std::chrono::duration<double>(cancel_after_), [this, goal_handle]() {
              cancel_timer_->cancel();
              RCLCPP_INFO(get_logger(), "Canceling the goal");
              client_->async_cancel_goal(goal_handle);
            });
        }
      };
    options.feedback_callback = [this](
      GoalHandle::SharedPtr, const std::shared_ptr<const Fibonacci::Feedback> feedback) {
        RCLCPP_INFO(get_logger(), "Feedback: %s", to_string(feedback->sequence).c_str());
      };
    options.result_callback = [this](const GoalHandle::WrappedResult & result) {
        switch (result.code) {
          case rclcpp_action::ResultCode::SUCCEEDED:
            RCLCPP_INFO(get_logger(), "Succeeded: %s", to_string(result.result->sequence).c_str());
            break;
          case rclcpp_action::ResultCode::ABORTED:
            RCLCPP_ERROR(get_logger(), "Aborted after %zu numbers", result.result->sequence.size());
            break;
          case rclcpp_action::ResultCode::CANCELED:
            RCLCPP_WARN(get_logger(), "Canceled: %s", to_string(result.result->sequence).c_str());
            break;
          default:
            RCLCPP_ERROR(get_logger(), "Unknown result code");
            break;
        }
        rclcpp::shutdown();
      };
    client_->async_send_goal(goal, options);
  }

  rclcpp_action::Client<Fibonacci>::SharedPtr client_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::TimerBase::SharedPtr cancel_timer_;
  int order_;
  double cancel_after_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FibonacciClient>());
  rclcpp::shutdown();
  return 0;
}
