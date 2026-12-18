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

#include "rclcpp/node_interfaces/shared_node_time_source.hpp"

#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/logging.hpp"
#include "rclcpp/parameter.hpp"
#include "rclcpp/parameter_value.hpp"

using rclcpp::node_interfaces::SharedNodeTimeSource;

namespace
{

const char * const use_sim_time_name = "use_sim_time";

bool
uses_sim_time(const rclcpp::Clock::SharedPtr & clock)
{
  return clock->get_clock_type() == RCL_ROS_TIME && clock->ros_time_is_active();
}

/// Declare use_sim_time with the value of the shared time source, after checking the override.
void
declare_use_sim_time(
  rclcpp::node_interfaces::NodeParametersInterface & node_parameters,
  bool sim_time)
{
  rclcpp::ParameterValue requested;
  const bool declared = node_parameters.has_parameter(use_sim_time_name);
  if (declared) {
    // Declared from the overrides (automatically_declare_parameters_from_overrides).
    requested = node_parameters.get_parameter(use_sim_time_name).get_parameter_value();
  } else {
    const auto & overrides = node_parameters.get_parameter_overrides();
    const auto it = overrides.find(use_sim_time_name);
    if (it != overrides.end()) {
      requested = it->second;
    }
  }
  if (requested.get_type() != rclcpp::PARAMETER_NOT_SET) {
    if (requested.get_type() != rclcpp::PARAMETER_BOOL) {
      throw std::invalid_argument("Invalid type for parameter 'use_sim_time', should be 'bool'");
    }
    if (requested.get<bool>() != sim_time) {
      throw std::invalid_argument(
              std::string("parameter 'use_sim_time' is ") +
              (sim_time ? "false" : "true") + " but the shared time source " +
              (sim_time ? "uses" : "does not use") + " simulated time; set 'use_sim_time' on "
              "the node that owns the time source");
    }
  }
  if (!declared) {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description =
      "Follows the time source shared with another node; set it on the node that owns the "
      "time source.";
    node_parameters.declare_parameter(
      use_sim_time_name, rclcpp::ParameterValue(sim_time), descriptor);
  }
}

}  // namespace

SharedNodeTimeSource::SharedNodeTimeSource(
  NodeTimeSourceInterface::SharedPtr time_source,
  NodeClockInterface::SharedPtr node_clock,
  NodeParametersInterface::SharedPtr node_parameters)
: time_source_(std::move(time_source)),
  node_clock_(std::move(node_clock)),
  node_parameters_(std::move(node_parameters))
{
  if (!time_source_) {
    throw std::invalid_argument("time_source must not be null");
  }
  // Share the original time source, so that this object does not need to outlive the nodes
  // that get it from this node.
  auto shared = std::dynamic_pointer_cast<SharedNodeTimeSource>(time_source_);
  if (shared) {
    time_source_ = shared->time_source_;
  }
  time_source_->attach_clock(node_clock_);

  const auto clock = node_clock_->get_clock();
  try {
    declare_use_sim_time(*node_parameters_, uses_sim_time(clock));
  } catch (...) {
    time_source_->detach_clock(node_clock_);
    throw;
  }

  // The parameter can only be "set" to the value of the shared time source.
  on_set_parameters_callback_ = node_parameters_->add_on_set_parameters_callback(
    [clock](const std::vector<rclcpp::Parameter> & parameters) {
      rcl_interfaces::msg::SetParametersResult result;
      result.successful = true;
      for (const auto & parameter : parameters) {
        if (parameter.get_name() != use_sim_time_name) {
          continue;
        }
        if (parameter.get_type() != rclcpp::PARAMETER_BOOL ||
        parameter.as_bool() != uses_sim_time(clock))
        {
          result.successful = false;
          result.reason =
          "'use_sim_time' follows the time source shared with another node; set it on the "
          "node that owns the time source";
        }
      }
      return result;
    });

  // Follow use_sim_time changes on the node that owns the time source.
  if (clock->get_clock_type() == RCL_ROS_TIME) {
    rcl_jump_threshold_t threshold;
    threshold.on_clock_change = true;
    threshold.min_forward.nanoseconds = 0;
    threshold.min_backward.nanoseconds = 0;
    clock_change_handler_ = clock->create_jump_callback(
      nullptr,
      [this](const rcl_time_jump_t & jump) {
        if (jump.clock_change != RCL_ROS_TIME_ACTIVATED &&
        jump.clock_change != RCL_ROS_TIME_DEACTIVATED)
        {
          return;
        }
        try {
          node_parameters_->set_parameters(
            {rclcpp::Parameter(use_sim_time_name, jump.clock_change == RCL_ROS_TIME_ACTIVATED)});
        } catch (const std::exception & exc) {
          RCLCPP_ERROR(
            rclcpp::get_logger("rclcpp"),
            "failed to update 'use_sim_time' from the shared time source: %s", exc.what());
        }
      },
      threshold);
  }
}

SharedNodeTimeSource::~SharedNodeTimeSource()
{
  clock_change_handler_.reset();
  try {
    node_parameters_->remove_on_set_parameters_callback(on_set_parameters_callback_.get());
    time_source_->detach_clock(node_clock_);
  } catch (const std::exception & exc) {
    RCLCPP_ERROR(
      rclcpp::get_logger("rclcpp"),
      "failed to detach clock from shared time source: %s", exc.what());
  } catch (...) {
    RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "failed to detach clock from shared time source");
  }
}

rclcpp::node_interfaces::NodeTimeSourceInterface::SharedPtr
SharedNodeTimeSource::get_shared_time_source() const
{
  return time_source_;
}

void
SharedNodeTimeSource::attach_clock(NodeClockInterface::SharedPtr node_clock)
{
  time_source_->attach_clock(std::move(node_clock));
}

void
SharedNodeTimeSource::detach_clock(NodeClockInterface::SharedPtr node_clock)
{
  time_source_->detach_clock(std::move(node_clock));
}
