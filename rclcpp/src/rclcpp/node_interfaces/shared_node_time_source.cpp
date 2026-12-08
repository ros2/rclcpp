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
#include <utility>

#include "rclcpp/logging.hpp"

using rclcpp::node_interfaces::SharedNodeTimeSource;

SharedNodeTimeSource::SharedNodeTimeSource(
  NodeTimeSourceInterface::SharedPtr time_source,
  NodeClockInterface::SharedPtr node_clock)
: time_source_(std::move(time_source)),
  node_clock_(std::move(node_clock))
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
}

SharedNodeTimeSource::~SharedNodeTimeSource()
{
  try {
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
