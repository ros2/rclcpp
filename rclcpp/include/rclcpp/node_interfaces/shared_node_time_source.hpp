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

#ifndef RCLCPP__NODE_INTERFACES__SHARED_NODE_TIME_SOURCE_HPP_
#define RCLCPP__NODE_INTERFACES__SHARED_NODE_TIME_SOURCE_HPP_

#include "rclcpp/macros.hpp"
#include "rclcpp/node_interfaces/node_clock_interface.hpp"
#include "rclcpp/node_interfaces/node_time_source_interface.hpp"
#include "rclcpp/visibility_control.hpp"

namespace rclcpp
{
namespace node_interfaces
{

/// NodeTimeSource part of the Node API for a node that uses the time source of another node.
/**
 * The node's clock is attached to the shared time source for the lifetime of this object, and
 * detached when it is destroyed.
 * Passing this object as the time source of a further node shares the original time source:
 * the further node does not keep this node's clock attached.
 */
class SharedNodeTimeSource : public NodeTimeSourceInterface
{
public:
  RCLCPP_SMART_PTR_ALIASES_ONLY(SharedNodeTimeSource)

  /// Attach the clock of a node to a shared time source.
  /**
   * \param[in] time_source The time source to share, usually the one of another node.
   * \param[in] node_clock The clock interface of the node that shares the time source.
   * \throws std::invalid_argument if time_source is null, or if the node's clock is not of
   *   RCL_ROS_TIME type while the shared time source uses simulated time.
   */
  RCLCPP_PUBLIC
  SharedNodeTimeSource(
    NodeTimeSourceInterface::SharedPtr time_source,
    NodeClockInterface::SharedPtr node_clock);

  RCLCPP_PUBLIC
  ~SharedNodeTimeSource() override;

  /// Return the shared time source, which is never a SharedNodeTimeSource.
  RCLCPP_PUBLIC
  NodeTimeSourceInterface::SharedPtr
  get_shared_time_source() const;

  RCLCPP_PUBLIC
  void
  attach_clock(NodeClockInterface::SharedPtr node_clock) override;

  RCLCPP_PUBLIC
  void
  detach_clock(NodeClockInterface::SharedPtr node_clock) override;

private:
  RCLCPP_DISABLE_COPY(SharedNodeTimeSource)

  /// The shared time source; never a SharedNodeTimeSource itself.
  NodeTimeSourceInterface::SharedPtr time_source_;
  NodeClockInterface::SharedPtr node_clock_;
};

}  // namespace node_interfaces
}  // namespace rclcpp

#endif  // RCLCPP__NODE_INTERFACES__SHARED_NODE_TIME_SOURCE_HPP_
