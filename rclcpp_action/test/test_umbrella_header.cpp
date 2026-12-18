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


#include <gtest/gtest.h>

#include <memory>

#include "rclcpp/rclcpp.hpp"

// Only the umbrella header: every rclcpp_action name used here must come from it.
#include "rclcpp_action/rclcpp_action.hpp"

TEST(TestUmbrellaHeader, provides_the_generic_client)
{
  rclcpp::init(0, nullptr);
  auto node = std::make_shared<rclcpp::Node>("test_umbrella_header");
  rclcpp_action::GenericClient::SharedPtr client = rclcpp_action::create_generic_client(
    node, "fibonacci", "test_msgs/action/Fibonacci");
  EXPECT_NE(nullptr, client);
  client.reset();
  node.reset();
  rclcpp::shutdown();
}

TEST(TestUmbrellaHeader, provides_qos_and_exceptions)
{
  rclcpp::QoS qos = rclcpp_action::DefaultActionStatusQoS();
  EXPECT_EQ(1u, qos.depth());
  rclcpp_action::exceptions::UnknownGoalHandleError error;
  EXPECT_NE(nullptr, error.what());
}
