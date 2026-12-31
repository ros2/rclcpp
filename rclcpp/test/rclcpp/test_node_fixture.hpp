// Copyright 2017 Open Source Robotics Foundation, Inc.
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

#ifndef RCLCPP__TEST_NODE_FIXTURE_HPP_
#define RCLCPP__TEST_NODE_FIXTURE_HPP_

#include <gtest/gtest.h>

#include <string>

#include "rclcpp/utilities.hpp"

#include "rcpputils/filesystem_helper.hpp"

class TestNode : public ::testing::Test
{
protected:
  static void SetUpTestCase()
  {
    rclcpp::init(0, nullptr);
  }

  static void TearDownTestCase()
  {
    rclcpp::shutdown();
  }

  void SetUp() override
  {
    test_resources_path /= "test_node";
  }

  rcpputils::fs::path test_resources_path{TEST_RESOURCES_DIRECTORY};
};

// Append a counter, so that every use gives a unique name.
inline std::string
operator"" _unq(const char * prefix, size_t prefix_length)
{
  static uint64_t count = 0;
  return std::string(prefix, prefix_length) + "_" + std::to_string(++count);
}

#endif  // RCLCPP__TEST_NODE_FIXTURE_HPP_
