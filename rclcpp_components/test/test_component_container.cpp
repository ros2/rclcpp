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

#include <cstdio>
#include <string>

#ifndef COMPONENT_CONTAINER_PATH
#error "COMPONENT_CONTAINER_PATH must be defined"
#endif

namespace
{

// Run a command and return its combined stdout and stderr.
std::string run(const std::string & command)
{
  std::string output;
  FILE * pipe = popen((command + " 2>&1").c_str(), "r");
  if (pipe == nullptr) {
    return output;
  }
  char buffer[256];
  while (fgets(buffer, sizeof(buffer), pipe) != nullptr) {
    output += buffer;
  }
  pclose(pipe);
  return output;
}

const char container[] = COMPONENT_CONTAINER_PATH;

}  // namespace

TEST(TestComponentContainer, help_uses_ros_args_flag)
{
  const std::string output = run(std::string("\"") + container + "\" --help");
  EXPECT_NE(output.find("--executor-type multi-threaded --ros-args -p thread_num:=4"),
    std::string::npos) << output;
  EXPECT_EQ(output.find("--ros_args"), std::string::npos) << output;
}

TEST(TestComponentContainer, unknown_options_are_reported)
{
  // The container spins until it gets SIGINT, so stop it after a few seconds.
  const std::string output = run(
    std::string("timeout -s INT 3 \"") + container + "\" --multi-threaded --isolated");
  EXPECT_NE(output.find("Ignoring unknown argument '--multi-threaded'"), std::string::npos) <<
    output;
  EXPECT_EQ(output.find("Ignoring unknown argument '--isolated'"), std::string::npos) << output;
}
