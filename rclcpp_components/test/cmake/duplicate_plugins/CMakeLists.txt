# Copyright 2026 Open Source Robotics Foundation, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

# Configured by test/cmake/test_duplicate_plugins.cmake with -DCASE=<case>.
cmake_minimum_required(VERSION 3.20)

project(test_duplicate_plugins CXX)

find_package(ament_cmake REQUIRED)
find_package(rclcpp_components REQUIRED)

file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/empty.cpp" "")
add_library(lib_a SHARED "${CMAKE_CURRENT_BINARY_DIR}/empty.cpp")
add_library(lib_b SHARED "${CMAKE_CURRENT_BINARY_DIR}/empty.cpp")

if(CASE STREQUAL "nodes_two_libraries")
  rclcpp_components_register_nodes(lib_a "pkg::Node")
  rclcpp_components_register_nodes(lib_b "pkg::Node")
elseif(CASE STREQUAL "node_two_libraries")
  rclcpp_components_register_nodes(lib_a "pkg::Node")
  rclcpp_components_register_node(lib_b PLUGIN "pkg::Node" EXECUTABLE node_b)
elseif(CASE STREQUAL "same_library")
  # Two executables for the same component are fine
  rclcpp_components_register_node(lib_a PLUGIN "pkg::Node" EXECUTABLE node_1)
  rclcpp_components_register_node(lib_a PLUGIN "pkg::Node" EXECUTABLE node_2)
  rclcpp_components_register_nodes(lib_a "pkg::Node")
elseif(CASE STREQUAL "other_resource_index")
  # Each resource index has its own names
  rclcpp_components_register_nodes(lib_a "pkg::Node")
  rclcpp_components_register_nodes(lib_b "pkg::Node" RESOURCE_INDEX other_components)
else()
  message(FATAL_ERROR "Unknown CASE '${CASE}'")
endif()

# Write the index like ament_package() does, without needing a package.xml
# (which would make colcon find this directory as a package).
ament_execute_extensions(ament_package)
