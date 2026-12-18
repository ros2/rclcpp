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

# Configure test/cmake/duplicate_plugins with one CASE and check the result.
#
# usage: cmake -DCASE=<case> -DPROJECT_DIR=<dir> -DBINARY_DIR=<dir>
#   -Drclcpp_components_DIR=<dir> [-DEXPECTED_ERROR=<regex>]
#   [-DEXPECTED_ENTRIES=<number>] -P test_duplicate_plugins.cmake
#
# With EXPECTED_ERROR, the configuration must fail with that message.
# Otherwise it must succeed, and if EXPECTED_ENTRIES is given, the generated
# rclcpp_components index file must have that many lines.

file(REMOVE_RECURSE "${BINARY_DIR}")
execute_process(
  COMMAND "${CMAKE_COMMAND}" -S "${PROJECT_DIR}" -B "${BINARY_DIR}"
    "-DCASE=${CASE}" "-Drclcpp_components_DIR=${rclcpp_components_DIR}"
  RESULT_VARIABLE result
  OUTPUT_VARIABLE output
  ERROR_VARIABLE output)

if(DEFINED EXPECTED_ERROR)
  if(result EQUAL 0)
    message(FATAL_ERROR "Configuring CASE=${CASE} succeeded, expected an error:\n${output}")
  endif()
  # CMake wraps long messages, so compare with single spaces
  string(REGEX REPLACE "[ \n]+" " " flat_output "${output}")
  if(NOT flat_output MATCHES "${EXPECTED_ERROR}")
    message(FATAL_ERROR
      "Configuring CASE=${CASE} failed without '${EXPECTED_ERROR}':\n${output}")
  endif()
else()
  if(NOT result EQUAL 0)
    message(FATAL_ERROR "Configuring CASE=${CASE} failed:\n${output}")
  endif()
  if(DEFINED EXPECTED_ENTRIES)
    file(STRINGS
      "${BINARY_DIR}/ament_cmake_index/share/ament_index/resource_index/rclcpp_components/test_duplicate_plugins"
      entries)
    list(LENGTH entries count)
    if(NOT count EQUAL EXPECTED_ENTRIES)
      message(FATAL_ERROR
        "CASE=${CASE}: expected ${EXPECTED_ENTRIES} index entries, got ${count}: ${entries}")
    endif()
  endif()
endif()
