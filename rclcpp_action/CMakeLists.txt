cmake_minimum_required(VERSION 3.20)

project(rclcpp_action)

find_package(ament_cmake_ros REQUIRED)
find_package(ament_cmake_ros_core REQUIRED)
find_package(action_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl REQUIRED)
find_package(rcl_action REQUIRED)
find_package(rcpputils REQUIRED)
find_package(rosidl_runtime_c REQUIRED)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(
    -Wall -Wextra -Wpedantic -Wnon-virtual-dtor -Woverloaded-virtual
    -Wformat=2 -Wconversion -Wshadow -Wsign-conversion -Wcast-qual
  )
endif()

add_library(${PROJECT_NAME}
  src/client_base.cpp
  src/create_generic_client.cpp
  src/generic_client.cpp
  src/generic_client_goal_handle.cpp
  src/graph.cpp
  src/qos.cpp
  src/server.cpp
  src/server_goal_handle.cpp
  src/types.cpp
)
target_include_directories(${PROJECT_NAME}
  PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>")
target_link_libraries(${PROJECT_NAME} PUBLIC
  action_msgs::action_msgs
  rcl::rcl
  rcl_action::rcl_action
  rclcpp::rclcpp
  rosidl_runtime_c::rosidl_runtime_c
  # Note we link public on purpose, as we want to export
  # the used C++ version as minimum to all consuming packages
  ament_cmake_ros_core::ament_ros_defaults
)
target_link_libraries(${PROJECT_NAME} PRIVATE
  rcpputils::rcpputils
)

# Causes the visibility macros to use dllexport rather than dllimport,
# which is appropriate when building the dll but not consuming it.
target_compile_definitions(${PROJECT_NAME}
  PRIVATE "RCLCPP_ACTION_BUILDING_LIBRARY")

install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME})

install(
  TARGETS ${PROJECT_NAME}
  EXPORT ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

# Export modern CMake targets
ament_export_targets(${PROJECT_NAME})

ament_export_dependencies(action_msgs rcl_action rclcpp rosidl_runtime_c)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_lint_auto REQUIRED)
  find_package(mimick_vendor REQUIRED)
  ament_lint_auto_find_test_dependencies()

  add_subdirectory(test/benchmark)

  ament_add_gtest(test_client test/test_client.cpp TIMEOUT 180)
  ament_add_test_label(test_client mimick)
  if(TARGET test_client)
    target_link_libraries(test_client
      ${PROJECT_NAME}
      mimick
      rcl::rcl
      rcl_action::rcl_action
      rclcpp::rclcpp
      rcutils::rcutils
      test_msgs::test_msgs
    )
  endif()

  ament_add_gtest(test_generic_client test/test_generic_client.cpp TIMEOUT 180)
  ament_add_test_label(test_generic_client mimick)
  if(TARGET test_generic_client)
    target_link_libraries(test_generic_client
      ${PROJECT_NAME}
      mimick
      rcl::rcl
      rcl_action::rcl_action
      rclcpp::rclcpp
      rcutils::rcutils
      test_msgs::test_msgs
    )
  endif()

  ament_add_gtest(test_graph test/test_graph.cpp TIMEOUT 180)
  if(TARGET test_graph)
    target_link_libraries(test_graph
      ${PROJECT_NAME}
      rcl::rcl
      rcl_action::rcl_action
      rclcpp::rclcpp
      test_msgs::test_msgs
    )
  endif()

  # The test verifies that the plugin is unloaded, which is implemented for Linux only.
  if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    add_library(test_plugin_unload_library SHARED test/plugin_unload/plugin_unload_library.cpp)
    target_link_libraries(test_plugin_unload_library ${PROJECT_NAME} test_msgs::test_msgs)
    if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
      # Symbols of type STB_GNU_UNIQUE would prevent the library from being unloaded.
      target_compile_options(test_plugin_unload_library PRIVATE -fno-gnu-unique)
    endif()

    ament_add_gtest(test_plugin_unload test/plugin_unload/test_plugin_unload.cpp TIMEOUT 120)
    if(TARGET test_plugin_unload)
      target_compile_definitions(test_plugin_unload PRIVATE
        PLUGIN_PATH="$<TARGET_FILE:test_plugin_unload_library>")
      # The test doesn't use these libraries itself, but they must be loaded before the plugin
      # and stay loaded after it, see the comment in the test.
      target_link_options(test_plugin_unload PRIVATE "-Wl,--no-as-needed")
      target_link_libraries(test_plugin_unload
        ${PROJECT_NAME}
        action_msgs::action_msgs
        rclcpp::rclcpp
        rcpputils::rcpputils
        test_msgs::test_msgs)
      add_dependencies(test_plugin_unload test_plugin_unload_library)
    endif()
  endif()

  ament_add_gtest(test_server test/test_server.cpp TIMEOUT 180)
  ament_add_test_label(test_server mimick)
  if(TARGET test_server)
    target_link_libraries(test_server
      ${PROJECT_NAME}
      mimick
      rcl_action::rcl_action
      rclcpp::rclcpp
      test_msgs::test_msgs
    )
  endif()

  ament_add_gtest(test_server_goal_handle test/test_server_goal_handle.cpp)
  ament_add_test_label(test_server_goal_handle mimick)
  if(TARGET test_server_goal_handle)
    target_link_libraries(test_server_goal_handle
      ${PROJECT_NAME}
      action_msgs::action_msgs
      mimick
      rclcpp::rclcpp
      test_msgs::test_msgs
    )
  endif()

  ament_add_gtest(test_traits test/test_traits.cpp)
  if(TARGET test_traits)
    target_link_libraries(test_traits
      ${PROJECT_NAME}
      test_msgs::test_msgs
    )
  endif()

  ament_add_gtest(test_umbrella_header test/test_umbrella_header.cpp)
  if(TARGET test_umbrella_header)
    target_link_libraries(test_umbrella_header
      ${PROJECT_NAME}
      rclcpp::rclcpp
      test_msgs::test_msgs
    )
  endif()

  ament_add_gtest(test_types test/test_types.cpp)
  if(TARGET test_types)
    target_link_libraries(test_types
      ${PROJECT_NAME}
      test_msgs::test_msgs
    )
  endif()
endif()

ament_package()
