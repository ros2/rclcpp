cmake_minimum_required(VERSION 3.20)

project(rclcpp_components)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(
    -Wall -Wextra -Wpedantic -Wnon-virtual-dtor -Woverloaded-virtual
    -Wformat=2 -Wconversion -Wshadow -Wsign-conversion -Wold-style-cast -Wcast-qual
  )
endif()

find_package(ament_cmake_ros REQUIRED)
find_package(ament_cmake_ros_core REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(class_loader REQUIRED)
find_package(composition_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rcpputils REQUIRED)
find_package(rmw REQUIRED)

# Add an interface library that can be depended upon by libraries who register components
add_library(component INTERFACE)
target_include_directories(component INTERFACE
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>")
target_link_libraries(component INTERFACE
  class_loader::class_loader
  rclcpp::rclcpp
  # Note we link public on purpose, as we want to export
  # the used C++ version as minimum to all consuming packages
  ament_cmake_ros_core::ament_ros_defaults)

add_library(
  component_manager
  SHARED
  src/component_manager.cpp
)
target_include_directories(component_manager PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>")
target_link_libraries(component_manager PUBLIC
  class_loader::class_loader
  composition_interfaces::composition_interfaces
  rclcpp::rclcpp
  rmw::rmw
  # Note we link public on purpose, as we want to export
  # the used C++ version as minimum to all consuming packages
  ament_cmake_ros_core::ament_ros_defaults
)
target_link_libraries(component_manager PRIVATE
  ament_index_cpp::ament_index_cpp
  rcpputils::rcpputils
  rcl_interfaces::rcl_interfaces
)
target_compile_definitions(component_manager
  PRIVATE "RCLCPP_COMPONENTS_BUILDING_LIBRARY")

add_executable(
  component_container
  src/component_container.cpp
)
target_link_libraries(component_container PRIVATE component_manager rclcpp::rclcpp)

set(node_main_template_install_dir "share/${PROJECT_NAME}")
install(FILES
  src/node_main.cpp.in
  DESTINATION ${node_main_template_install_dir})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(ament_cmake_google_benchmark REQUIRED)
  find_package(benchmark REQUIRED)
  ament_lint_auto_find_test_dependencies()

  set(components "")
  add_library(test_component SHARED test/components/test_component.cpp)
  target_link_libraries(test_component PRIVATE component)
  #rclcpp_components_register_nodes(test_component "test_rclcpp_components::TestComponent")
  set(components "${components}test_rclcpp_components::TestComponentFoo;$<TARGET_FILE:test_component>\n")
  set(components "${components}test_rclcpp_components::TestComponentBar;$<TARGET_FILE:test_component>\n")
  set(components "${components}test_rclcpp_components::TestComponentNoNode;$<TARGET_FILE:test_component>\n")

  # A properly formed resource only has one ';', this is used to catch an invalid resource entry
  set(invalid_components "test_rclcpp_components::TestComponentFoo;;$<TARGET_FILE:test_component>\n")

  file(GENERATE
    OUTPUT
    "${CMAKE_CURRENT_BINARY_DIR}/test_ament_index/$<CONFIG>/share/ament_index/resource_index/rclcpp_components/${PROJECT_NAME}"
    CONTENT "${components}")

  file(GENERATE
    OUTPUT
    "${CMAKE_CURRENT_BINARY_DIR}/test_ament_index/$<CONFIG>/share/ament_index/resource_index/rclcpp_components/invalid_${PROJECT_NAME}"
    CONTENT "${invalid_components}")

  set(append_library_dirs "${CMAKE_CURRENT_BINARY_DIR}")
  if(WIN32)
    set(append_library_dirs "${append_library_dirs}/$<CONFIG>")
  endif()

  ament_add_gtest(test_component_manager test/test_component_manager.cpp
    APPEND_ENV AMENT_PREFIX_PATH=${CMAKE_CURRENT_BINARY_DIR}/test_ament_index/$<CONFIG>
    APPEND_LIBRARY_DIRS "${append_library_dirs}")
  if(TARGET test_component_manager)
    target_link_libraries(test_component_manager component_manager)
  endif()

  ament_add_gtest(test_component_manager_api test/test_component_manager_api.cpp
    APPEND_ENV AMENT_PREFIX_PATH=${CMAKE_CURRENT_BINARY_DIR}/test_ament_index/$<CONFIG>
    APPEND_LIBRARY_DIRS "${append_library_dirs}")
  if(TARGET test_component_manager_api)
    target_link_libraries(test_component_manager_api component_manager)
  endif()

  ament_add_google_benchmark(benchmark_components
    test/benchmark/benchmark_components.cpp
    APPEND_ENV AMENT_PREFIX_PATH=${CMAKE_CURRENT_BINARY_DIR}/test_ament_index/$<CONFIG>
    APPEND_LIBRARY_DIRS "${append_library_dirs}")
  if(TARGET benchmark_components)
    target_link_libraries(benchmark_components component_manager)
  endif()

  # Configure a project that registers the same plugin name more than once,
  # with the rclcpp_components installed by this package.
  set(_dup_project "${CMAKE_CURRENT_SOURCE_DIR}/test/cmake/duplicate_plugins")
  set(_dup_args
    "-DPROJECT_DIR=${_dup_project}"
    "-Drclcpp_components_DIR=${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/cmake")
  set(_dup_error "The plugin name 'pkg::Node' is already registered by the target 'lib_a'")
  foreach(_case nodes_two_libraries node_two_libraries)
    ament_add_test(test_duplicate_plugins_${_case}
      COMMAND "${CMAKE_COMMAND}" ${_dup_args} "-DCASE=${_case}"
        "-DBINARY_DIR=${CMAKE_CURRENT_BINARY_DIR}/test_duplicate_plugins/${_case}"
        "-DEXPECTED_ERROR=${_dup_error}"
        -P "${CMAKE_CURRENT_SOURCE_DIR}/test/cmake/test_duplicate_plugins.cmake"
      GENERATE_RESULT_FOR_RETURN_CODE_ZERO
      TIMEOUT 120)
  endforeach()
  ament_add_test(test_duplicate_plugins_same_library
    COMMAND "${CMAKE_COMMAND}" ${_dup_args} -DCASE=same_library
      "-DBINARY_DIR=${CMAKE_CURRENT_BINARY_DIR}/test_duplicate_plugins/same_library"
      -DEXPECTED_ENTRIES=1
      -P "${CMAKE_CURRENT_SOURCE_DIR}/test/cmake/test_duplicate_plugins.cmake"
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
    TIMEOUT 120)
  ament_add_test(test_duplicate_plugins_other_resource_index
    COMMAND "${CMAKE_COMMAND}" ${_dup_args} -DCASE=other_resource_index
      "-DBINARY_DIR=${CMAKE_CURRENT_BINARY_DIR}/test_duplicate_plugins/other_resource_index"
      -P "${CMAKE_CURRENT_SOURCE_DIR}/test/cmake/test_duplicate_plugins.cmake"
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
    TIMEOUT 120)
endif()

install(
  TARGETS component component_manager EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

# Install executables
install(
  TARGETS component_container
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

# Install include directories
install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

# Install cmake
install(
  DIRECTORY cmake
  DESTINATION share/${PROJECT_NAME}
)

# Export modern CMake targets
ament_export_targets(export_${PROJECT_NAME})

ament_export_dependencies(class_loader composition_interfaces rclcpp rcpputils rmw)
ament_package(CONFIG_EXTRAS rclcpp_components-extras.cmake.in)
