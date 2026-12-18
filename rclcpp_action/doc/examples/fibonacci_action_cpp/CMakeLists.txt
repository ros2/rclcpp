cmake_minimum_required(VERSION 3.20)
project(fibonacci_action_cpp)

find_package(ament_cmake REQUIRED)
find_package(example_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)

foreach(program fibonacci_server fibonacci_client multi_goal_client generic_fibonacci_client)
  add_executable(${program} src/${program}.cpp)
  target_link_libraries(${program} PRIVATE
    ${example_interfaces_TARGETS} rclcpp::rclcpp rclcpp_action::rclcpp_action)
  install(TARGETS ${program} DESTINATION lib/${PROJECT_NAME})
endforeach()

ament_package()
