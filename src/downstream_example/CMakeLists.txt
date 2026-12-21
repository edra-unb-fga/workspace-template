cmake_minimum_required(VERSION 3.16)
project(downstream_example)
option(EDRA_WERROR "Treat warnings as errors" OFF)
set(CMAKE_CXX_STANDARD 17)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(behaviortree_ros2 REQUIRED)
find_package(behaviortree_cpp REQUIRED)
add_library(example_nodes SHARED src/report_execution.cpp)
target_compile_options(example_nodes PRIVATE -Wall -Wextra -Wpedantic $<$<BOOL:${EDRA_WERROR}>:-Werror>)
target_compile_definitions(example_nodes PRIVATE BT_PLUGIN_EXPORT)
target_link_libraries(example_nodes
  rclcpp::rclcpp
  behaviortree_ros2::behaviortree_ros2
  behaviortree_cpp::behaviortree_cpp
)
install(TARGETS example_nodes LIBRARY DESTINATION share/${PROJECT_NAME}/plugins)
install(DIRECTORY config trees DESTINATION share/${PROJECT_NAME})
ament_package()
