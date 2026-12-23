cmake_minimum_required(VERSION 3.16)
project(mission_executor)
option(EDRA_WERROR "Treat warnings as errors" OFF)
set(CMAKE_CXX_STANDARD 17)
find_package(ament_cmake REQUIRED)
find_package(Boost CONFIG REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(flight_interfaces REQUIRED)
find_package(behaviortree_ros2 REQUIRED)
find_package(behaviortree_cpp REQUIRED)

add_executable(mission_runner src/mission_runner.cpp)
target_compile_options(mission_runner PRIVATE -Wall -Wextra -Wpedantic $<$<BOOL:${EDRA_WERROR}>:-Werror>)
target_include_directories(mission_runner PRIVATE include)
target_link_libraries(mission_runner
  Boost::headers
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  ${flight_interfaces_TARGETS}
  behaviortree_ros2::behaviortree_ros2
  behaviortree_cpp::behaviortree_cpp
)

add_library(flight_nodes SHARED src/flight_nodes.cpp)
target_compile_options(flight_nodes PRIVATE -Wall -Wextra -Wpedantic $<$<BOOL:${EDRA_WERROR}>:-Werror>)
target_compile_definitions(flight_nodes PRIVATE BT_PLUGIN_EXPORT)
target_link_libraries(flight_nodes
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  ${flight_interfaces_TARGETS}
  behaviortree_ros2::behaviortree_ros2
  behaviortree_cpp::behaviortree_cpp
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_mission_executor test/test_mission_executor.cpp)
  target_compile_options(test_mission_executor PRIVATE -Wall -Wextra -Wpedantic $<$<BOOL:${EDRA_WERROR}>:-Werror>)
  target_include_directories(test_mission_executor PRIVATE include)
  add_dependencies(test_mission_executor flight_nodes)
  target_compile_definitions(test_mission_executor PRIVATE FLIGHT_PLUGIN="$<TARGET_FILE:flight_nodes>")
  # Two identical copies of the example plugin, as two teams would have after copying it.
  foreach(copy a b)
    configure_file(../downstream_example/src/report_execution.cpp example_copy_${copy}.cpp COPYONLY)
    add_library(example_copy_${copy} SHARED ${CMAKE_CURRENT_BINARY_DIR}/example_copy_${copy}.cpp)
    target_compile_definitions(example_copy_${copy} PRIVATE BT_PLUGIN_EXPORT)
    target_link_libraries(example_copy_${copy}
      rclcpp::rclcpp
      behaviortree_ros2::behaviortree_ros2
      behaviortree_cpp::behaviortree_cpp
    )
    add_dependencies(test_mission_executor example_copy_${copy})
    target_compile_definitions(test_mission_executor PRIVATE
      EXAMPLE_COPY_${copy}="$<TARGET_FILE:example_copy_${copy}>")
  endforeach()
  target_link_libraries(test_mission_executor
    Boost::headers
    rclcpp::rclcpp
    rclcpp_action::rclcpp_action
    ${flight_interfaces_TARGETS}
    behaviortree_ros2::behaviortree_ros2
    behaviortree_cpp::behaviortree_cpp
  )
endif()

install(TARGETS mission_runner DESTINATION lib/${PROJECT_NAME})
install(TARGETS flight_nodes LIBRARY DESTINATION share/${PROJECT_NAME}/plugins)
ament_package()
