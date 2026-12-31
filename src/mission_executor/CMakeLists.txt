cmake_minimum_required(VERSION 3.16)
project(mission_executor)
option(EDRA_WERROR "Treat warnings as errors" OFF)
set(CMAKE_CXX_STANDARD 17)
find_package(ament_cmake REQUIRED)
find_package(Boost CONFIG REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(flight_interfaces REQUIRED)
find_package(target_interfaces REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(behaviortree_ros2 REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)
# The library that BehaviorTree.CPP already loads, not a second, static copy.
find_package(tinyxml2 REQUIRED COMPONENTS shared)

# Header-only: base classes for nodes, for this package's plugins and for other packages.
add_library(ros_nodes INTERFACE)
target_include_directories(ros_nodes INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(ros_nodes INTERFACE
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  behaviortree_ros2::behaviortree_ros2
  behaviortree_cpp::behaviortree_cpp
  ${flight_interfaces_TARGETS}
)

add_library(mission_loader STATIC src/mission_loader.cpp)
target_compile_options(mission_loader PRIVATE -Wall -Wextra -Wpedantic $<$<BOOL:${EDRA_WERROR}>:-Werror>)
target_link_libraries(mission_loader PUBLIC ros_nodes tinyxml2::tinyxml2 PRIVATE ament_index_cpp::ament_index_cpp)

add_executable(mission_runner src/mission_runner.cpp)
target_compile_options(mission_runner PRIVATE -Wall -Wextra -Wpedantic $<$<BOOL:${EDRA_WERROR}>:-Werror>)
target_include_directories(mission_runner PRIVATE include)
target_link_libraries(mission_runner
  mission_loader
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
target_link_libraries(flight_nodes ros_nodes)

add_library(mission_nodes SHARED src/mission_nodes.cpp)
target_compile_options(mission_nodes PRIVATE -Wall -Wextra -Wpedantic $<$<BOOL:${EDRA_WERROR}>:-Werror>)
target_compile_definitions(mission_nodes PRIVATE BT_PLUGIN_EXPORT)
target_link_libraries(mission_nodes ros_nodes ${vision_msgs_TARGETS})

add_library(target_nodes SHARED src/target_nodes.cpp)
target_compile_options(target_nodes PRIVATE -Wall -Wextra -Wpedantic $<$<BOOL:${EDRA_WERROR}>:-Werror>)
target_compile_definitions(target_nodes PRIVATE BT_PLUGIN_EXPORT)
target_link_libraries(target_nodes ros_nodes ${nav_msgs_TARGETS} ${target_interfaces_TARGETS} tf2::tf2 ${tf2_msgs_TARGETS})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(rosgraph_msgs REQUIRED)
  ament_add_gtest(test_mission_executor
    test/test_mission_executor.cpp test/test_mission_loader.cpp test/test_ros_nodes.cpp
    test/test_target_nodes.cpp)
  target_compile_options(test_mission_executor PRIVATE -Wall -Wextra -Wpedantic $<$<BOOL:${EDRA_WERROR}>:-Werror>)
  target_include_directories(test_mission_executor PRIVATE include)
  add_dependencies(test_mission_executor flight_nodes mission_nodes target_nodes)
  target_compile_definitions(test_mission_executor PRIVATE
    FLIGHT_PLUGIN="$<TARGET_FILE:flight_nodes>" MISSION_PLUGIN="$<TARGET_FILE:mission_nodes>"
    TARGET_PLUGIN="$<TARGET_FILE:target_nodes>")
  add_library(place_nodes SHARED test/place_nodes.cpp)
  target_compile_definitions(place_nodes PRIVATE BT_PLUGIN_EXPORT)
  target_link_libraries(place_nodes ros_nodes)
  file(WRITE ${CMAKE_CURRENT_BINARY_DIR}/no_nodes.cpp "void nothing() {}\n")
  add_library(no_nodes SHARED ${CMAKE_CURRENT_BINARY_DIR}/no_nodes.cpp)
  add_dependencies(test_mission_executor place_nodes no_nodes)
  target_compile_definitions(test_mission_executor PRIVATE
    PLACE_PLUGIN="$<TARGET_FILE:place_nodes>" NO_PLUGIN="$<TARGET_FILE:no_nodes>")
  # Two identical copies of the example plugin, as two teams would have after copying it.
  foreach(copy a b)
    configure_file(../downstream_example/src/report_execution.cpp example_copy_${copy}.cpp COPYONLY)
    add_library(example_copy_${copy} SHARED ${CMAKE_CURRENT_BINARY_DIR}/example_copy_${copy}.cpp)
    target_compile_definitions(example_copy_${copy} PRIVATE BT_PLUGIN_EXPORT)
    target_link_libraries(example_copy_${copy} ros_nodes)
    add_dependencies(test_mission_executor example_copy_${copy})
    target_compile_definitions(test_mission_executor PRIVATE
      EXAMPLE_COPY_${copy}="$<TARGET_FILE:example_copy_${copy}>")
  endforeach()
  target_link_libraries(test_mission_executor
    mission_loader
    Boost::headers
    rclcpp::rclcpp
    rclcpp_action::rclcpp_action
    ${flight_interfaces_TARGETS}
    ${target_interfaces_TARGETS}
    ${nav_msgs_TARGETS}
    ${tf2_msgs_TARGETS}
    ${vision_msgs_TARGETS}
    ${rosgraph_msgs_TARGETS}
    behaviortree_ros2::behaviortree_ros2
    behaviortree_cpp::behaviortree_cpp
  )
endif()

install(TARGETS mission_runner DESTINATION lib/${PROJECT_NAME})
install(TARGETS flight_nodes mission_nodes target_nodes LIBRARY DESTINATION share/${PROJECT_NAME}/plugins)
install(TARGETS ros_nodes EXPORT ${PROJECT_NAME}Targets)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
ament_export_targets(${PROJECT_NAME}Targets)
ament_export_dependencies(rclcpp rclcpp_action behaviortree_ros2 behaviortree_cpp flight_interfaces)
ament_package()
