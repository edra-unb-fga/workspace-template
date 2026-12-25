cmake_minimum_required(VERSION 3.16)
project(target_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Target.msg" "msg/TargetList.msg" "srv/MarkTarget.srv"
  DEPENDENCIES builtin_interfaces geometry_msgs std_msgs)
ament_package()
