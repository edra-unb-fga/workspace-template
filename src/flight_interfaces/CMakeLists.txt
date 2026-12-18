cmake_minimum_required(VERSION 3.16)
project(flight_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "action/Takeoff.action" "action/GoTo.action" "action/Land.action"
  "srv/BeginExecution.srv" "srv/FinishExecution.srv"
  "msg/FlightState.msg" "msg/MissionState.msg" "msg/BTTransition.msg"
  DEPENDENCIES geometry_msgs std_msgs)
ament_package()
