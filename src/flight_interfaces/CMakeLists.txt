cmake_minimum_required(VERSION 3.16)
project(flight_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "action/Takeoff.action" "action/GoTo.action" "action/Hold.action" "action/Land.action"
  "srv/BeginMission.srv" "srv/EndMission.srv" "srv/LandNow.srv"
  "msg/VehicleState.msg" "msg/MissionProgress.msg" "msg/FlightLimits.msg" "msg/FlightCode.msg"
  "msg/MissionState.msg" "msg/BTTransition.msg"
  DEPENDENCIES builtin_interfaces geometry_msgs std_msgs)
ament_package()
