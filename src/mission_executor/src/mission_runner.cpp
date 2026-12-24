#include <algorithm>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include "mission_executor/mission_executor.hpp"

// With --check it only loads and checks the mission, exactly as it does before it accepts one.
int main(int argc, char ** argv)
{
  const bool check_only = std::find(argv, argv + argc, std::string("--check")) != argv + argc;
  if (check_only) {
    // A check must stay invisible to a drone that is flying on the same network.
    setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "OFF", 1);
  }
  rclcpp::init(argc, argv);
  int status = 0;
  try {
    auto node = std::make_shared<rclcpp::Node>("mission_executor");
    auto server = std::make_shared<MissionExecutor>(node);
    server->loadMission();
    if (!check_only) {
      rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
      executor.add_node(node);
      executor.spin();
    }
    server->shutdown();
  } catch (const mission_executor::MissionError & error) {
    std::cerr << error.what() << std::endl;
    status = 1;
  }
  rclcpp::shutdown();
  return status;
}
