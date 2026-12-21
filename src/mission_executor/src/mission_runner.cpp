#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "mission_executor/mission_executor.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("mission_executor");
  auto server = std::make_shared<MissionExecutor>(node);
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
  executor.add_node(node);
  executor.spin();
  server->shutdown();
  server.reset();
  node.reset();
  rclcpp::shutdown();
  return 0;
}
