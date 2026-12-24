#include <chrono>
#include <csignal>
#include <future>
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "mission_executor/mission_executor.hpp"

int main(int argc, char ** argv)
{
  // ROS's own handler would end all communication first. Then nobody could tell the flight
  // adapter that the mission is over. Blocked before any other thread starts, so that all inherit it.
  sigset_t signals;
  sigemptyset(&signals);
  sigaddset(&signals, SIGINT);
  sigaddset(&signals, SIGTERM);
  pthread_sigmask(SIG_BLOCK, &signals, nullptr);
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  auto node = std::make_shared<rclcpp::Node>("mission_executor");
  auto server = std::make_shared<MissionExecutor>(node);
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
  executor.add_node(node);
  auto spinning = std::async(std::launch::async, [&executor] { executor.spin(); });
  int signal = 0;
  sigwait(&signals, &signal);
  server->shutdown();
  // A signal can arrive before spin() has begun, and then a single cancel() would be lost.
  do {
    executor.cancel();
  } while (spinning.wait_for(std::chrono::milliseconds(50)) != std::future_status::ready);
  server.reset();
  node.reset();
  rclcpp::shutdown();
  return 0;
}
