#include <algorithm>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <exception>
#include <future>
#include <iostream>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include "mission_executor/mission_executor.hpp"

// With --check it only loads and checks the mission, exactly as it does before it accepts one.
int main(int argc, char ** argv)
{
  const bool check_only = std::find(argv, argv + argc, std::string("--check")) != argv + argc;
  sigset_t signals;
  sigemptyset(&signals);
  if (check_only) {
    // A check must stay invisible to a drone that is flying on the same network.
    setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "OFF", 1);
    rclcpp::init(argc, argv);
  } else {
    // ROS's own handler would end all communication first. Then nobody could tell the flight
    // adapter that the mission is over. Blocked before any other thread starts, so that all inherit
    // it.
    sigaddset(&signals, SIGINT);
    sigaddset(&signals, SIGTERM);
    pthread_sigmask(SIG_BLOCK, &signals, nullptr);
    rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  }
  int status = 0;
  try {
    auto node = std::make_shared<rclcpp::Node>("mission_executor");
    auto server = std::make_shared<MissionExecutor>(node);
    server->loadMission();
    if (!check_only) {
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
    }
  } catch (const mission_executor::MissionError & error) {
    std::cerr << error.what() << std::endl;
    status = 1;
  }
  rclcpp::shutdown();
  return status;
}
