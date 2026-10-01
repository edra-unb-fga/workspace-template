#include <chrono>
#include <functional>
#include <future>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <behaviortree_cpp/bt_factory.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <flight_interfaces/action/takeoff.hpp>
#include <flight_interfaces/action/go_to.hpp>
#include <flight_interfaces/action/land.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>

using namespace std::chrono_literals;

template<class ActionT>
class FlightAction : public BT::StatefulActionNode {
public:
  using GoalHandle = rclcpp_action::ClientGoalHandle<ActionT>;
  FlightAction(const std::string& name, const BT::NodeConfig& config,
               rclcpp::Node::SharedPtr node, const std::string& action_name)
      : BT::StatefulActionNode(name, config), node_(node),
        client_(rclcpp_action::create_client<ActionT>(node, action_name)) {}

  BT::NodeStatus onStart() override {
    if (!client_->wait_for_action_server(0s)) return BT::NodeStatus::FAILURE;
    typename ActionT::Goal goal;
    if (!fillGoal(goal)) return BT::NodeStatus::FAILURE;
    std::cout << "starting " << name() << std::endl;
    goal_future_ = client_->async_send_goal(goal);
    return BT::NodeStatus::RUNNING;
  }
  BT::NodeStatus onRunning() override {
    if (!handle_) {
      if (goal_future_.wait_for(0s) != std::future_status::ready) return BT::NodeStatus::RUNNING;
      handle_ = goal_future_.get();
      if (!handle_) {
        std::cerr << name() << " goal rejected" << std::endl;
        return BT::NodeStatus::FAILURE;
      }
      result_future_ = client_->async_get_result(handle_);
    }
    if (result_future_.wait_for(0s) != std::future_status::ready) return BT::NodeStatus::RUNNING;
    auto result = result_future_.get();
    if (result.code != rclcpp_action::ResultCode::SUCCEEDED || !result.result || !result.result->success) {
      std::cerr << name() << " failed: "
                << (result.result ? result.result->message : "no result") << std::endl;
      return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::SUCCESS;
  }
  void onHalted() override { client_->async_cancel_all_goals(); }
protected:
  virtual bool fillGoal(typename ActionT::Goal& goal) = 0;
  rclcpp::Node::SharedPtr node_;
private:
  typename rclcpp_action::Client<ActionT>::SharedPtr client_;
  std::shared_future<typename GoalHandle::SharedPtr> goal_future_;
  std::shared_future<typename GoalHandle::WrappedResult> result_future_;
  typename GoalHandle::SharedPtr handle_;
};

class TakeoffNode : public FlightAction<flight_interfaces::action::Takeoff> {
public:
  TakeoffNode(const std::string& name, const BT::NodeConfig& config, rclcpp::Node::SharedPtr node)
      : FlightAction(name, config, node, "/flight/takeoff") {}
  static BT::PortsList providedPorts() { return {BT::InputPort<double>("altitude_m"), BT::InputPort<double>("timeout_s")}; }
protected:
  bool fillGoal(flight_interfaces::action::Takeoff::Goal& goal) override {
    auto alt = getInput<double>("altitude_m"); auto timeout = getInput<double>("timeout_s");
    if (!alt || !timeout) return false;
    goal.altitude_m = alt.value(); goal.timeout_s = timeout.value(); return true;
  }
};

class GoToNode : public FlightAction<flight_interfaces::action::GoTo> {
public:
  GoToNode(const std::string& name, const BT::NodeConfig& config, rclcpp::Node::SharedPtr node)
      : FlightAction(name, config, node, "/flight/go_to") {}
  static BT::PortsList providedPorts() {
    return {BT::InputPort<double>("x"), BT::InputPort<double>("y"), BT::InputPort<double>("z"),
            BT::InputPort<double>("tolerance_m"), BT::InputPort<double>("hold_s"), BT::InputPort<double>("timeout_s")};
  }
protected:
  bool fillGoal(flight_interfaces::action::GoTo::Goal& goal) override {
    auto x = getInput<double>("x"), y = getInput<double>("y"), z = getInput<double>("z");
    auto tol = getInput<double>("tolerance_m"), hold = getInput<double>("hold_s"), timeout = getInput<double>("timeout_s");
    if (!x || !y || !z || !tol || !hold || !timeout) return false;
    goal.position_enu_m.x = x.value(); goal.position_enu_m.y = y.value(); goal.position_enu_m.z = z.value();
    goal.tolerance_m = tol.value(); goal.hold_s = hold.value(); goal.timeout_s = timeout.value(); return true;
  }
};

class LandNode : public FlightAction<flight_interfaces::action::Land> {
public:
  LandNode(const std::string& name, const BT::NodeConfig& config, rclcpp::Node::SharedPtr node)
      : FlightAction(name, config, node, "/flight/land") {}
  static BT::PortsList providedPorts() { return {BT::InputPort<double>("timeout_s")}; }
protected:
  bool fillGoal(flight_interfaces::action::Land::Goal& goal) override {
    auto timeout = getInput<double>("timeout_s"); if (!timeout) return false;
    goal.timeout_s = timeout.value(); return true;
  }
};

template<class T>
void registerNode(BT::BehaviorTreeFactory& factory, const std::string& id, rclcpp::Node::SharedPtr node) {
  factory.registerBuilder<T>(id, [node](const std::string& name, const BT::NodeConfig& config) {
    return std::make_unique<T>(name, config, node);
  });
}

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("mission_runner");
  auto takeoff = node->declare_parameter<double>("takeoff_m", 2.0);
  auto x = node->declare_parameter<double>("x", 2.0);
  auto y = node->declare_parameter<double>("y", 0.0);
  auto z = node->declare_parameter<double>("z", 2.0);
  auto tolerance = node->declare_parameter<double>("tolerance_m", 0.35);
  auto hold = node->declare_parameter<double>("hold_s", 2.0);
  auto timeout = node->declare_parameter<double>("timeout_s", 90.0);
  auto tree_file = node->declare_parameter<std::string>("tree_file", "");
  if (tree_file.empty()) { std::cerr << "tree_file parameter required\n"; rclcpp::shutdown(); return 2; }
  auto takeoff_client = rclcpp_action::create_client<flight_interfaces::action::Takeoff>(node, "/flight/takeoff");
  auto goto_client = rclcpp_action::create_client<flight_interfaces::action::GoTo>(node, "/flight/go_to");
  auto land_client = rclcpp_action::create_client<flight_interfaces::action::Land>(node, "/flight/land");
  auto action_deadline = std::chrono::steady_clock::now() + 180s;
  auto wait_for_server = [&](auto& client) {
    while (rclcpp::ok() && std::chrono::steady_clock::now() < action_deadline) {
      if (client->wait_for_action_server(1s)) return true;
    }
    return false;
  };
  if (!wait_for_server(takeoff_client) || !wait_for_server(goto_client) ||
      !wait_for_server(land_client)) {
    std::cerr << "flight action servers unavailable\n"; rclcpp::shutdown(); return 2;
  }
  bool status_ready = false, position_ready = false;
  auto status_sub = node->create_subscription<px4_msgs::msg::VehicleStatus>(
      "/fmu/out/vehicle_status_v1", rclcpp::SensorDataQoS(),
      [&](px4_msgs::msg::VehicleStatus::SharedPtr msg) { status_ready = msg->pre_flight_checks_pass; });
  auto position_sub = node->create_subscription<px4_msgs::msg::VehicleLocalPosition>(
      "/fmu/out/vehicle_local_position_v1", rclcpp::SensorDataQoS(),
      [&](px4_msgs::msg::VehicleLocalPosition::SharedPtr msg) { position_ready = msg->xy_valid && msg->z_valid; });
  auto ready_deadline = std::chrono::steady_clock::now() + 60s;
  while (rclcpp::ok() && !(status_ready && position_ready && node->get_clock()->now().nanoseconds() > 0)
         && std::chrono::steady_clock::now() < ready_deadline) {
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(100ms);
  }
  if (!(status_ready && position_ready && node->get_clock()->now().nanoseconds() > 0)) {
    std::cerr << "PX4 position, preflight, or simulation clock unavailable\n";
    rclcpp::shutdown(); return 2;
  }
  BT::BehaviorTreeFactory factory;
  registerNode<TakeoffNode>(factory, "Takeoff", node);
  registerNode<GoToNode>(factory, "GoTo", node);
  registerNode<LandNode>(factory, "Land", node);
  auto board = BT::Blackboard::create();
  board->set("takeoff_m", takeoff); board->set("x", x); board->set("y", y); board->set("z", z);
  board->set("tolerance_m", tolerance); board->set("hold_s", hold); board->set("timeout_s", timeout);
  auto tree = factory.createTreeFromFile(tree_file, board);
  BT::NodeStatus result = BT::NodeStatus::RUNNING;
  auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(static_cast<int>(timeout * 3 + 30));
  while (rclcpp::ok() && result == BT::NodeStatus::RUNNING && std::chrono::steady_clock::now() < deadline) {
    rclcpp::spin_some(node);
    result = tree.tickOnce();
    std::this_thread::sleep_for(50ms);
  }
  if (result == BT::NodeStatus::RUNNING) tree.haltTree();
  rclcpp::shutdown();
  std::cout << "mission status: " << (result == BT::NodeStatus::SUCCESS ? "SUCCESS" : "FAILURE") << std::endl;
  return result == BT::NodeStatus::SUCCESS ? 0 : 1;
}
