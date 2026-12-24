#include <behaviortree_cpp/action_node.h>
#include <behaviortree_ros2/plugins.hpp>
#include <flight_interfaces_next/msg/vehicle_state.hpp>
#include <mission_executor/ros_nodes.hpp>

// Keep plugin classes in an anonymous namespace: plugins share one symbol table, so another
// plugin's class with the same name could otherwise run instead of yours.
namespace
{

// Keep synchronous plugins brief. Long work belongs in a mission_executor::ActionNode.
class ReportExecution : public BT::SyncActionNode
{
public:
  ReportExecution(
    const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params)
  : SyncActionNode(name, config), node_(params.nh)
  {
  }
  static BT::PortsList providedPorts() { return {BT::InputPort<std::string>("label")}; }
  BT::NodeStatus tick() override
  {
    auto label = getInput<std::string>("label");
    auto node = node_.lock();
    if (!label || label.value().empty() || !node) {
      return BT::NodeStatus::FAILURE;
    }
    RCLCPP_INFO(node->get_logger(), "Downstream example (%s)", label.value().c_str());
    return BT::NodeStatus::SUCCESS;
  }

private:
  std::weak_ptr<rclcpp::Node> node_;
};

// True while the drone is off the ground and this mission flies it, as far as fresh states say.
class Airborne : public mission_executor::ConditionNode<flight_interfaces_next::msg::VehicleState>
{
public:
  using ConditionNode::ConditionNode;
  bool check(const flight_interfaces_next::msg::VehicleState & state) override
  {
    // The adapter knows only when the drone is down for certain. Armed on the ground counts as flying.
    return state.armed && state.ground == state.GROUND_UNKNOWN &&
           state.phase != state.PHASE_HANDED_OVER;
  }
};

}  // namespace

BT_REGISTER_ROS_NODES(factory, params)
{
  factory.registerNodeType<ReportExecution>("ReportExecution", params);
  factory.registerNodeType<Airborne>("Airborne", params);
}
