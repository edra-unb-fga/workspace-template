#include <behaviortree_cpp/action_node.h>
#include <behaviortree_ros2/plugins.hpp>

// Keep plugin classes in an anonymous namespace: plugins share one symbol table, so another
// plugin's class with the same name could otherwise run instead of yours.
namespace
{

// Keep synchronous plugins brief. Long work belongs in asynchronous ROS tasks.
class ReportExecution : public BT::SyncActionNode
{
public:
  ReportExecution(
    const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params)
  : SyncActionNode(name, config), node_(params.nh)
  {
  }
  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<std::string>("execution_id"),
      BT::InputPort<std::string>("label"),
    };
  }
  BT::NodeStatus tick() override
  {
    auto id = getInput<std::string>("execution_id");
    auto label = getInput<std::string>("label");
    auto node = node_.lock();
    if (!id || id.value().empty() || !label || label.value().empty() || !node) {
      return BT::NodeStatus::FAILURE;
    }
    RCLCPP_INFO(
      node->get_logger(), "Downstream example execution %s (%s)", id.value().c_str(),
      label.value().c_str());
    return BT::NodeStatus::SUCCESS;
  }

private:
  std::weak_ptr<rclcpp::Node> node_;
};

}  // namespace

BT_REGISTER_ROS_NODES(factory, params)
{
  factory.registerNodeType<ReportExecution>("ReportExecution", params);
}
