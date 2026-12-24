#include <string>

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_ros2/plugins.hpp>

// The nodes of a small package that other packages use in the tests.
namespace
{

class FindPlace : public BT::SyncActionNode
{
public:
  FindPlace(const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams &)
  : SyncActionNode(name, config)
  {
  }
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<double>("height"), BT::OutputPort<double>("place")};
  }
  BT::NodeStatus tick() override
  {
    const auto height = getInput<double>("height");
    if (!height) {
      return BT::NodeStatus::FAILURE;
    }
    setOutput("place", *height + 100);
    return BT::NodeStatus::SUCCESS;
  }
};

class IsPlace : public BT::SyncActionNode
{
public:
  IsPlace(const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams &)
  : SyncActionNode(name, config)
  {
  }
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<double>("place"), BT::InputPort<double>("expected")};
  }
  BT::NodeStatus tick() override
  {
    const auto place = getInput<double>("place");
    const auto expected = getInput<double>("expected");
    return place && expected && *place == *expected ? BT::NodeStatus::SUCCESS
                                                    : BT::NodeStatus::FAILURE;
  }
};

}  // namespace

BT_REGISTER_ROS_NODES(factory, params)
{
  factory.registerNodeType<FindPlace>("FindPlace", params);
  factory.registerNodeType<IsPlace>("IsPlace", params);
}
