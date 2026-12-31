#include <behaviortree_ros2/plugins.hpp>
#include <mission_executor/ros_nodes.hpp>
#include <std_msgs/msg/bool.hpp>

namespace
{
// What the program pad_watch says about the front camera.
class FrontCameraWorks : public mission_executor::ConditionNode<std_msgs::msg::Bool>
{
public:
  using ConditionNode::ConditionNode;

  bool check(const std_msgs::msg::Bool & working) override { return working.data; }
};
}  // namespace

BT_REGISTER_ROS_NODES(factory, params)
{
  factory.registerNodeType<FrontCameraWorks>("FrontCameraWorks", params);
}
