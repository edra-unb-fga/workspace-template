#include <cmath>

#include <behaviortree_ros2/plugins.hpp>
#include <mission_executor/ros_nodes.hpp>
#include <nav_msgs/msg/odometry.hpp>

namespace
{
// Only commit to landing from a slow approach. The base class rejects stale odometry.
class ApproachSlow : public mission_executor::ConditionNode<nav_msgs::msg::Odometry>
{
public:
  using ConditionNode::ConditionNode;

  bool check(const nav_msgs::msg::Odometry & odometry) override
  {
    const auto & v = odometry.twist.twist.linear;
    return std::hypot(v.x, v.y, v.z) <= 0.15;  // m/s, independent of body attitude
  }
};
}  // namespace

BT_REGISTER_ROS_NODES(factory, params)
{
  factory.registerNodeType<ApproachSlow>("ApproachSlow", params);
}
