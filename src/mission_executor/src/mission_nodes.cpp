#include <atomic>
#include <cstdio>
#include <memory>

#include <behaviortree_cpp/decorator_node.h>
#include <behaviortree_ros2/plugins.hpp>
#include <vision_msgs/msg/detection3_d_array.hpp>

#include "mission_executor/flight_node.hpp"
#include "mission_executor/ros_nodes.hpp"

// Private to this file, so another plugin's class with the same name cannot replace these.
namespace
{

using vision_msgs::msg::Detection3DArray;

// True while the detector sees a target. False at once when it reports nothing.
class TargetVisible : public mission_executor::ConditionNode<Detection3DArray>
{
public:
  using ConditionNode::ConditionNode;
  bool check(const Detection3DArray & message) override { return !message.detections.empty(); }
  std::string failureDetail(bool has_fresh_message) const override
  {
    return has_fresh_message ? name() + ": no target found on " + topicName()
                             : name() + ": no detections arrived on " + topicName();
  }
};

// True once a target was seen, also while this node was not ticked. The memory belongs to the
// node: it begins when the tree is created and ends with the mission. The clock plays no part.
class TargetDetected : public BT::ConditionNode
{
public:
  TargetDetected(
    const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params)
  : ConditionNode(name, config),
    detected_(std::make_shared<std::atomic<bool>>(false)),
    heard_(std::make_shared<std::atomic<bool>>(false)),
    topic_(
      mission_executor::detail::lockNode(params), *this,
      [detected = detected_, heard = heard_](Detection3DArray::ConstSharedPtr message) {
        *heard = true;
        if (!message->detections.empty()) {
          *detected = true;
        }
      })
  {
  }
  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<std::string>("topic_name", "Topic to listen to")};
  }
  BT::NodeStatus tick() override
  {
    if (*detected_) {
      return BT::NodeStatus::SUCCESS;
    }
    const auto detail = *heard_ ? name() + ": no target found on " + topic_.topic()
                                : name() + ": no detections arrived on " + topic_.topic();
    mission_executor::detail::reportFailure(config(), UID(), detail, true);
    return BT::NodeStatus::FAILURE;
  }

private:
  std::shared_ptr<std::atomic<bool>> detected_;
  std::shared_ptr<std::atomic<bool>> heard_;
  mission_executor::detail::TopicInput<Detection3DArray> topic_;
};

// Like the built-in Sleep, but in mission time. Here and in TimeLimit, the comparison is written
// so that not-a-number means that the time is over.
class Wait : public BT::StatefulActionNode
{
public:
  Wait(const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params)
  : StatefulActionNode(name, config),
    timer_(mission_executor::detail::lockNode(params)->get_clock())
  {
  }
  static BT::PortsList providedPorts() { return {BT::InputPort<double>("seconds")}; }
  BT::NodeStatus onStart() override
  {
    seconds_ = getInput<double>("seconds").value();
    timer_.restart();
    return onRunning();
  }
  BT::NodeStatus onRunning() override
  {
    return timer_.seconds() < seconds_ ? BT::NodeStatus::RUNNING : BT::NodeStatus::SUCCESS;
  }
  void onHalted() override {}

private:
  mission_executor::MissionTimer timer_;
  double seconds_{0.0};
};

// Like the built-in Timeout, but in mission time: stops its child and fails when time is up.
// The time comes first: a child that would finish in the first tick after the limit is too late,
// and must not start something new in it.
class TimeLimit : public BT::DecoratorNode
{
public:
  TimeLimit(
    const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params)
  : DecoratorNode(name, config),
    logger_(mission_executor::detail::lockNode(params)->get_logger()),
    timer_(mission_executor::detail::lockNode(params)->get_clock())
  {
  }
  static BT::PortsList providedPorts() { return {BT::InputPort<double>("seconds")}; }
  BT::NodeStatus tick() override
  {
    if (status() == BT::NodeStatus::IDLE) {
      seconds_ = getInput<double>("seconds").value();
      timer_.restart();
    }
    if (!(timer_.seconds() < seconds_)) {
      RCLCPP_WARN(logger_, "%s failed: %g s are over", name().c_str(), seconds_);
      char limit[64];
      std::snprintf(limit, sizeof(limit), "%g", seconds_);
      std::string detail = name() + " timed out after " + limit + " s";
      if (const auto mission = mission_executor::FlightMission::of(config())) {
        const auto soft = mission->softCauseUnder(*child_node_);
        if (!soft.empty()) {
          detail += " (" + soft + ")";
        }
      }
      haltChild();
      mission_executor::detail::reportFailure(config(), UID(), detail, false);
      return BT::NodeStatus::FAILURE;
    }
    const auto child = child_node_->executeTick();
    if (child != BT::NodeStatus::RUNNING) {
      resetChild();
    }
    return child;
  }

private:
  rclcpp::Logger logger_;
  mission_executor::MissionTimer timer_;
  double seconds_{0.0};
};

}  // namespace

BT_REGISTER_ROS_NODES(factory, params)
{
  factory.registerNodeType<TargetVisible>("TargetVisible", params);
  factory.registerNodeType<TargetDetected>("TargetDetected", params);
  factory.registerNodeType<Wait>("Wait", params);
  factory.registerNodeType<TimeLimit>("TimeLimit", params);
}
