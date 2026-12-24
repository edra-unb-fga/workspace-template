#include <behaviortree_ros2/plugins.hpp>
#include <flight_interfaces/action/takeoff.hpp>
#include <flight_interfaces/action/go_to.hpp>
#include <flight_interfaces/action/land.hpp>
#include <flight_interfaces/srv/begin_execution.hpp>

#include "mission_executor/ros_nodes.hpp"

// Private to this file, so another plugin's class with the same name cannot replace these.
namespace
{

template <class Action>
class FlightAction : public mission_executor::ActionNode<Action>
{
public:
  using mission_executor::ActionNode<Action>::ActionNode;

protected:
  using Goal = typename Action::Goal;
  bool context(Goal & goal)
  {
    return this->template read<std::string>("execution_id", goal.execution_id) &&
           this->template read<double>("timeout_s", goal.timeout_s);
  }
  BT::NodeStatus onResult(const typename Action::Result & result) override
  {
    return result.success ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }
};
class TakeoffNode : public FlightAction<flight_interfaces::action::Takeoff>
{
public:
  using FlightAction::FlightAction;
  static BT::PortsList providedPorts()
  {
    return providedBasicPorts(
      {BT::InputPort<std::string>("execution_id"), BT::InputPort<double>("altitude_m"),
       BT::InputPort<double>("timeout_s")});
  }
  bool setGoal(Goal & goal) override
  {
    return context(goal) && read<double>("altitude_m", goal.altitude_m);
  }
};
class GoToNode : public FlightAction<flight_interfaces::action::GoTo>
{
public:
  using FlightAction::FlightAction;
  static BT::PortsList providedPorts()
  {
    return providedBasicPorts(
      {BT::InputPort<std::string>("execution_id"), BT::InputPort<double>("x"),
       BT::InputPort<double>("y"), BT::InputPort<double>("z"), BT::InputPort<double>("tolerance_m"),
       BT::InputPort<double>("hold_s"), BT::InputPort<double>("timeout_s")});
  }
  bool setGoal(Goal & goal) override
  {
    return context(goal) && read<double>("x", goal.position_enu_m.x) &&
           read<double>("y", goal.position_enu_m.y) && read<double>("z", goal.position_enu_m.z) &&
           read<double>("tolerance_m", goal.tolerance_m) && read<double>("hold_s", goal.hold_s);
  }
};
class LandNode : public FlightAction<flight_interfaces::action::Land>
{
public:
  using FlightAction::FlightAction;
  static BT::PortsList providedPorts()
  {
    return providedBasicPorts(
      {BT::InputPort<std::string>("execution_id"), BT::InputPort<double>("timeout_s")});
  }
  bool setGoal(Goal & goal) override { return context(goal); }
};
class BeginNode : public mission_executor::ServiceNode<flight_interfaces::srv::BeginExecution>
{
public:
  using ServiceNode::ServiceNode;
  static BT::PortsList providedPorts()
  {
    return providedBasicPorts({BT::InputPort<std::string>("execution_id")});
  }
  bool setRequest(Request & request) override
  {
    return read<std::string>("execution_id", request.execution_id);
  }
  BT::NodeStatus onResponse(const Response & reply) override
  {
    return reply.accepted ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }
};

}  // namespace

BT_REGISTER_ROS_NODES(factory, params)
{
  factory.registerNodeType<TakeoffNode>("Takeoff", params);
  factory.registerNodeType<GoToNode>("GoTo", params);
  factory.registerNodeType<LandNode>("Land", params);
  factory.registerNodeType<BeginNode>("BeginExecution", params);
}
