#include <behaviortree_ros2/bt_action_node.hpp>
#include <behaviortree_ros2/bt_service_node.hpp>
#include <behaviortree_ros2/plugins.hpp>
#include <flight_interfaces/action/takeoff.hpp>
#include <flight_interfaces/action/go_to.hpp>
#include <flight_interfaces/action/land.hpp>
#include <flight_interfaces/srv/begin_execution.hpp>

// Private to this file, so another plugin's class with the same name cannot replace these.
namespace
{

template <class Action>
class FlightAction : public BT::RosActionNode<Action>
{
public:
  using Base = BT::RosActionNode<Action>;
  using Base::Base;
  BT::NodeStatus onResultReceived(const typename Base::WrappedResult & result) override
  {
    return result.result && result.result->success ? BT::NodeStatus::SUCCESS
                                                   : BT::NodeStatus::FAILURE;
  }
  bool context(typename Action::Goal & goal)
  {
    auto id = this->template getInput<std::string>("execution_id");
    auto timeout = this->template getInput<double>("timeout_s");
    if (!id || !timeout) {
      return false;
    }
    goal.execution_id = id.value();
    goal.timeout_s = timeout.value();
    return true;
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
    auto altitude = getInput<double>("altitude_m");
    if (!context(goal) || !altitude) {
      return false;
    }
    goal.altitude_m = altitude.value();
    return true;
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
    auto x = getInput<double>("x"), y = getInput<double>("y"), z = getInput<double>("z"),
         tol = getInput<double>("tolerance_m"), hold = getInput<double>("hold_s");
    if (!context(goal) || !x || !y || !z || !tol || !hold) {
      return false;
    }
    goal.position_enu_m.x = x.value();
    goal.position_enu_m.y = y.value();
    goal.position_enu_m.z = z.value();
    goal.tolerance_m = tol.value();
    goal.hold_s = hold.value();
    return true;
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
class BeginNode : public BT::RosServiceNode<flight_interfaces::srv::BeginExecution>
{
public:
  using RosServiceNode::RosServiceNode;
  static BT::PortsList providedPorts()
  {
    return providedBasicPorts({BT::InputPort<std::string>("execution_id")});
  }
  bool setRequest(Request::SharedPtr & req) override
  {
    auto id = getInput<std::string>("execution_id");
    if (!id) {
      return false;
    }
    req->execution_id = id.value();
    return true;
  }
  BT::NodeStatus onResponseReceived(const Response::SharedPtr & reply) override
  {
    return reply->accepted ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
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
