#include <algorithm>
#include <initializer_list>
#include <map>

#include <behaviortree_ros2/plugins.hpp>
#include <flight_interfaces/action/go_to.hpp>
#include <flight_interfaces/action/hold.hpp>
#include <flight_interfaces/action/land.hpp>
#include <flight_interfaces/action/takeoff.hpp>
#include <flight_interfaces/srv/begin_mission.hpp>

#include "mission_executor/flight_node.hpp"

// A port has the name of its message field. An optional number is 0 when the tree leaves it out,
// and 0 means that the adapter's own rule holds. No default is repeated here.

// Private to this file, so another plugin's class with the same name cannot replace these.
namespace
{

using mission_executor::FlightCode;
using mission_executor::FlightNode;

// The port with the adapter's own name for the server. A tree can still give another one.
BT::PortsList server(const char * port, const char * name, BT::PortsList ports = {})
{
  ports.insert(BT::InputPort<std::string>(port, name, "Name of the server"));
  return ports;
}

BT::PortsList numbers(BT::PortsList ports, std::initializer_list<const char *> optional)
{
  for (const auto * name : optional) {
    ports.insert(BT::InputPort<double>(name, 0.0, "0 = the flight adapter's own rule"));
  }
  return ports;
}

class BeginMissionNode : public mission_executor::CodeNode<
                           mission_executor::ServiceNode<flight_interfaces::srv::BeginMission>>
{
  using Begin = mission_executor::FlightMission::Begin;

public:
  using CodeNode::CodeNode;
  static BT::PortsList providedPorts()
  {
    return providedBasicPorts(numbers(
      server(
        "service_name", "flight/begin_mission",
        {BT::InputPort<double>("min_height", "Together with max_height. Without: the vehicle's"),
         BT::InputPort<double>("max_height", "Together with min_height. Without: the vehicle's")}),
      {"max_horizontal_speed", "max_climb_speed", "max_descent_speed", "max_yaw_rate",
       "max_radius"}));
  }
  bool setRequest(Request & request) override
  {
    auto & limits = request.limits;
    const auto & given = config().input_ports;
    limits.set_heights = given.count("min_height") || given.count("max_height");
    if (
      !read<double>("max_horizontal_speed", limits.max_horizontal_speed) ||
      !read<double>("max_climb_speed", limits.max_climb_speed) ||
      !read<double>("max_descent_speed", limits.max_descent_speed) ||
      !read<double>("max_yaw_rate", limits.max_yaw_rate) ||
      !read<double>("max_radius", limits.max_radius) ||
      (limits.set_heights && (!read<double>("min_height", limits.min_height) ||
                              !read<double>("max_height", limits.max_height)))) {
      return false;
    }
    request.mission_id = mission().id;
    auto & begin = mission().begin;
    if (begin == Begin::kSent) {
      begin = Begin::kUnsure;
    } else if (begin == Begin::kNotSent || begin == Begin::kRefused) {
      begin = Begin::kSent;
    }
    return true;
  }
  BT::NodeStatus onResponse(const Response & reply) override
  {
    answered(reply.code);
    if (reply.accepted) {
      mission().begin = Begin::kAccepted;
      const auto & limits = reply.limits;
      mission().min_height = limits.min_height;
      const auto lower = [](double & kept, double limit) {
        kept = limit > 0 ? std::min(kept, limit) : kept;  // 0: the server did not say
      };
      lower(mission().max_height, limits.max_height);
      lower(mission().max_horizontal_speed, limits.max_horizontal_speed);
      lower(mission().max_vertical_speed, limits.max_climb_speed);
      lower(mission().max_vertical_speed, limits.max_descent_speed);
    } else if (mission().begin == Begin::kSent) {
      mission().begin = Begin::kRefused;
    }
    return reply.accepted ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }
};

class TakeoffNode : public FlightNode<flight_interfaces::action::Takeoff>
{
public:
  using FlightNode::FlightNode;
  static BT::PortsList providedPorts()
  {
    return providedBasicPorts(numbers(
      server("action_name", "flight/takeoff", {BT::InputPort<double>("height")}),
      {"max_climb_speed", "timeout"}));
  }
  bool setGoal(Goal & goal) override
  {
    return read<double>("height", goal.height) &&
           read<double>("max_climb_speed", goal.max_climb_speed) &&
           read<double>("timeout", goal.timeout);
  }
};

/// Near the ground the adapter refuses a goal to the side. Then this node climbs straight up first and
/// sends the goal once more, so no tree has to think of it. Only the adapter knows whether it may
/// fly, so the climb is an ordinary goal: on the ground or after a takeover it refuses that as well.
class GoToNode : public FlightNode<flight_interfaces::action::GoTo>
{
  /// m above the start, by PX4's height: the vehicles' low_height, and the climb. It ends above 1 m.
  static constexpr double kLow = 1.0, kClear = 1.4, kClimbTolerance = 0.2;

public:
  using FlightNode::FlightNode;
  static BT::PortsList providedPorts()
  {
    return providedBasicPorts(numbers(
      server(
        "action_name", "flight/go_to",
        {BT::InputPort<double>("x"), BT::InputPort<double>("y"), BT::InputPort<double>("z"),
         BT::InputPort<std::string>("frame", "mission, takeoff or body_level"),
         BT::InputPort<std::string>("heading_mode", "keep", "keep, angle, face_point or face_path"),
         BT::InputPort<double>("heading", "rad, for the mode angle"),
         BT::InputPort<double>("face_x", "for the mode face_point"),
         BT::InputPort<double>("face_y", "for the mode face_point"),
         BT::InputPort<std::string>("face_frame", "for the mode face_point")}),
      {"max_horizontal_speed", "max_vertical_speed", "max_yaw_rate", "tolerance", "settle_time",
       "timeout"}));
  }
  bool setGoal(Goal & goal) override
  {
    auto & to = goal.target.point;
    // Every frame may have a stamp, and body_level needs one.
    goal.target.header.stamp = goal.face_point.header.stamp = now();
    if (step_ == Step::kClimb) {
      goal.target.header.frame_id = "mission";
      to = climb_;
      goal.tolerance = kClimbTolerance;
      return read<double>("max_vertical_speed", goal.max_vertical_speed);
    }
    if (!(read<double>("x", to.x) && read<double>("y", to.y) && read<double>("z", to.z) &&
          read<std::string>("frame", goal.target.header.frame_id) && setHeading(goal) &&
          read<double>("max_horizontal_speed", goal.max_horizontal_speed) &&
          read<double>("max_vertical_speed", goal.max_vertical_speed) &&
          read<double>("max_yaw_rate", goal.max_yaw_rate) &&
          read<double>("tolerance", goal.tolerance) &&
          read<double>("settle_time", goal.settle_time) && read<double>("timeout", goal.timeout))) {
      return false;
    }
    from_drone_ = goal.target.header.frame_id == "body_level";
    if (from_drone_) {
      to.z -= climbed_;  // the height it meant before the climb
    }
    height_ = to.z;
    return true;
  }

protected:
  void onBegin() override
  {
    step_ = Step::kGoal;
    climbed_ = 0;
  }
  bool goesOn(const Result & result) override
  {
    const auto & here = result.final_pose.pose.position;  // NaN if the adapter does not know it
    switch (step_) {
      case Step::kGoal:
        if (!climbHelps(result)) {
          return false;
        }
        RCLCPP_WARN(
          logger_, "%s: climbs to %.1f m first, because the goal was refused: %s", name().c_str(),
          climb_.z, result.message.c_str());
        start_ = here.z;
        step_ = Step::kClimb;
        return true;
      case Step::kClimb:
        if (result.code != FlightCode::OK) {
          return false;
        }
        climbed_ = here.z - start_;
        step_ = Step::kLast;
        return true;
      default:
        return false;
    }
  }

private:
  enum class Step { kGoal, kClimb, kLast };

  Step step_{Step::kGoal};
  geometry_msgs::msg::Point climb_;
  bool from_drone_{false};  // the goal is in body_level
  double height_{0}, start_{0}, climbed_{0};

  /// The goal was refused, the drone is low, the goal is not, and there is room above.
  bool climbHelps(const Result & result)
  {
    const auto & pose = result.final_pose;
    const auto & here = pose.pose.position;
    const double end = height_ + (from_drone_ ? here.z : 0);
    climb_ = here;
    climb_.z = std::min(std::max(kClear, mission().min_height.value_or(0)), mission().max_height);
    return result.code == FlightCode::OUTSIDE_LIMITS && pose.header.frame_id == "mission" &&
           here.z < kLow && end >= kLow && climb_.z >= kLow + kClimbTolerance;
  }

  bool setHeading(Goal & goal)
  {
    static const std::map<std::string, uint8_t> modes = {
      {"keep", Goal::HEADING_KEEP},
      {"angle", Goal::HEADING_ANGLE},
      {"face_point", Goal::HEADING_FACE_POINT},
      {"face_path", Goal::HEADING_FACE_PATH}};
    std::string mode;
    if (!read<std::string>("heading_mode", mode)) {
      return false;
    }
    const auto found = modes.find(mode);
    if (found == modes.end()) {
      RCLCPP_ERROR(logger_, "%s: unknown heading_mode '%s'", name().c_str(), mode.c_str());
      return false;
    }
    goal.heading_mode = found->second;
    // A heading without its mode would be ignored, and the drone would face another way.
    for (const auto & [port, its_mode] : std::initializer_list<std::pair<const char *, uint8_t>>{
           {"heading", Goal::HEADING_ANGLE},
           {"face_x", Goal::HEADING_FACE_POINT},
           {"face_y", Goal::HEADING_FACE_POINT},
           {"face_frame", Goal::HEADING_FACE_POINT}}) {
      if (config().input_ports.count(port) && goal.heading_mode != its_mode) {
        RCLCPP_ERROR(
          logger_, "%s: heading_mode '%s' does not use %s", name().c_str(), mode.c_str(), port);
        return false;
      }
    }
    switch (goal.heading_mode) {
      case Goal::HEADING_ANGLE:
        return read<double>("heading", goal.heading);
      case Goal::HEADING_FACE_POINT:
        return read<double>("face_x", goal.face_point.point.x) &&
               read<double>("face_y", goal.face_point.point.y) &&
               read<std::string>("face_frame", goal.face_point.header.frame_id);
      default:
        return true;
    }
  }
};

class HoldNode : public FlightNode<flight_interfaces::action::Hold>
{
public:
  using FlightNode::FlightNode;
  static BT::PortsList providedPorts()
  {
    // Exactly one of the two. The adapter refuses neither and both.
    return providedBasicPorts(server(
      "action_name", "flight/hold",
      {BT::InputPort<double>("duration", 0.0, "s"),
       BT::InputPort<bool>("until_replaced", false, "Hold without a time limit")}));
  }
  bool setGoal(Goal & goal) override
  {
    return read<double>("duration", goal.duration) &&
           read<bool>("until_replaced", goal.until_replaced);
  }
};

class LandNode : public FlightNode<flight_interfaces::action::Land>
{
public:
  using FlightNode::FlightNode;
  static BT::PortsList providedPorts()
  {
    return providedBasicPorts(server("action_name", "flight/land"));
  }
  bool setGoal(Goal &) override { return true; }
};

}  // namespace

BT_REGISTER_ROS_NODES(factory, params)
{
  factory.registerNodeType<BeginMissionNode>("BeginMission", params);
  factory.registerNodeType<TakeoffNode>("Takeoff", params);
  factory.registerNodeType<GoToNode>("GoTo", params);
  factory.registerNodeType<HoldNode>("Hold", params);
  factory.registerNodeType<LandNode>("Land", params);
}
