#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include <behaviortree_ros2/plugins.hpp>
#include <flight_interfaces/msg/vehicle_state.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <target_interfaces/msg/target_list.hpp>
#include <target_interfaces/srv/mark_target.hpp>

#include "mission_executor/flight_node.hpp"

// The nodes of the target map, see docs/target-map.md.

// Private to this file, so another plugin's class with the same name cannot replace these.
namespace
{

using flight_interfaces::msg::VehicleState;
using mission_executor::FlightMission;
using target_interfaces::msg::Target;
using target_interfaces::msg::TargetList;

constexpr double kMaxAge = 1.0;  // s. An older list, or news of the drone, says nothing
constexpr double kWait = 1.0;    // s. So long a node waits for a list that it can use
constexpr const char * kAdd =
  "Does the scenario have a `target_map:` block? See docs/target-map.md";

std::string seconds(double value)
{
  char text[32];
  std::snprintf(text, sizeof(text), "%.1f s", value);
  return text;
}

/// The newest message of a topic, and how old it is in mission time.
template <class MessageT>
class Newest
{
public:
  Newest(const rclcpp::Node::SharedPtr & node, const std::string & topic)
  : clock_(node->get_clock()),
    inbox_(std::make_shared<Inbox>()),
    group_(node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive))
  {
    rclcpp::SubscriptionOptions options;
    options.callback_group = group_;
    subscription_ = node->create_subscription<MessageT>(
      topic, rclcpp::SensorDataQoS(),
      [inbox = inbox_, clock = clock_](typename MessageT::ConstSharedPtr message) {
        std::lock_guard<std::mutex> lock(inbox->mutex);
        inbox->newest = std::move(message);
        inbox->received = mission_executor::missionTime(*clock);
      },
      options);
  }

  /// Null before the first one. age: in seconds, endless if nobody knows it.
  typename MessageT::ConstSharedPtr get(double & age) const
  {
    std::lock_guard<std::mutex> lock(inbox_->mutex);
    const auto passed = mission_executor::missionTime(*clock_) - inbox_->received;
    age = inbox_->received == 0 || passed < 0 ? std::numeric_limits<double>::infinity()
                                              : static_cast<double>(passed) * 1e-9;
    return inbox_->newest;
  }

private:
  struct Inbox
  {
    std::mutex mutex;
    typename MessageT::ConstSharedPtr newest;
    int64_t received{0};
  };

  rclcpp::Clock::SharedPtr clock_;
  std::shared_ptr<Inbox> inbox_;
  rclcpp::CallbackGroup::SharedPtr group_;
  typename rclcpp::Subscription<MessageT>::SharedPtr subscription_;
};

/// What the nodes share that read the target list: they wait for a list of this mission that has
/// its last mark, and say in words why they fail.
class ListNode : public BT::StatefulActionNode
{
public:
  ListNode(
    const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params)
  : StatefulActionNode(name, config),
    mission_(FlightMission::of(config)),
    logger_(mission_executor::detail::lockNode(params)->get_logger()),
    clock_(mission_executor::detail::lockNode(params)->get_clock()),
    timer_(clock_),
    list_(mission_executor::detail::lockNode(params), topic())
  {
  }

  static BT::PortsList withTopic(BT::PortsList ports)
  {
    ports.insert(BT::InputPort<std::string>("topic_name", "targets", "The target list"));
    return ports;
  }

  BT::NodeStatus onStart() final
  {
    timer_.restart();
    return onRunning();
  }

  BT::NodeStatus onRunning() final
  {
    if (!mission_) {
      throw BT::RuntimeError(name(), ": only a mission has targets");
    }
    double age;
    const auto list = list_.get(age);
    std::string waiting;
    if (!list) {
      waiting = std::string("no target list has arrived. ") + kAdd;
    } else if (list->mission_id != mission_->id) {
      waiting = "the target map has not heard of this mission: does it get flight/state?";
    } else if (list->usable && list->revision < mission_->mark_revision) {
      // Not for a map that is not usable: one that started again has no marks, and says why.
      waiting = "the list does not have the last mark yet";
    } else if (needsFresh() && !(age <= kMaxAge)) {
      waiting = "the target map has sent nothing for more than 1 s. Has it stopped? See its log";
    }
    if (!waiting.empty()) {
      return timer_.seconds() < kWait ? BT::NodeStatus::RUNNING : fail(waiting);
    }
    return decide(*list);
  }

  void onHalted() final {}

protected:
  virtual BT::NodeStatus decide(const TargetList & list) = 0;
  /// False if an old list will do.
  virtual bool needsFresh() { return true; }

  BT::NodeStatus fail(const std::string & reason)
  {
    const auto text = name() + " failed: " + reason;
    RCLCPP_WARN(logger_, "%s", text.c_str());
    mission_->failed(UID(), mission_executor::kNoCode, text);
    return BT::NodeStatus::FAILURE;
  }

  const std::shared_ptr<FlightMission> mission_;
  rclcpp::Logger logger_;
  rclcpp::Clock::SharedPtr clock_;

private:
  std::string topic()
  {
    // Messages count from the start of the mission, so the topic must be known by then.
    const auto topic = getInput<std::string>("topic_name");
    if (!topic || topic->empty()) {
      throw BT::RuntimeError(name(), ": topic_name must be set when the tree is created");
    }
    return *topic;
  }

  mission_executor::MissionTimer timer_;
  Newest<TargetList> list_;
};

class TargetMapUsable : public ListNode
{
public:
  using ListNode::ListNode;
  static BT::PortsList providedPorts() { return withTopic({}); }

  BT::NodeStatus decide(const TargetList & list) override
  {
    return list.usable ? BT::NodeStatus::SUCCESS
                       : fail("the target map is not usable: " + list.reason);
  }
};

class NextTarget : public ListNode
{
public:
  using ListNode::ListNode;
  static BT::PortsList providedPorts()
  {
    return withTopic(
      {BT::OutputPort<int>("target", "The nearest target without a mark"),
       BT::InputPort<std::vector<int>>("leave_out", "Targets to put off, such as \"2;5\"")});
  }

  BT::NodeStatus decide(const TargetList & list) override
  {
    if (!list.usable) {
      return fail("the target map is not usable: " + list.reason);
    }
    std::vector<int> left_out;
    if (config().input_ports.count("leave_out")) {
      const auto given = getInput<std::vector<int>>("leave_out");
      if (!given) {
        return fail("leave_out: " + given.error());
      }
      left_out = *given;
    }
    const auto leftOut = [&](uint32_t id) {
      return std::count(left_out.begin(), left_out.end(), static_cast<int>(id)) != 0;
    };
    for (const auto & target : list.targets) {  // nearest first
      if (
        target.mark == Target::MARK_NONE && !leftOut(target.id) &&
        std::none_of(target.earlier_ids.begin(), target.earlier_ids.end(), leftOut)) {
        setOutput("target", static_cast<int>(target.id));
        return BT::NodeStatus::SUCCESS;
      }
    }
    return fail(
      "no target is left: the list has " + std::to_string(list.targets.size()) +
      ", and each has a mark or is left out");
  }
};

class TargetPlace : public ListNode
{
public:
  TargetPlace(
    const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params)
  : ListNode(name, config, params),
    drone_(mission_executor::detail::lockNode(params), "flight/state")
  {
  }

  static BT::PortsList providedPorts()
  {
    return withTopic(
      {BT::InputPort<int>("target", "The identity of the target"),
       BT::InputPort<bool>(
         "remembered", false, "true: the last known place, which is no permission to land"),
       BT::OutputPort<geometry_msgs::msg::Point>("place", "In the frame mission"),
       BT::OutputPort<double>("x", "The same place, for GoTo"), BT::OutputPort<double>("y", ""),
       BT::OutputPort<double>("z", ""),
       BT::OutputPort<double>("age", "s since the target was last seen")});
  }

private:
  bool needsFresh() override { return !remembered(); }

  bool remembered()
  {
    const auto value = getInput<bool>("remembered");
    if (!value) {
      throw BT::RuntimeError(name(), ": ", value.error());
    }
    return *value;
  }

  BT::NodeStatus decide(const TargetList & list) override
  {
    const auto wanted = getInput<int>("target");
    if (!wanted) {
      return fail(wanted.error());
    }
    const auto found =
      std::find_if(list.targets.begin(), list.targets.end(), [&](const Target & t) {
        return static_cast<int>(t.id) == *wanted ||
               std::count(t.earlier_ids.begin(), t.earlier_ids.end(), *wanted) != 0;
      });
    if (found == list.targets.end()) {
      if (!list.usable) {
        return fail("the target map is not usable: " + list.reason);
      }
      return fail(
        "the list has no target " + std::to_string(*wanted) + " (it has " +
        std::to_string(list.targets.size()) + ")");
    }
    const auto & target = *found;
    const auto since = [&](const builtin_interfaces::msg::Time & stamp) {
      return static_cast<double>(clock_->now().nanoseconds() - rclcpp::Time(stamp).nanoseconds()) *
             1e-9;
    };
    if (!remembered()) {
      const auto refusal = against(list, target, since);
      if (!refusal.empty()) {
        return fail("no landing on target " + std::to_string(*wanted) + " now: " + refusal);
      }
    }
    setOutput("place", target.place);
    setOutput("x", target.place.x);
    setOutput("y", target.place.y);
    setOutput("z", target.place.z);
    setOutput("age", since(target.last_seen));
    return BT::NodeStatus::SUCCESS;
  }

  /// Why a landing may not begin now. The list may be a moment old, so the age of the sighting and
  /// the newest news of the drone count.
  template <class Since>
  std::string against(const TargetList & list, const Target & target, const Since & since)
  {
    if (!list.usable) {
      return "the target map is not usable: " + list.reason;
    }
    if (!target.may_land) {
      return target.reason;
    }
    if (since(target.may_land_until) > 0) {
      return "it was last seen " + seconds(since(target.last_seen)) +
             " ago: hover above it and watch it again";
    }
    double age;
    const auto drone = drone_.get(age);
    if (!drone || !(age <= kMaxAge)) {
      return "nothing heard from the drone (flight/state) for more than 1 s";
    }
    if (drone->mission_id != mission_->id || drone->mission_ending) {
      return "the mission is over";
    }
    if (
      drone->phase != VehicleState::PHASE_MOVING && drone->phase != VehicleState::PHASE_HOLDING &&
      drone->phase != VehicleState::PHASE_HOVERING) {
      return "the drone is not flying, or is landing already";
    }
    if (!drone->position_valid || drone->dead_reckoning) {
      return "the drone does not know its position well enough now";
    }
    if (drone->estimate_epoch != list.estimate_epoch) {
      return "the position has jumped: watch the target again";
    }
    return "";
  }

  Newest<VehicleState> drone_;
};

class MarkTarget : public mission_executor::ServiceNode<target_interfaces::srv::MarkTarget>
{
public:
  MarkTarget(
    const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params)
  : ServiceNode(name, config, params), mission_(FlightMission::of(config))
  {
  }

  static BT::PortsList providedPorts()
  {
    return providedBasicPorts(
      {BT::InputPort<std::string>("service_name", "targets/mark", "Name of the server"),
       BT::InputPort<int>("target", "The identity of the target"),
       BT::InputPort<std::string>("mark", "visited, skipped, or none to take a skip back")});
  }

  bool setRequest(Request & request) override
  {
    if (!mission_) {
      throw BT::RuntimeError(name(), ": only a mission has targets");
    }
    std::string mark;
    if (!read<int>("target", request.id) || !read<std::string>("mark", mark)) {
      return false;
    }
    if (mark == "visited") {
      request.mark = Target::MARK_VISITED;
    } else if (mark == "skipped") {
      request.mark = Target::MARK_SKIPPED;
    } else if (mark == "none") {
      request.mark = Target::MARK_NONE;
    } else {
      RCLCPP_ERROR(
        logger_, "%s: mark is visited, skipped or none, not \"%s\"", name().c_str(), mark.c_str());
      return false;
    }
    request.mission_id = mission_->id;
    return true;
  }

  BT::NodeStatus onResponse(const Response & reply) override
  {
    if (!reply.accepted) {
      return BT::NodeStatus::FAILURE;
    }
    // Whoever asks for a target next waits for a list that has this mark.
    mission_->mark_revision = std::max(mission_->mark_revision, reply.revision);
    return BT::NodeStatus::SUCCESS;
  }

  BT::NodeStatus onFailure(mission_executor::Failure failure) override
  {
    if (failure == mission_executor::Failure::kNoServer) {
      RCLCPP_WARN(logger_, "%s: the target map is not running. %s", name().c_str(), kAdd);
    }
    return BT::NodeStatus::FAILURE;
  }

private:
  void onFailed(const std::string & reason) override
  {
    if (mission_) {
      mission_->failed(UID(), mission_executor::kNoCode, reason);
    }
  }

  const std::shared_ptr<FlightMission> mission_;
};

}  // namespace

BT_REGISTER_ROS_NODES(factory, params)
{
  factory.registerNodeType<TargetMapUsable>("TargetMapUsable", params);
  factory.registerNodeType<NextTarget>("NextTarget", params);
  factory.registerNodeType<TargetPlace>("TargetPlace", params);
  factory.registerNodeType<MarkTarget>("MarkTarget", params);
}
