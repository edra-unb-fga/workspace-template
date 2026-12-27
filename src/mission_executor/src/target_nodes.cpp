#include <algorithm>
#include <chrono>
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
#include <tf2/buffer_core.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include "mission_executor/flight_node.hpp"
#include "search_settings.hpp"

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
constexpr double kAhead = 0.25;  // s. A time further after this clock's is a wrong clock
constexpr const char * kAdd =
  "Does the scenario have a `target_map:` block? See docs/target-map.md";

std::string seconds(double value)
{
  char text[32];
  std::snprintf(text, sizeof(text), "%.1f s", value);
  return text;
}

/// One moment on two clocks. The node's own one can be set back, the steady one cannot.
struct Moment
{
  std::chrono::steady_clock::time_point steady;
  int64_t ros{0};  // ns
};

/// Whether a message says by itself that what was known before is no proof any more.
bool unsure(const VehicleState & state) { return !state.position_valid || state.dead_reckoning; }
bool unsure(const TargetList &) { return false; }

/// The newest message of a topic, how old it is in mission time, and when bad news last came.
template <class MessageT>
class Newest
{
public:
  /// topic: its name, or the tree node whose port topic_name has it.
  template <class TopicT>
  Newest(const rclcpp::Node::SharedPtr & node, const TopicT & topic)
  : clock_(node->get_clock()),
    inbox_(std::make_shared<Inbox>()),
    input_(
      node, topic, [inbox = inbox_, clock = clock_](typename MessageT::ConstSharedPtr message) {
        std::lock_guard<std::mutex> lock(inbox->mutex);
        const auto now = clock->now().nanoseconds();
        const auto stamp = rclcpp::Time(message->header.stamp).nanoseconds();  // 0: it has none
        // A clock that went back, this one or the sender's, a time still to come, or a lost position.
        const bool bad = now < inbox->now || (stamp != 0 && stamp < inbox->stamp) ||
                         static_cast<double>(stamp - now) * 1e-9 > kAhead || unsure(*message);
        inbox->came = std::chrono::steady_clock::now();
        if (bad || inbox->bad) {  // the first good one after bad news is the recovery
          inbox->lost = {inbox->came, now};
        }
        inbox->bad = bad;
        inbox->now = now;
        inbox->stamp = stamp != 0 ? stamp : inbox->stamp;
        inbox->newest = std::move(message);
        inbox->received = mission_executor::missionTime(*clock);
      })
  {
  }

  /// Null before the first one. age: in seconds, endless if nobody knows it. came: when it
  /// did. lost: when bad news last came.
  typename MessageT::ConstSharedPtr get(
    double & age, std::chrono::steady_clock::time_point & came, Moment & lost) const
  {
    std::lock_guard<std::mutex> lock(inbox_->mutex);
    came = inbox_->came;
    lost = inbox_->lost;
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
    int64_t now{0}, stamp{0};  // this clock and the sender's, at the newest message
    std::chrono::steady_clock::time_point came;
    Moment lost;
    bool bad{false};
  };

  rclcpp::Clock::SharedPtr clock_;
  std::shared_ptr<Inbox> inbox_;
  mission_executor::detail::TopicInput<MessageT> input_;
};

std::string waitingForList(
  const TargetList::ConstSharedPtr & list, const FlightMission & mission, const rclcpp::Time & now,
  double age, bool fresh)
{
  std::string waiting;
  if (!list) {
    waiting = std::string("no target list has arrived. ") + kAdd;
  } else {
    const bool another = list->mission_id != mission.id;
    // Not for a map that is not usable: one that started again has no marks, and says why.
    const bool unmarked = list->usable && list->revision < mission.mark_revision;
    // The list's own time counts too: an old one stays old when it arrives late.
    const double old = (now - rclcpp::Time(list->header.stamp)).seconds();
    // A map that stopped is named as that, whatever its last list lacks.
    if ((fresh || another || unmarked) && !(age <= kMaxAge && old <= kMaxAge)) {
      waiting = "the target map has sent nothing for more than 1 s. Has it stopped? See its log";
    } else if (fresh && old < -kAhead) {
      waiting = "the list is stamped after this moment: a clock was set back, or two clocks differ";
    } else if (another) {
      waiting = "the target map has not heard of this mission: does it get flight/state?";
    } else if (unmarked) {
      waiting = "the list does not have the last mark yet";
    }
  }
  return waiting;
}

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
    list_(mission_executor::detail::lockNode(params), static_cast<const BT::TreeNode &>(*this))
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
    const auto list = list_.get(age, came_, lost_);
    const auto waiting = waitingForList(list, *mission_, clock_->now(), age, needsFresh());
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
  std::chrono::steady_clock::time_point came_;  // of the list
  Moment lost_;

private:
  mission_executor::MissionTimer timer_;
  Newest<TargetList> list_;
};

// Give the existing GoTo one endpoint at a time. A timed Hold takes over the braking
// after cancellation, so the next part of the mission cannot interrupt it.
class SearchArea : public BT::ControlNode
{
public:
  SearchArea(
    const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params)
  : ControlNode(name, config),
    mission_(FlightMission::of(config)),
    logger_(mission_executor::detail::lockNode(params)->get_logger()),
    clock_(mission_executor::detail::lockNode(params)->get_clock()),
    timer_(clock_),
    begun_(clock_),
    list_(mission_executor::detail::lockNode(params), static_cast<const BT::TreeNode &>(*this)),
    tf_(
      mission_executor::detail::lockNode(params), "/tf",
      [buffer = buffer_](tf2_msgs::msg::TFMessage::ConstSharedPtr msg) {
        for (const auto & t : msg->transforms) {
          buffer->setTransform(t, "flight");
        }
      })
  {
  }

  static BT::PortsList providedPorts()
  {
    return ListNode::withTopic(
      {BT::InputPort<double>("min_x"), BT::InputPort<double>("max_x"),
       BT::InputPort<double>("min_y"), BT::InputPort<double>("max_y"),
       BT::InputPort<double>("spacing", "Distance between lanes in metres"),
       BT::InputPort<std::string>("along", "longer", "longer, x or y"),
       BT::InputPort<bool>("stop_early", false, "Stop when enough targets are known"),
       BT::InputPort<double>("target_count", 1.0, "How many unmarked targets are enough"),
       BT::OutputPort<double>("x", "East of the mission origin in metres"),
       BT::OutputPort<double>("y", "North of the mission origin in metres"),
       BT::OutputPort<bool>("stopped_early"), BT::OutputPort<int>("count")});
  }

  BT::NodeStatus tick() override
  {
    using BT::NodeStatus;
    if (!mission_) {
      throw BT::RuntimeError(name(), ": only a mission has targets");
    }
    if (status() == NodeStatus::IDLE) {
      settings_ = mission_executor::SearchSettings::read(*this);
      leg_ = 0;
      braking_ = false;
      timer_.restart();
      begun_.restart();
      setStatus(NodeStatus::RUNNING);
    }
    double age;
    std::chrono::steady_clock::time_point came;
    Moment lost;
    const auto list = list_.get(age, came, lost);
    const auto waiting = waitingForList(list, *mission_, clock_->now(), age, true);
    if (waiting.empty()) {
      if (!list->usable) {
        return fail("the target map is not usable: " + list->reason);
      }
      timer_.restart();
      count_ = std::count_if(list->targets.begin(), list->targets.end(), [](const Target & t) {
        return t.mark == Target::MARK_NONE;
      });
    } else if (timer_.seconds() >= kWait) {
      return fail(waiting);  // A shorter silence stops no leg, but the next one waits for a list.
    } else {
      begun_.restart();
    }
    const bool enough =
      waiting.empty() && settings_.stop_after > 0 && count_ >= settings_.stop_after;
    auto & go = *children_nodes_.at(0);
    // Read an answer already received before deciding to cancel a running leg.
    if (go.status() == NodeStatus::RUNNING) {
      const auto result = go.executeTick();
      if (result == NodeStatus::SUCCESS) {
        resetChildren();
        ++leg_;
      } else if (result == NodeStatus::RUNNING) {
        if (!enough) {
          return result;
        }
        haltChild(0);
        braking_ = true;
      } else {
        resetChildren();
        return result;
      }
    }
    if (braking_) {
      const auto result = children_nodes_.at(1)->executeTick();
      if (result != NodeStatus::RUNNING) {
        resetChildren();
      }
      return result == NodeStatus::SUCCESS ? done(true) : result;
    }
    if (!waiting.empty()) {
      return NodeStatus::RUNNING;
    }
    if (leg_ > 0 && finished()) {
      return done(false);
    }
    if (enough) {
      return done(true);
    }
    if (leg_ == 0 && !startCorner()) {
      return begun_.seconds() < kWait ? NodeStatus::RUNNING
                                      : fail("no recent mission to base_link transform");
    }
    const auto along = (leg_ % 4 == 0 || leg_ % 4 == 3) ? start_ : end_;
    const auto across = first_ + std::copysign(settings_.spacing * (leg_ / 2), last_ - first_);
    setOutput("x", settings_.along_x ? along : across);
    setOutput("y", settings_.along_x ? across : along);
    const auto result = go.executeTick();
    if (result == NodeStatus::FAILURE) {
      resetChildren();
    }
    return result;
  }

private:
  bool startCorner()
  {
    try {
      const auto pose = buffer_->lookupTransform("mission", "base_link", tf2::TimePointZero);
      const double age = (clock_->now() - rclcpp::Time(pose.header.stamp)).seconds();
      if (age > kMaxAge || age < -kAhead) {
        return false;
      }
      const auto & p = pose.transform.translation;
      start_ = settings_.min_x;
      end_ = settings_.max_x;
      first_ = settings_.min_y;
      last_ = settings_.max_y;
      if (std::abs(p.x - end_) < std::abs(p.x - start_)) {
        std::swap(start_, end_);
      }
      if (std::abs(p.y - last_) < std::abs(p.y - first_)) {
        std::swap(first_, last_);
      }
      if (!settings_.along_x) {
        std::swap(start_, first_);
        std::swap(end_, last_);
      }
      return true;
    } catch (const tf2::TransformException &) {
      return false;
    }
  }

  bool finished() const { return settings_.spacing * (leg_ / 2) > std::abs(last_ - first_) + 1e-6; }

  BT::NodeStatus done(bool early)
  {
    setOutput("stopped_early", early);
    setOutput("count", count_);
    RCLCPP_INFO(
      logger_, "%s: %s, %d unmarked targets", name().c_str(),
      early ? "stopped early" : "area flown", count_);
    return BT::NodeStatus::SUCCESS;
  }

  BT::NodeStatus fail(const std::string & reason)
  {
    resetChildren();
    const auto text = name() + " failed: " + reason;
    RCLCPP_WARN(logger_, "%s", text.c_str());
    mission_->failed(UID(), mission_executor::kNoCode, text);
    return BT::NodeStatus::FAILURE;
  }

  const std::shared_ptr<FlightMission> mission_;
  rclcpp::Logger logger_;
  rclcpp::Clock::SharedPtr clock_;
  mission_executor::MissionTimer timer_;  // since the last list that could be used
  mission_executor::MissionTimer begun_;  // how long the drone's place may still be missing
  Newest<TargetList> list_;
  std::shared_ptr<tf2::BufferCore> buffer_ = std::make_shared<tf2::BufferCore>();
  mission_executor::detail::TopicInput<tf2_msgs::msg::TFMessage> tf_;
  mission_executor::SearchSettings settings_{};
  size_t leg_{0};
  int count_{0};
  bool braking_{false};
  double start_{0}, end_{0}, first_{0}, last_{0};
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
    if (!target.may_land) {  // whatever the text says: an empty answer of this function means yes
      return target.reason.empty() ? "the map does not allow it" : target.reason;
    }
    if (since(target.last_seen) < -kAhead) {
      return "it was seen after this moment: a clock was set back, or two clocks differ";
    }
    if (since(target.may_land_until) > 0) {
      return "the map's yes has run out, it was last seen " + seconds(since(target.last_seen)) +
             " ago: hover above it and watch it again";
    }
    double age;
    std::chrono::steady_clock::time_point came;
    Moment lost;
    const auto drone = drone_.get(age, came, lost);
    if (!drone || !(age <= kMaxAge && since(drone->header.stamp) <= kMaxAge)) {
      return "nothing heard from the drone (flight/state) for more than 1 s";
    }
    if (since(drone->header.stamp) < -kAhead) {
      return "flight/state is stamped after this moment: a clock was wrong, or two clocks differ";
    }
    if (drone->mission_id != mission_->id || drone->mission_ending) {
      return "the mission is over";
    }
    if (
      drone->phase != VehicleState::PHASE_MOVING && drone->phase != VehicleState::PHASE_HOLDING &&
      drone->phase != VehicleState::PHASE_HOVERING) {
      return "the drone is not flying, or is landing already";
    }
    if (unsure(*drone)) {
      return "the drone does not know its position well enough now";
    }
    if (drone->estimate_epoch != list.estimate_epoch) {
      return "the position has jumped: watch the target again";
    }
    // The map takes its yes back when it hears of such a thing, so only a list counts
    // that was made and came after it: one can be late, and this node's clock can be set back.
    const auto made = rclcpp::Time(list.header.stamp).nanoseconds();
    const auto after = std::min(
      std::chrono::duration<double>(came_ - std::max(lost_.steady, lost.steady)).count(),
      static_cast<double>(made - std::max(lost_.ros, lost.ros)) * 1e-9);
    if (after < kAhead) {
      return "the position was lost, or a clock was wrong, a moment ago: wait for the target map";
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
  factory.registerNodeType<SearchArea>("SearchArea", params);
  factory.registerNodeType<TargetMapUsable>("TargetMapUsable", params);
  factory.registerNodeType<NextTarget>("NextTarget", params);
  factory.registerNodeType<TargetPlace>("TargetPlace", params);
  factory.registerNodeType<MarkTarget>("MarkTarget", params);
}
