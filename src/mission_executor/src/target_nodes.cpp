#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <optional>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <behaviortree_ros2/plugins.hpp>
#include <flight_interfaces/action/go_to.hpp>
#include <flight_interfaces/msg/vehicle_state.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <target_interfaces/msg/target_list.hpp>
#include <target_interfaces/srv/mark_target.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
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
constexpr const char * kAdd =
  "Does the scenario have a `target_map:` block? See docs/target-map.md";

std::string seconds(double value)
{
  char text[32];
  std::snprintf(text, sizeof(text), "%.1f s", value);
  return text;
}

using mission_executor::detail::kAhead;
using mission_executor::detail::Moment;
using mission_executor::detail::Newest;

bool unsure(const VehicleState & state) { return !state.position_valid || state.dead_reckoning; }

/// The target with this identity, also if it has another one by now. nullptr: the list has none.
const Target * findTarget(const TargetList & list, int wanted)
{
  const auto found = std::find_if(list.targets.begin(), list.targets.end(), [&](const Target & t) {
    return static_cast<int>(t.id) == wanted ||
           std::count(t.earlier_ids.begin(), t.earlier_ids.end(), wanted) != 0;
  });
  return found == list.targets.end() ? nullptr : &*found;
}

std::string waitingForList(
  const Newest<TargetList>::Sample & sample, const FlightMission & mission, bool fresh)
{
  const auto & list = sample.message;
  std::string waiting;
  if (!list) {
    waiting = std::string("no target list has arrived. ") + kAdd;
  } else {
    const bool another = list->mission_id != mission.id;
    // Not for a map that is not usable: one that started again has no marks, and says why.
    const bool unmarked = list->usable && list->revision < mission.mark_revision;
    // A map that stopped is named as that, whatever its last list lacks.
    if ((fresh || another || unmarked) && !sample.recent(kMaxAge)) {
      waiting = "the target map has sent nothing for more than 1 s. Has it stopped? See its log";
    } else if (fresh && sample.ahead) {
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

  BT::NodeStatus onStart() override
  {
    timer_.restart();
    return onRunning();
  }

  BT::NodeStatus onRunning() override
  {
    if (!mission_) {
      throw BT::RuntimeError(name(), ": only a mission has targets");
    }
    const auto sample = list_.get();
    const auto waiting = waitingForList(sample, *mission_, needsFresh());
    if (!waiting.empty()) {
      return canWaitForList() && timer_.seconds() < kWait ? BT::NodeStatus::RUNNING : fail(waiting);
    }
    came_ = sample.came;
    lost_ = sample.lost;
    return decide(*sample.message);
  }

  void onHalted() override {}

protected:
  virtual BT::NodeStatus decide(const TargetList & list) = 0;
  /// False if an old list will do.
  virtual bool needsFresh() { return true; }
  virtual bool canWaitForList() const { return true; }

  BT::NodeStatus fail(const std::string & reason, int code = mission_executor::kNoCode)
  {
    const auto text = name() + " failed: " + reason;
    RCLCPP_WARN(logger_, "%s", text.c_str());
    mission_->failed(UID(), code, text);
    return BT::NodeStatus::FAILURE;
  }

  const std::shared_ptr<FlightMission> mission_;
  rclcpp::Logger logger_;
  rclcpp::Clock::SharedPtr clock_;
  std::chrono::steady_clock::time_point came_;  // of the list
  Moment lost_;
  mission_executor::MissionTimer timer_;

private:
  Newest<TargetList> list_;
};

class MissionPose
{
public:
  explicit MissionPose(const rclcpp::Node::SharedPtr & node)
  : tf_(node, "/tf", [buffer = buffer_](tf2_msgs::msg::TFMessage::ConstSharedPtr msg) {
      for (const auto & t : msg->transforms) {
        buffer->setTransform(t, "flight");
      }
    })
  {
  }

  std::optional<geometry_msgs::msg::Vector3> recent(const rclcpp::Time & now, double limit) const
  {
    try {
      const auto pose = buffer_->lookupTransform("mission", "base_link", tf2::TimePointZero);
      const double age = (now - rclcpp::Time(pose.header.stamp)).seconds();
      if (age >= -kAhead && age <= limit) {
        return pose.transform.translation;
      }
    } catch (const tf2::TransformException &) {
      // No complete transform yet.
    }
    return std::nullopt;
  }

private:
  std::shared_ptr<tf2::BufferCore> buffer_ = std::make_shared<tf2::BufferCore>();
  mission_executor::detail::TopicInput<tf2_msgs::msg::TFMessage> tf_;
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
    pose_(mission_executor::detail::lockNode(params))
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
    const auto sample = list_.get();
    const auto & list = sample.message;
    const auto waiting = waitingForList(sample, *mission_, true);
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
    const auto here = pose_.recent(clock_->now(), kMaxAge);
    if (!here) {
      return false;
    }
    const auto & p = *here;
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
  MissionPose pose_;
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

class TargetReader : public ListNode
{
public:
  TargetReader(
    const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params)
  : ListNode(name, config, params),
    drone_(mission_executor::detail::lockNode(params), mission_executor::topics::kState, unsure)
  {
  }

protected:
  virtual BT::NodeStatus check(const TargetList &, const Target &) = 0;

  double since(const builtin_interfaces::msg::Time & stamp) const
  {
    return static_cast<double>(clock_->now().nanoseconds() - rclcpp::Time(stamp).nanoseconds()) *
           1e-9;
  }

  BT::NodeStatus decide(const TargetList & list) override
  {
    const auto wanted = getInput<int>("target");
    if (!wanted) {
      return fail(wanted.error());
    }
    const auto * found = findTarget(list, *wanted);
    if (!found) {
      if (!list.usable) {
        return fail("the target map is not usable: " + list.reason);
      }
      return fail(
        "the list has no target " + std::to_string(*wanted) + " (it has " +
        std::to_string(list.targets.size()) + ")");
    }
    return check(list, *found);
  }

  /// Why a landing may not begin now. The list may be a moment old, so the age of the sighting and
  /// the newest news of the drone count.
  std::string against(const TargetList & list, const Target & target, bool paused = false)
  {
    if (!list.usable) {
      return "the target map is not usable: " + list.reason;
    }
    const bool continuing = config().input_ports.count("continue_watch") != 0;
    if (continuing) {
      const auto watch = getInput<uint64_t>("continue_watch");
      if (!watch || !*watch || *watch != target.landing_watch) {
        return "the landing watch ended during descent: " + target.reason;
      }
    }
    if (!paused && !target.may_land && !(continuing && target.code == Target::CODE_OUT_OF_RANGE)) {
      return target.reason.empty() ? "the map does not allow it" : target.reason;
    }
    if (since(target.last_seen) < -kAhead) {
      return "it was seen after this moment: a clock was set back, or two clocks differ";
    }
    if (since(target.may_land_until) > 0) {
      return "the map's yes has run out, it was last seen " + seconds(since(target.last_seen)) +
             " ago: hover above it and watch it again";
    }
    const auto sample = drone_.get();
    const auto & drone = sample.message;
    const auto & lost = sample.lost;
    if (!drone || !sample.recent(kMaxAge)) {
      return "nothing heard from the drone (flight/state) for more than 1 s";
    }
    if (sample.ahead) {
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

class TargetPlace : public TargetReader
{
public:
  using TargetReader::TargetReader;
  static BT::PortsList providedPorts()
  {
    return withTopic(
      {BT::InputPort<int>("target", "The identity of the target"),
       BT::InputPort<bool>(
         "remembered", false, "true: the last known place, which is no permission to land"),
       BT::OutputPort<uint64_t>("watch", "The watch at the start of descent"),
       BT::InputPort<uint64_t>("continue_watch", "Require the same watch through descent"),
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

  BT::NodeStatus check(const TargetList & list, const Target & target) override
  {
    if (remembered() && config().input_ports.count("continue_watch")) {
      return fail("a remembered place cannot continue a descent");
    }
    if (!remembered()) {
      const bool pause = target.code == Target::CODE_NOT_WATCHED && target.landing_watch;
      const auto refusal = against(list, target, pause);
      if (!refusal.empty()) {
        return fail("no landing on target " + std::to_string(target.id) + " now: " + refusal);
      }
      if (pause) {
        return timer_.seconds() < kWait ? BT::NodeStatus::RUNNING
                                        : fail("landing watch still paused");
      }
      setOutput("watch", target.landing_watch);
    }
    setOutput("place", target.place);
    setOutput("x", target.place.x);
    setOutput("y", target.place.y);
    setOutput("z", target.place.z);
    setOutput("age", since(target.last_seen));
    return BT::NodeStatus::SUCCESS;
  }
};

/// Flies the first child, and climbs with the second one whenever the camera is too close above the
/// target. PX4's height may be what is wrong, so only an image can show that the drone is high enough.
/// Before that no flight begins or goes on, also not in the next attempt.
/// A flight that fails low in PX4's own height climbs too: from there no goal leads sideways.
class KeepAboveTarget : public BT::ControlNode
{
  using Status = BT::NodeStatus;
  static constexpr double kClimbFor = 15;  // s, in which another climb may begin
  static constexpr double kRemember = 30;  // s after an attempt that ended too low
  /// m above the start, by PX4's height. Under low_height, usually 1 m, the adapter refuses goals to
  /// the side, and lower ones while the drone brakes. A climb may end a little below its goal.
  static constexpr double kLow = 1.2, kClear = 1.4;

public:
  KeepAboveTarget(
    const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params)
  : ControlNode(name, config),
    mission_(FlightMission::of(config)),
    logger_(mission_executor::detail::lockNode(params)->get_logger()),
    clock_(mission_executor::detail::lockNode(params)->get_clock()),
    list_(mission_executor::detail::lockNode(params), static_cast<const BT::TreeNode &>(*this)),
    pose_(mission_executor::detail::lockNode(params))
  {
  }

  static BT::PortsList providedPorts()
  {
    return ListNode::withTopic(
      {BT::InputPort<int>("target", "The identity of the target"),
       BT::InputPort<double>("min_m", "The camera stays this far above it, in metres"),
       BT::InputPort<double>("back_to_m", "So far above it the climb goes"),
       BT::OutputPort<double>("x", "Where the second child climbs to, in the frame mission"),
       BT::OutputPort<double>("y"), BT::OutputPort<double>("z")});
  }

  Status tick() override
  {
    if (!mission_) {
      throw BT::RuntimeError(name(), ": only a mission has targets");
    }
    const auto target = getInput<int>("target");
    const auto least = getInput<double>("min_m"), back_to = getInput<double>("back_to_m");
    if (
      children_nodes_.size() != 2 || !target || !least || !back_to || !(*least > 0) ||
      !(*back_to > *least)) {
      throw BT::RuntimeError(
        name(), ": needs a flight and a climb, a target, and back_to_m above min_m above 0");
    }
    if (leaving_) {
      return leave();
    }
    const double now = clock_->now().seconds();
    if (status() == Status::IDLE) {
      target_ = *target;
      low_images_ = 0;
      high_ = flew_ = climbing_ = false;
      setStatus(Status::RUNNING);
      if (target_ == low_target_ && now - low_at_ < kRemember) {
        beginClimb(now);
      }
    }
    const bool looked = look(now, *least);
    if (climbing_) {
      return climb(now, *back_to, looked);
    }
    if (low_images_ >= 2) {
      char text[128];
      std::snprintf(
        text, sizeof(text),
        "the camera is %.1f m above target %d, closer than %.1f m. Is PX4's height wrong?",
        distance_, target_, *least);
      why_ = text;
      RCLCPP_WARN(logger_, "%s: %s", name().c_str(), text);
      haltChild(0);
      beginClimb(now);
      return climb(now, *back_to, looked);
    }
    if (!flew_ && low_images_ == 1) {
      return Status::RUNNING;  // Do not begin before a second image says the same or not.
    }
    flew_ = true;
    const auto result = children_nodes_[0]->executeTick();
    if (result == Status::RUNNING) {
      return result;
    }
    resetChildren();
    const auto here = pose_.recent(clock_->now(), 0.5);
    const auto & cause = mission_->cause;
    const double z = std::min(kClear, mission_->max_height);
    if (
      result == Status::SUCCESS || !here || here->z >= kLow || z < here->z + 0.1 ||
      (cause && FlightMission::isOver(cause->code))) {
      return result;
    }
    aim(*here, z);
    leaving_ = true;
    kept_ = cause;
    return leave();
  }

  void halt() override
  {
    leaving_ = false;
    ControlNode::halt();
  }

private:
  /// The flight has failed. Climb, and then fail with its reason, however the climb ends.
  Status leave()
  {
    if (children_nodes_[1]->executeTick() == Status::RUNNING) {
      return Status::RUNNING;
    }
    resetChildren();
    leaving_ = false;
    if (kept_ && !(mission_->cause && FlightMission::isOver(mission_->cause->code))) {
      mission_->cause = kept_;
    }
    return Status::FAILURE;
  }

  void aim(const geometry_msgs::msg::Vector3 & here, double z)
  {
    setOutput("x", here.x);
    setOutput("y", here.y);
    setOutput("z", goal_z_ = z);
  }

  /// Counts the images in a row from too close. Each counts once, and an old one says nothing.
  /// True if there is a new one.
  bool look(double now, double least)
  {
    if (now - rclcpp::Time(seen_).seconds() > kMaxAge) {
      low_images_ = 0;
      high_ = false;
    }
    const auto sample = list_.get();
    const auto & list = sample.message;
    if (!list || !sample.recent(kMaxAge) || list->mission_id != mission_->id) {
      return false;
    }
    const auto * target = findTarget(*list, target_);
    if (!target || !(target->camera_above_m > 0)) {
      return false;
    }
    const auto seen = rclcpp::Time(target->camera_above_time);
    const double age = now - seen.seconds();
    if (seen.nanoseconds() == seen_ || age > kMaxAge || age < -kAhead) {
      return false;
    }
    seen_ = seen.nanoseconds();
    distance_ = target->camera_above_m;
    high_ = distance_ >= least;
    low_images_ = high_ ? 0 : low_images_ + 1;
    if (high_) {
      low_target_.reset();
    }
    return true;
  }

  void beginClimb(double now)
  {
    climbing_ = true;
    climb_since_ = now;
    ended_.reset();
    refused_.clear();
  }

  Status climb(double now, double back_to, bool looked)
  {
    auto & go = *children_nodes_[1];
    const bool climbs = go.status() == Status::RUNNING;
    if (!climbs) {
      if (high_ && (ended_ || !flew_)) {
        climbing_ = false;
        return flew_ ? fail(now) : Status::RUNNING;
      }
      if (ended_) {
        const double pause = now - *ended_;
        const bool again =
          (low_images_ >= 2 || !refused_.empty()) && now - climb_since_ < kClimbFor;
        if (!again || pause < 0.3) {
          return pause < kMaxAge ? Status::RUNNING : fail(now);
        }
      }
    }
    if (!climbs || (looked && now - climb_since_ < kClimbFor)) {
      const auto here = pose_.recent(clock_->now(), 0.5);
      if (here) {
        const double up =
          std::max({here->z + back_to - distance_, kClear, mission_->min_height.value_or(0)});
        const double z = std::min(up, mission_->max_height);
        if (!climbs && z < here->z + 0.1) {
          refused_ = "max_height leaves no room to climb";
          return fail(now);
        }
        // The drone gains less than PX4 says: aim higher now, not when PX4 believes to be there.
        if (climbs && z > goal_z_ + 0.3) {
          haltChild(1);
        }
        if (go.status() != Status::RUNNING) {
          aim(*here, z);
        }
      } else if (!climbs) {
        refused_ = "no recent position for the climb";
        ended_ = now;
        return Status::RUNNING;
      }
    }
    const auto result = go.executeTick();
    if (result == Status::RUNNING) {
      return result;
    }
    haltChild(1);
    ended_ = now;
    low_images_ = 0;
    refused_.clear();
    if (result != Status::SUCCESS) {
      const auto & cause = mission_->cause;
      if (cause && FlightMission::isOver(cause->code)) {
        return Status::FAILURE;
      }
      refused_ = cause ? cause->text : "the climb failed";
    }
    return Status::RUNNING;
  }

  Status fail(double now)
  {
    auto text = name() + " failed: " + why_;
    if (!high_) {
      low_target_ = target_;
      low_at_ = now;
      text += " No image shows that the climb helped";
      text += refused_.empty() ? "" : ": " + refused_;
    }
    RCLCPP_WARN(logger_, "%s", text.c_str());
    resetChildren();
    mission_->failed(UID(), mission_executor::kNoCode, text);
    return Status::FAILURE;
  }

  const std::shared_ptr<FlightMission> mission_;
  rclcpp::Logger logger_;
  rclcpp::Clock::SharedPtr clock_;
  Newest<TargetList> list_;
  MissionPose pose_;
  int target_{0}, low_images_{0};
  int64_t seen_{0};
  double distance_{0};  // m, of the camera above the target in the newest image
  bool high_{false};    // did that image show it high enough?
  bool flew_{false}, climbing_{false}, leaving_{false};
  std::optional<FlightMission::Cause> kept_;  // why the flight failed, while leaving_
  double climb_since_{0}, goal_z_{0};
  std::optional<double> ended_;    // when the last climb ended
  std::string why_, refused_;      // why the drone had to climb, and why it could not
  std::optional<int> low_target_;  // the last attempt at this one ended too low, at low_at_
  double low_at_{0};
};

// Each new goal replaces its predecessor. A cancellation between the two would brake the drone.
class DescendToTarget : public TargetReader
{
  using GoTo = flight_interfaces::action::GoTo;
  using Link = mission_executor::detail::ActionLink<GoTo>;
  using Code = mission_executor::FlightCode;
  using Status = BT::NodeStatus;
  using Odometry = nav_msgs::msg::Odometry;
  static constexpr double kMaxHandoff = 1.25;  // m above the pad

public:
  DescendToTarget(
    const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params)
  : TargetReader(name, config, params),
    params_(params),
    pose_(mission_executor::detail::lockNode(params)),
    odometry_(mission_executor::detail::lockNode(params), "flight/odometry")
  {
    connect();  // Discover a literal name early. A mission parameter may only be set later.
  }

  static BT::PortsList providedPorts()
  {
    return withTopic(
      {BT::InputPort<std::string>("action_name", "flight/go_to", "Name of the GoTo server"),
       BT::InputPort<int>("target"), BT::InputPort<uint64_t>("continue_watch"),
       BT::InputPort<double>("land_height_m", "Height above the pad where Land takes over")});
  }

private:
  // Callbacks may outlive a retry or the tree. They only write to their own attempt.
  struct Replies
  {
    std::atomic<bool> pending{false};
    std::atomic<int> error{0};
    std::string message;

    // ActionLink serializes callbacks. Publish the text once, before the tick sees the code.
    void failed(int code, const std::string & why = {})
    {
      if (!error) {
        message = why;
        error = code;
      }
    }
  };

  bool connect()
  {
    const auto server = getInput<std::string>("action_name");
    if (!server || server->empty()) {
      return false;
    }
    go_ = mission_executor::detail::sharedLink<Link>(
      mission_executor::detail::lockNode(params_), *server);
    return true;
  }

  bool canWaitForList() const override { return !sequence_; }

  Status onStart() override
  {
    if (!connect()) {
      return fail("missing GoTo action_name");
    }
    const auto height = getInput<double>("land_height_m");
    const auto watch = getInput<uint64_t>("continue_watch");
    if (!height || !(*height >= 0.6 && *height <= kMaxHandoff) || !watch || !*watch) {
      return fail("need a landing watch and a height between 0.6 and 1.25 m above the pad");
    }
    height_ = *height;
    replies_ = std::make_shared<Replies>();
    sent_ = slow_since_ = near_since_ = paused_ = -1;
    seen_ = 0;
    sequence_ = 0;
    return ListNode::onStart();
  }

  void onHalted() override
  {
    if (sequence_) {
      mission_->cancelled_through = std::max(mission_->cancelled_through, sequence_);
    }
  }

  Status onRunning() override
  {
    const int error = replies_->error;
    if (error) {
      onHalted();
      const auto & why = replies_->message;
      return fail(why.empty() ? "GoTo failed" : "GoTo failed: " + why, error);
    }
    const auto status = ListNode::onRunning();
    if (status == Status::FAILURE) {
      onHalted();
    }
    return status;
  }

  Status check(const TargetList & list, const Target & target) override
  {
    const double now = timer_.seconds();
    if (now >= 18) {
      return fail("descent took longer than 18 s");
    }
    if (!mission_->min_height) {
      return fail("need the minimum height from BeginMission");
    }
    if (!go_->ready()) {
      return !sequence_ && now < kWait ? Status::RUNNING : fail("GoTo server unavailable");
    }
    const bool pause = target.code == Target::CODE_NOT_WATCHED && target.landing_watch;
    if (const auto why = against(list, target, pause); !why.empty()) {
      return fail(why);
    }
    const double floor = *mission_->min_height;
    if (floor > target.place.z + kMaxHandoff) {
      return fail("the mission minimum is more than 1.25 m above the pad");
    }
    if (pause || since(target.last_seen) > 0.5) {
      slow_since_ = near_since_ = -1;
      if (paused_ < 0) {
        paused_ = now;
      }
      return now - paused_ < 1.4 ? Status::RUNNING : fail("no fresh permitted sighting");
    }
    paused_ = -1;
    const auto here = pose_.recent(clock_->now(), 0.25);
    if (!here || !(here->z > target.place.z)) {
      return fail("no recent position above the target");
    }
    const double stop = std::max(floor, target.place.z + height_);
    if (here->z > stop + 0.25) {
      near_since_ = -1;
    } else if (near_since_ < 0) {
      near_since_ = now;
    }
    // PX4 can hover a little above its goal for as long as its height estimate is poor.
    const bool low = here->z <= stop + 0.08 || (near_since_ >= 0 && now - near_since_ >= 2.0);
    if (!low) {
      slow_since_ = -1;
    } else if (slow_since_ < 0) {
      slow_since_ = now;
    } else if (now - slow_since_ >= 2.0) {
      return fail("could not settle over the pad in 2 s");
    }
    if (replies_->pending) {
      return now - sent_ < 1 ? Status::RUNNING : fail("GoTo did not answer");
    }
    if (
      low && here->z - target.place.z <= kMaxHandoff &&
      std::hypot(here->x - target.place.x, here->y - target.place.y) <= 0.10 && slow()) {
      return Status::SUCCESS;
    }
    const auto stamp = rclcpp::Time(target.last_seen).nanoseconds();
    if (stamp > seen_ && now - sent_ >= 0.12) {
      GoTo::Goal goal;
      goal.mission_id = mission_->id;
      goal.sequence = sequence_ = ++mission_->last_sequence;
      goal.target.header.frame_id = "mission";
      goal.target.header.stamp = clock_->now();
      goal.target.point = target.place;
      goal.target.point.z = std::max(stop, here->z - 0.35);
      goal.max_horizontal_speed =
        std::min(goal.target.point.z < 1.0 ? 0.5 : 1.5, mission_->max_horizontal_speed);
      goal.max_vertical_speed = std::min(0.45, mission_->max_vertical_speed);
      goal.tolerance = 0.10;
      send(goal);
      sent_ = now;
      seen_ = stamp;
    }
    return Status::RUNNING;
  }

  bool slow() const
  {
    const auto odom = odometry_.get(0.25).message;
    if (!odom || rclcpp::Time(odom->header.stamp).nanoseconds() <= 0) {
      return false;
    }
    // Odometry gives velocity in base_link. Descent while tilted can mask sideways drift.
    const auto & q = odom->pose.pose.orientation;
    tf2::Quaternion attitude(q.x, q.y, q.z, q.w);
    if (!std::isfinite(attitude.length2()) || attitude.length2() <= 0) {
      return false;
    }
    const auto & v = odom->twist.twist.linear;
    const auto level = tf2::quatRotate(attitude.normalize(), tf2::Vector3(v.x, v.y, v.z));
    return std::hypot(level.x(), level.y()) <= 0.25;
  }

  void send(const GoTo::Goal & goal)
  {
    rclcpp_action::Client<GoTo>::SendGoalOptions options;
    replies_->pending = true;
    options.goal_response_callback = [reply = replies_](auto handle) {
      if (!handle) {
        reply->failed(mission_executor::kNoCode);
      }
      reply->pending = false;
    };
    options.result_callback = [reply = replies_](const auto & result) {
      const auto code = result.result ? result.result->code : mission_executor::kNoCode;
      if (
        code != Code::REPLACED &&
        (code != Code::OK || result.code != rclcpp_action::ResultCode::SUCCEEDED)) {
        reply->failed(
          code == Code::OK ? mission_executor::kNoCode : code,
          result.result ? result.result->message : "");
      }
    };
    go_->client->async_send_goal(goal, options);
  }

  BT::RosNodeParams params_;
  std::shared_ptr<Link> go_;
  MissionPose pose_;
  Newest<Odometry> odometry_;
  std::shared_ptr<Replies> replies_;
  double height_{}, sent_{-1}, slow_since_{-1}, near_since_{-1}, paused_{-1};
  int64_t seen_{};
  uint32_t sequence_{};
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
  factory.registerNodeType<KeepAboveTarget>("KeepAboveTarget", params);
  factory.registerNodeType<DescendToTarget>("DescendToTarget", params);
  factory.registerNodeType<MarkTarget>("MarkTarget", params);
}
