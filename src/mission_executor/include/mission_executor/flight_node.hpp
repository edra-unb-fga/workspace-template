#pragma once

// Base classes for behavior tree nodes that talk to the flight adapter, on top of ros_nodes.hpp.
//
// The contract with the adapter is docs/flight-behaviour.md. Each goal carries the ID of the
// mission and a number that always grows, and a goal that the tree gave up is reported as
// cancelled. That happens here and nowhere else, so neither a tree nor a node has to know it.

#include <algorithm>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <utility>

#include <behaviortree_cpp/behavior_tree.h>
#include <flight_interfaces/msg/flight_code.hpp>

#include "mission_executor/ros_nodes.hpp"

namespace mission_executor
{

using FlightCode = flight_interfaces::msg::FlightCode;
constexpr int kNoCode = -1;  ///< the adapter gave no answer

/// Plain-English prefix for FlightCodes whose adapter detail does not name who acted.
inline std::string describeCode(int code)
{
  switch (code) {
    case FlightCode::PILOT_TOOK_OVER:
      return "a pilot took over";
    case FlightCode::PX4_FAILSAFE:
      return "PX4 failsafe";
    case FlightCode::TAKEN_OVER:
      return "another controller took over";
    default:
      return "";
  }
}

/// The vehicle's rules near the ground. Below this height the adapter refuses a goal to the side, and a goal
/// that ends there while the drone is faster than this.
struct LowFlight
{
  double height{1.0}, speed{0.5};                ///< m above the start, and m/s sideways
  double clear() const { return height + 0.4; }  ///< a climb to here ends above `height`
};

/// One mission, as the mission program and its nodes know it. The program makes a new one for
/// each mission. Only the thread that ticks the tree uses it.
struct FlightMission
{
  /// kUnsure: asked again after a request without an answer. The adapter may run the mission since
  /// the first one, and then it refuses the second one.
  enum class Begin { kNotSent, kSent, kUnsure, kAccepted, kRefused };
  struct Cause
  {
    uint16_t node;
    int code;
    std::string text;
    bool condition{false};
  };

  explicit FlightMission(std::string mission_id, LowFlight vehicle = {})
  : id(std::move(mission_id)), low(vehicle)
  {
  }

  /// Nodes that are created from now on, with this blackboard or a child of it, belong to the mission.
  static void share(const std::shared_ptr<FlightMission> & mission, BT::Blackboard & board)
  {
    board.set(kEntry, mission);
    board.set(
      detail::kFailureReporterKey,
      detail::FailureReporter([mission](uint16_t uid, const std::string & text, bool condition) {
        mission->failed(uid, kNoCode, text, condition);
      }));
  }
  /// The mission of a node. Null in a tree that was created without one, for example to check it.
  static std::shared_ptr<FlightMission> of(const BT::NodeConfig & config)
  {
    std::shared_ptr<FlightMission> mission;
    if (config.blackboard) {
      (void)config.blackboard->rootBlackboard()->get(kEntry, mission);
    }
    return mission;
  }

  /// From 300 on, a code says that the mission is over.
  static bool isOver(int code) { return code >= FlightCode::PILOT_TOOK_OVER; }

  /// Formats one cause with plain words (where the code needs them) and its FlightCode.
  static std::string formatCause(const Cause & c)
  {
    std::string text = c.text;
    if (c.code != kNoCode) {
      const auto words = describeCode(c.code);
      if (!words.empty() && text.find(words) == std::string::npos) {
        text = words + ": " + text;
      }
      text += " (code " + std::to_string(c.code) + ")";
    }
    return text;
  }

  /// Keeps the last failure that led to the end. A code from 300 on always wins. A goal replaced by
  /// the tree itself and a condition never hide another cause.
  void failed(uint16_t node, int code, const std::string & text, bool condition = false)
  {
    if (cause && isOver(cause->code)) {
      return;
    }
    if (cause && (code == FlightCode::REPLACED || (condition && !cause->condition))) {
      return;
    }
    cause = Cause{node, code, text, condition};
  }
  /// Formatted last cause from inside `subtree` (excluding mission-ending codes), or empty.
  std::string causeUnder(const BT::TreeNode & subtree) const
  {
    if (!cause || isOver(cause->code)) {
      return "";
    }
    bool inside = false;
    const auto failed_node = cause->node;
    BT::applyRecursiveVisitor(&subtree, [&](const BT::TreeNode * child) {
      if (child->UID() == failed_node) {
        inside = true;
      }
    });
    return inside ? formatCause(*cause) : "";
  }
  /// Drops the current cause unless it is a mission-ending code (>= 300).
  void forget()
  {
    if (cause && !isOver(cause->code)) {
      cause.reset();
    }
  }
  /// A node that succeeds has dealt with every failure below it: a Fallback that found another
  /// way, or a node that was tried again. Such a failure is no cause any more.
  void succeeded(const BT::TreeNode & node)
  {
    if (cause && !isOver(cause->code)) {
      const auto failed_node = cause->node;
      BT::applyRecursiveVisitor(&node, [&](const BT::TreeNode * child) {
        if (child->UID() == failed_node) {
          cause.reset();
        }
      });
    }
  }

  const std::string id;
  const LowFlight low;
  Begin begin{Begin::kNotSent};
  /// Metres above the start, from the accepted BeginMission.
  std::optional<double> min_height;
  double max_height{std::numeric_limits<double>::infinity()};
  /// m/s, from the accepted BeginMission. For nodes that choose a speed themselves.
  double max_horizontal_speed{std::numeric_limits<double>::infinity()};
  double max_vertical_speed{std::numeric_limits<double>::infinity()};  ///< the lower of up and down
  uint32_t last_sequence{0};      ///< of the goals that were sent
  uint32_t cancelled_through{0};  ///< goals up to this number are cancelled
  uint32_t mark_revision{0};      ///< of the target list that has the last mark
  std::optional<Cause> cause;     ///< why the mission fails, if it does

private:
  static constexpr const char * kEntry = "flight_mission";
};

/// What all nodes share that get a FlightCode as an answer. BaseT: an ActionNode or ServiceNode.
template <class BaseT>
class CodeNode : public BaseT
{
public:
  CodeNode(
    const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params)
  : BaseT(name, config, params), mission_(FlightMission::of(config))
  {
  }

  static BT::PortsList providedBasicPorts(BT::PortsList ports)
  {
    ports.insert(BT::OutputPort<int>("code", "FlightCode of the answer, or -1 without one"));
    return BaseT::providedBasicPorts(std::move(ports));
  }
  static BT::PortsList providedPorts() { return providedBasicPorts({}); }

protected:
  FlightMission & mission()
  {
    if (!mission_) {
      throw BT::RuntimeError(this->name(), ": only a mission can fly");
    }
    return *mission_;
  }

  /// The code of the last end, or kNoCode without an answer. For onFailure().
  int code() const { return code_; }

  /// The adapter answered with this code.
  void answered(int code)
  {
    if (code == FlightCode::OK) {
      this->setOutput("code", code_ = code);
    } else {
      answer_ = code;  // the failure follows
    }
  }

private:
  void onFailed(const std::string & reason) final
  {
    code_ = std::exchange(answer_, kNoCode);
    this->setOutput("code", code_);
    mission().failed(this->UID(), code_, reason);
  }

  const std::shared_ptr<FlightMission> mission_;
  int answer_{kNoCode}, code_{kNoCode};
};

/// Sends one goal to the flight adapter and waits until it ends.
///
/// Write setGoal() as in any ActionNode, and leave mission_id and sequence alone. The node
/// succeeds when the adapter answers with the code OK. Every other code is a failure. Override
/// onResult() to read the result of a success, and onFailure() with code() to go on after a failure.
template <class ActionT>
class FlightNode : public CodeNode<ActionNode<ActionT>>
{
public:
  using Goal = typename ActionT::Goal;
  using Result = typename ActionT::Result;
  using CodeNode<ActionNode<ActionT>>::CodeNode;

protected:
  BT::NodeStatus onResult(const Result & result) override
  {
    return result.code == FlightCode::OK ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }

private:
  void onSend(Goal & goal) final
  {
    goal.mission_id = this->mission().id;
    goal.sequence = sequence_ = ++this->mission().last_sequence;
  }
  void onEnd(const Result & result) final { this->answered(result.code); }
  void onGivenUp() final
  {
    auto & cancelled = this->mission().cancelled_through;
    cancelled = std::max(cancelled, sequence_);
  }

  uint32_t sequence_{0};
};

}  // namespace mission_executor
