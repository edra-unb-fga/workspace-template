#pragma once

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <exception>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include <action_msgs/msg/goal_status.hpp>
#include <action_msgs/msg/goal_status_array.hpp>
#include <boost/uuid/random_generator.hpp>
#include <boost/uuid/uuid_io.hpp>
#include <behaviortree_cpp/loggers/abstract_logger.h>
#include <behaviortree_ros2/tree_execution_server.hpp>
#include <flight_interfaces/msg/bt_transition.hpp>
#include <flight_interfaces/msg/mission_state.hpp>
#include <flight_interfaces/msg/mission_progress.hpp>
#include <flight_interfaces/msg/vehicle_state.hpp>
#include <flight_interfaces/srv/end_mission.hpp>

#include "mission_executor/flight_node.hpp"
#include "mission_executor/mission_loader.hpp"
#include "mission_executor/mission_timer.hpp"
#include "mission_executor/topics.hpp"

class TransitionLogger : public BT::StatusChangeLogger
{
public:
  TransitionLogger(
    const BT::Tree & tree, rclcpp::Node::SharedPtr node,
    rclcpp::Publisher<flight_interfaces::msg::BTTransition>::SharedPtr publisher, std::string id,
    std::string name, std::shared_ptr<mission_executor::FlightMission> mission)
  : StatusChangeLogger(tree.rootNode()),
    node_(std::move(node)),
    id_(std::move(id)),
    tree_(std::move(name)),
    pub_(std::move(publisher)),
    mission_(std::move(mission))
  {
    BT::applyRecursiveVisitor(tree.rootNode(), [this](const BT::TreeNode * item) {
      if (const auto * ctrl = dynamic_cast<const BT::ControlNode *>(item)) {
        const auto & children = ctrl->children();
        for (size_t i = 0; i < children.size(); ++i) {
          parent_[children[i]->UID()] = {ctrl, i};
        }
      } else if (const auto * dec = dynamic_cast<const BT::DecoratorNode *>(item)) {
        if (const auto * child = dec->child()) {
          parent_[child->UID()] = {dec, 0};
        }
      }
    });
  }

  void callback(
    BT::Duration, const BT::TreeNode & node, BT::NodeStatus previous,
    BT::NodeStatus current) override
  {
    if (current == BT::NodeStatus::SUCCESS) {
      mission_->succeeded(node);
    } else if (
      (current == BT::NodeStatus::RUNNING || current == BT::NodeStatus::FAILURE) &&
      mission_->cause && mission_->cause->condition &&
      controlMovedOn(mission_->cause->node, node.UID())) {
      mission_->forget();
    }
    if (
      current == BT::NodeStatus::FAILURE && node.type() == BT::NodeType::CONDITION &&
      (!mission_->cause || mission_->cause->node != node.UID())) {
      mission_->failed(node.UID(), mission_executor::kNoCode, node.name(), true);
    }
    flight_interfaces::msg::BTTransition msg;
    msg.header.stamp = node_->now();
    msg.mission_id = id_;
    msg.tree = tree_;
    msg.node_uid = node.UID();
    msg.node_name = node.name();
    msg.previous_status = BT::toStr(previous);
    msg.status = BT::toStr(current);
    pub_->publish(msg);
    RCLCPP_INFO(
      node_->get_logger(), "BT %s %u %s: %s -> %s", id_.c_str(), msg.node_uid,
      msg.node_name.c_str(), msg.previous_status.c_str(), msg.status.c_str());
  }

  void flush() override {}

private:
  /// A control node above the failed condition is now at a later child: the condition only chose
  /// the branch.
  bool controlMovedOn(uint16_t failed_uid, uint16_t current_uid) const
  {
    std::unordered_map<uint16_t, size_t> path;
    uint16_t cur = failed_uid;
    for (auto it = parent_.find(cur); it != parent_.end(); it = parent_.find(cur)) {
      path[it->second.first->UID()] = it->second.second;
      cur = it->second.first->UID();
    }
    cur = current_uid;
    for (auto it = parent_.find(cur); it != parent_.end(); it = parent_.find(cur)) {
      const auto * anc = it->second.first;
      if (const auto found = path.find(anc->UID()); found != path.end()) {
        return anc->type() == BT::NodeType::CONTROL &&
               anc->registrationName().rfind("Parallel", 0) != 0 &&
               it->second.second > found->second;
      }
      cur = anc->UID();
    }
    return false;
  }

  rclcpp::Node::SharedPtr node_;
  std::string id_, tree_;
  rclcpp::Publisher<flight_interfaces::msg::BTTransition>::SharedPtr pub_;
  std::shared_ptr<mission_executor::FlightMission> mission_;
  std::unordered_map<uint16_t, std::pair<const BT::TreeNode *, size_t>> parent_;
};

class MissionExecutor : public BT::TreeExecutionServer
{
public:
  using VehicleState = flight_interfaces::msg::VehicleState;
  using MissionProgress = flight_interfaces::msg::MissionProgress;
  using EndMission = flight_interfaces::srv::EndMission;
  using FlightMission = mission_executor::FlightMission;
  using FlightCode = mission_executor::FlightCode;
  // Stays below tools/scenario.py's MISSION_GOAL_ACCEPT_TIMEOUT_S (10s) so
  // onGoalReceived never outlives client acceptance or starves serialized cancel.
  static constexpr double kMaxReadyWaitS = 5.0;
  // A program that is asked to stop still tells the adapter, for this long. One try gets kLastTry.
  static constexpr std::chrono::milliseconds kLastWord{500};
  static constexpr std::chrono::milliseconds kLastTry{200};
  static constexpr std::chrono::milliseconds kReadUp{500};  ///< to read what already waits

  explicit MissionExecutor(const rclcpp::Node::SharedPtr & node)
  : TreeExecutionServer(node), clock_(node->get_clock()), mission_time_(clock_)
  {
    using namespace std::chrono_literals;
    if (node->get_clock()->ros_time_is_active()) {
      const auto period = 1000000000ns / node->get_parameter("tick_frequency").as_int();
      tick_timer_ = node->create_timer(period, [this] {
        std::lock_guard<std::mutex> lock(mutex_);
        tick_due_ = true;
        cv_.notify_all();
      });
    }
    mission_ = node->declare_parameter<std::string>("mission", "Waypoint");
    // The mission's own package, then the others it uses.
    packages_ = node->declare_parameter<std::vector<std::string>>(
      "mission_packages", std::vector<std::string>{});
    deadline_s_ = node->declare_parameter<double>("mission_timeout_s", 300.0);
    recovery_s_ = node->declare_parameter<double>("recovery_timeout_s", 65.0);
    finish_rpc_timeout_s_ = node->declare_parameter<double>("finish_rpc_timeout_s", 3.0);
    ready_wait_s_ = node->declare_parameter<double>("ready_wait_s", 4.5);
    if (!std::isfinite(ready_wait_s_) || ready_wait_s_ < 0.0 || ready_wait_s_ > kMaxReadyWaitS) {
      throw std::invalid_argument("ready_wait_s must be finite and within [0, 5]");
    }

    // The contract asks for 5 states a second.
    adapter_silence_s_ = node->declare_parameter<double>("adapter_silence_s", 3.0);
    if (!std::isfinite(adapter_silence_s_) || adapter_silence_s_ <= 0.0) {
      throw std::invalid_argument("adapter_silence_s must be finite and above 0");
    }
    low_.height = node->declare_parameter<double>("low_height", low_.height);
    low_.speed = node->declare_parameter<double>("low_speed", low_.speed);

    loadTypedParameters<double>(
      node, "mission_double_keys", "mission_double_values", double_values_);
    loadTypedParameters<std::string>(
      node, "mission_string_keys", "mission_string_values", string_values_);
    loadTypedParameters<bool>(node, "mission_bool_keys", "mission_bool_values", bool_values_);

    namespace topics = mission_executor::topics;
    pub_ = node->create_publisher<flight_interfaces::msg::MissionState>(
      topics::kMission, topics::kMissionQoS);
    state_group_ = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions state_sub_opts;
    state_sub_opts.callback_group = state_group_;
    sub_ = node->create_subscription<VehicleState>(
      topics::kState, topics::kFlightQoS,
      [this](VehicleState::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        state_ = *msg;
        seen_in_state_ = seen_in_state_ || (busy_ && state_.mission_id == id_);
        state_at_ = std::chrono::steady_clock::now();
        state_time_ = mission_executor::missionTime(*clock_);
        state_updates_.fetch_add(1, std::memory_order_release);
        maybePublishReadyLocked(state_at_);
        cv_.notify_all();
      },
      state_sub_opts);
    const auto action_status_topic = rclcpp::expand_topic_or_service_name(
                                       node->get_parameter("action_name").as_string(),
                                       node->get_name(), node->get_namespace(), false) +
                                     "/_action/status";
    status_sub_ = node->create_subscription<action_msgs::msg::GoalStatusArray>(
      action_status_topic, topics::kStatusQoS,
      [this](action_msgs::msg::GoalStatusArray::ConstSharedPtr msg) {
        if (!busy_.load()) {
          return;
        }
        for (const auto & entry : msg->status_list) {
          if (entry.status == action_msgs::msg::GoalStatus::STATUS_CANCELING) {
            {
              std::lock_guard<std::mutex> lock(mutex_);
              cancel_requested_ = true;
            }
            cv_.notify_all();
            return;
          }
        }
      },
      state_sub_opts);
    // Use the default callback group so registration, this check and goals are serialized.
    ready_timer_ = node->create_wall_timer(20ms, [this] {
      if (shutting_down_.load()) {
        ready_timer_->cancel();
        return;
      }
      if (hasMissionTree()) {
        std::lock_guard<std::mutex> lock(mutex_);
        trees_loaded_ = true;
        ready_timer_->cancel();
        maybePublishReadyLocked(std::chrono::steady_clock::now());
      }
    });
    // Advertise before execution so pre-existing observers discover the endpoint
    // before the first tick. The per-run logger owns identity, not endpoint lifetime.
    transitions_ = node->create_publisher<flight_interfaces::msg::BTTransition>(
      topics::kTransitions, topics::kTransitionQoS);
    client_group_ = node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    end_ =
      node->create_client<EndMission>("flight/end_mission", rclcpp::ServicesQoS(), client_group_);
    progress_ = node->create_publisher<MissionProgress>(topics::kProgress, topics::kFlightQoS);
  }

  ~MissionExecutor() override { shutdown(); }

  /// Loads the mission from its packages and checks it. Call it once, before the node is spun.
  /// Throws MissionError when the mission must not fly.
  void loadMission()
  {
    const auto limits =
      node()->declare_parameter<std::vector<double>>("takeoff_limits", std::vector<double>{});
    std::optional<mission_executor::TakeoffLimits> takeoff;
    if (!limits.empty()) {
      if (limits.size() != 3) {
        throw mission_executor::MissionError("takeoff_limits needs three vehicle values");
      }
      takeoff = mission_executor::TakeoffLimits{limits[0], limits[1], limits[2]};
    }
    const auto unchecked = refusal(node()->get_parameters({"plugins", "behavior_trees"}));
    if (!unchecked.empty()) {
      throw mission_executor::MissionError(unchecked);
    }
    // ROS says nothing about a parameter that nobody declares, such as a misspelled number.
    for (const auto & given : node()->get_node_parameters_interface()->get_parameter_overrides()) {
      if (!node()->has_parameter(given.first) && given.first.rfind("qos_overrides.", 0) != 0) {
        throw mission_executor::MissionError("unknown parameter: " + given.first);
      }
    }
    RCLCPP_INFO(node()->get_logger(), "runs with: adapter_silence_s %g", adapter_silence_s_);
    on_set_parameters_ = node()->add_on_set_parameters_callback([](const auto & parameters) {
      rcl_interfaces::msg::SetParametersResult result;
      result.reason = refusal(parameters);
      result.successful = result.reason.empty();
      return result;
    });
    BT::RosNodeParams params(node());
    params.server_timeout = params.wait_for_server_timeout =
      std::chrono::milliseconds(node()->get_parameter("ros_plugins_timeout").as_int());
    auto loader =
      std::make_unique<mission_executor::MissionLoader>(packages_, mission_, factory(), params);
    loader->registerTrees(factory());
    loader->check(factory(), [this](BT::Blackboard & board) { setMissionValues(board); }, takeoff);
    loader_ = std::move(loader);
    // hasMissionTree() must stay false until the server has registered them itself.
    factory().clearRegisteredBehaviorTrees();
  }

  void shutdown()
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!shutting_down_) {
        stopped_at_ = std::chrono::steady_clock::now();
      }
      shutting_down_ = true;
      if (ready_timer_) {
        ready_timer_->cancel();
      }
      cv_.notify_all();
    }
    stopAndJoin();
  }

protected:
  uint64_t stateUpdateCount() const { return state_updates_.load(std::memory_order_acquire); }

  // Runs when the node starts to spin, and again after a parameter of the server changed. The
  // server drops its trees first, but keeps the nodes.
  void registerNodesIntoFactory(BT::BehaviorTreeFactory & factory) override
  {
    if (loader_) {
      loader_->registerTrees(factory);
    }
  }

  bool onGoalReceived(const std::string & name, const std::string & payload) override
  {
    if (name != mission_ || !payload.empty()) {
      RCLCPP_WARN(
        node()->get_logger(), "Rejecting goal name=%s expected=%s payload_empty=%d", name.c_str(),
        mission_.c_str(), payload.empty() ? 1 : 0);
      return false;
    }
    std::unique_lock<std::mutex> lock(mutex_);
    // Never wait for registration here: its one-shot timer shares this callback group.
    if (!trees_loaded_ && hasMissionTree()) {
      trees_loaded_ = true;
      if (ready_timer_) {
        ready_timer_->cancel();
      }
    }
    using namespace std::chrono_literals;
    const auto decided = [this] {
      const auto t = std::chrono::steady_clock::now();
      return !trees_loaded_ || !rclcpp::ok() || shutting_down_.load() || busy_ ||
             isReadyToAskLocked(t) || isFlightBlockedLocked(t);
    };
    const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::duration<double>(ready_wait_s_);
    while (!decided() && std::chrono::steady_clock::now() < deadline) {
      cv_.wait_for(lock, 50ms, decided);
    }
    const auto now = std::chrono::steady_clock::now();
    if (
      !trees_loaded_ || !rclcpp::ok() || shutting_down_.load() || busy_ ||
      !isLandedAndIdleLocked(now)) {
      const long long state_age_ms =
        state_at_ == std::chrono::steady_clock::time_point{}
          ? -1
          : std::chrono::duration_cast<std::chrono::milliseconds>(now - state_at_).count();
      RCLCPP_WARN(
        node()->get_logger(),
        "Rejecting goal name=%s shutting_down=%d busy=%d trees_loaded=%d clock_runs=%d "
        "state_age_ms=%lld phase=%d "
        "ground=%d mission=%s not_ready=%s",
        name.c_str(), shutting_down_.load() ? 1 : 0, busy_.load() ? 1 : 0, trees_loaded_ ? 1 : 0,
        clockRuns() ? 1 : 0, state_age_ms, state_.phase, state_.ground, state_.mission_id.c_str(),
        state_.not_ready_reason.c_str());
      return false;
    }
    // A random ID cannot repeat after a reboot, unlike one made from a clock.
    id_ = "run-" + boost::uuids::to_string(boost::uuids::random_generator()());
    busy_ = true;
    ever_admitted_ = true;
    seen_in_state_ = false;
    stop_reason_.clear();
    stop_code_ = FlightCode::OK;
    preflight_error_.clear();
    cancel_requested_ = false;
    stopped_ = false;
    ending_.reset();
    completed_ticks_ = 0;
    flight_ = std::make_shared<FlightMission>(id_, low_);
    FlightMission::share(flight_, *globalBlackboard());
    mission_time_.restart();
    publish("accepted", "creating the tree");
    return true;
  }

  void onTreeCreated(BT::Tree & tree) override
  {
    setMissionValues(*tree.rootBlackboard());
    struct Server
    {
      std::string label;
      std::vector<std::string> services;
    };
    std::vector<Server> servers;
    BT::applyRecursiveVisitor(tree.rootNode(), [&](const BT::TreeNode * item) {
      const auto * manifest = item->config().manifest;
      for (const bool is_action : {true, false}) {
        const char * port = is_action ? "action_name" : "service_name";
        if (!manifest || manifest->ports.count(port) == 0) {
          continue;
        }
        const auto value = item->getInput<std::string>(port);
        if (!value || value->empty()) {
          const auto & written = item->config().input_ports;
          const auto entry = written.find(port);
          preflight_error_ = "server name not known before takeoff: " + item->name() + " (" + port +
                             "=\"" + (entry == written.end() ? "" : entry->second) +
                             "\"); check the spelling, or write the name in the tree or as a " +
                             "mission parameter";
          continue;
        }
        Server server{item->name() + " (" + *value + ")", {}};
        const auto kinds =
          is_action
            ? std::vector<
                std::string>{"/_action/send_goal", "/_action/cancel_goal", "/_action/get_result"}
            : std::vector<std::string>{""};
        for (const auto & kind : kinds) {
          server.services.push_back(
            node()->get_node_base_interface()->resolve_topic_or_service_name(*value + kind, true));
        }
        servers.push_back(std::move(server));
      }
    });
    const auto server_deadline =
      std::chrono::steady_clock::now() +
      std::chrono::milliseconds(node()->get_parameter("ros_plugins_timeout").as_int());
    while (preflight_error_.empty() && !stopping() && !cancelRequested()) {
      std::vector<std::string> missing;
      for (const auto & server : servers) {
        const bool ready = std::all_of(
          server.services.begin(), server.services.end(),
          [this](const std::string & name) { return node()->count_services(name) > 0; });
        if (!ready && std::find(missing.begin(), missing.end(), server.label) == missing.end()) {
          missing.push_back(server.label);
        }
      }
      if (missing.empty()) {
        break;
      }
      const auto now = std::chrono::steady_clock::now();
      if (now >= server_deadline) {
        std::string list;
        for (const auto & item : missing) {
          list += (list.empty() ? "" : ", ") + item;
        }
        preflight_error_ = "missing server before takeoff: " + list +
                           (missing.size() == 1 ? " is not available" : " are not available") +
                           "; check that the server is running and the name in the tree is right";
        break;
      }
      const auto step = std::min(
        std::chrono::steady_clock::duration(std::chrono::milliseconds(50)), server_deadline - now);
      std::unique_lock<std::mutex> lock(mutex_);
      cv_.wait_for(lock, step, [this] { return stopping() || cancel_requested_; });
    }
    // onLoopAfterTick() is too late for a tick that begins after the deadline: it could still
    // start a new motion. Stop the tree instead of ticking it.
    tree.rootNode()->setPreTickFunction([this](BT::TreeNode & root) {
      if (!preflight_error_.empty()) {
        return BT::NodeStatus::FAILURE;
      }
      if (mission_time_.seconds() <= deadline_s_) {
        return BT::NodeStatus::IDLE;
      }
      root.haltNode();
      return BT::NodeStatus::FAILURE;
    });
    if (tick_timer_) {
      std::lock_guard<std::mutex> lock(mutex_);
      tick_due_ = false;
      tick_timer_->reset();
    }
    logger_ =
      std::make_unique<TransitionLogger>(tree, node(), transitions_, id_, treeName(), flight_);
    publish("running", "tree created");
  }

  // Limits are compared so that not-a-number means that the time is over, here and above.
  std::optional<BT::NodeStatus> onLoopAfterTick(BT::NodeStatus status) override
  {
    // The sign of life. It comes from here, and never from a timer, so that a tree that hangs in a
    // tick goes silent and the adapter lands the drone.
    ++completed_ticks_;
    publishProgress();

    stop_reason_ = !(mission_time_.seconds() <= deadline_s_) ? std::string("mission timeout")
                   : !preflight_error_.empty()               ? preflight_error_
                                                             : whyMissionIsOver();
    // The adapter has the last word on whether a finished tree is a completed mission.
    stopped_ = !stop_reason_.empty() ||
               (status == BT::NodeStatus::SUCCESS && !endMission(true, "the tree finished"));
    if (tick_timer_ && !stopped_) {
      // Wait between ticks on the tree's own thread. Wake the server past its wall-clock sleep.
      if (status == BT::NodeStatus::RUNNING) {
        waitForTick();
        // Not once more after a stop: the server may not know of it yet.
        stopped_ = !stop_reason_.empty() || (shutting_down_.load() && rclcpp::ok());
      }
      tree().rootNode()->emitWakeUpSignal();
    }
    return stopped_ ? std::optional(BT::NodeStatus::FAILURE) : std::nullopt;
  }

  std::optional<std::string> onTreeExecutionCompleted(BT::NodeStatus status, bool halted) override
  {
    // The base class also halts the tree when onLoopAfterTick() stops the mission.
    const bool cancelled = halted && !stopped_;
    if (shutting_down_.load() && stop_reason_.empty()) {
      stop_reason_ = "the mission program was stopped";
    }
    // The base class calls this while it handles what the tree threw.
    if (const auto error = std::current_exception()) {
      try {
        std::rethrow_exception(error);
      } catch (const std::exception & thrown) {
        stop_reason_ = std::string("the tree threw an error: ") + thrown.what();
      }
    }
    if (!ending_) {
      // The tree gave up its last goal after its last tick. The tick is an old one, so this is no
      // sign of life.
      publishProgress();
      endMission(false, cancelled ? "mission cancelled" : whyItFailed());
    }
    const bool succeeded = status == BT::NodeStatus::SUCCESS && !cancelled;
    std::string detail = *ending_ == Ending::kNotBegun ? "the mission had not begun"
                         : *ending_ == Ending::kDown
                           ? "landed and disarmed confirmed"
                           : "landing and disarming not confirmed; inspect /flight/state";
    if (!succeeded) {
      detail = whyItFailed(cancelled) + "; " + detail;
    }
    logger_.reset();
    std::lock_guard<std::mutex> lock(mutex_);
    publish(
      *ending_ == Ending::kUnconfirmed ? "recovery_unconfirmed"
      : cancelled                      ? "cancelled"
      : succeeded                      ? "succeeded"
                                       : "failed",
      detail);
    busy_ = false;
    // ExecuteTree returns this string to the requesting goal UUID, including
    // cancellation before the first feedback. Keep the runtime-owned ID.
    return id_ + " " + detail;
  }

  std::optional<std::string> onLoopFeedback() override { return id_ + " running " + treeName(); }

private:
  // The server would load these directories itself, without any of the checks.
  static std::string refusal(const std::vector<rclcpp::Parameter> & parameters)
  {
    for (const auto & parameter : parameters) {
      const auto & name = parameter.get_name();
      if (
        (name == "plugins" || name == "behavior_trees") &&
        parameter.get_type() == rclcpp::ParameterType::PARAMETER_STRING_ARRAY &&
        !parameter.as_string_array().empty()) {
        return "parameter " + name + " is not used: list packages in mission_packages";
      }
    }
    return "";
  }

  void setMissionValues(BT::Blackboard & board) const
  {
    for (const auto & [key, value] : double_values_) {
      board.set(key, value);
    }
    for (const auto & [key, value] : string_values_) {
      board.set(key, value);
    }
    for (const auto & [key, value] : bool_values_) {
      board.set(key, value);
    }
  }

  template <typename T>
  void loadTypedParameters(
    const rclcpp::Node::SharedPtr & node, const std::string & keys_param,
    const std::string & values_param, std::vector<std::pair<std::string, T>> & out)
  {
    const auto keys =
      node->declare_parameter<std::vector<std::string>>(keys_param, std::vector<std::string>{});
    const auto values = node->declare_parameter<std::vector<T>>(values_param, std::vector<T>{});
    if (keys.size() != values.size()) {
      throw std::invalid_argument(
        keys_param + " and " + values_param + " must have matching lengths");
    }
    for (size_t i = 0; i < keys.size(); ++i) {
      if (keys[i].empty()) {
        throw std::invalid_argument("A mission parameter in " + keys_param + " has no name");
      }
      out.emplace_back(keys[i], static_cast<T>(values[i]));
    }
  }

  bool stopping() const { return shutting_down_.load() || !rclcpp::ok(); }

  bool cancelRequested()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return cancel_requested_;
  }

  /// The program was asked to stop, and there is no time for another try.
  bool isTooLate() const
  {
    return !rclcpp::ok() || (shutting_down_.load() &&
                             std::chrono::steady_clock::now() - stopped_at_ > kLastWord - kLastTry);
  }

  void publishProgress()
  {
    MissionProgress progress;
    progress.header.stamp = node()->now();
    progress.mission_id = id_;
    progress.completed_ticks = completed_ticks_;
    progress.cancelled_through = flight_->cancelled_through;
    progress_->publish(progress);
  }

  /// Waits for the simulator's next tick. The mission can also end while its clock stands still.
  void waitForTick()
  {
    while (stop_reason_.empty()) {
      {
        std::unique_lock<std::mutex> lock(mutex_);
        if (cv_.wait_for(lock, std::chrono::milliseconds(50), [this] {
              return tick_due_ || stopping() || cancel_requested_;
            })) {
          tick_due_ = false;  // never replay missed ticks
          return;
        }
      }
      mission_time_.seconds();  // notice a clock reset even between ticks
      stop_reason_ = whyMissionIsOver();
    }
  }

  /// Why the mission cannot go on although the tree still runs, or an empty string.
  std::string whyMissionIsOver()
  {
    std::unique_lock<std::mutex> lock(mutex_);
    if (flight_->begin != FlightMission::Begin::kAccepted && !seen_in_state_) {
      return "";
    }
    // Perhaps this program itself was frozen, and what the adapter said meanwhile still waits to be read.
    if (!cv_.wait_for(lock, kReadUp, [this] {
          return stopping() || isFreshLocked(std::chrono::steady_clock::now());
        })) {
      return "the flight adapter has gone silent";
    }
    const bool current = state_.mission_id == id_;
    if (state_.last_mission_id == id_ || (current && state_.mission_ending)) {
      stop_code_ = current ? state_.mission_ending_code : state_.last_mission_code;
      return "the flight adapter ended the mission: " + state_.detail;
    }
    if (seen_in_state_ && !current) {
      return "the flight adapter no longer knows this mission";
    }
    return "";
  }

  std::string whyItFailed(bool cancelled = false)
  {
    // Read again after recovery, even if EndMission never answered. A pilot can take over
    // during the landing, and the controller can change again without changing the cause.
    std::lock_guard<std::mutex> lock(mutex_);
    const int code = state_.last_mission_id == id_ ? state_.last_mission_code
                     : state_.mission_id == id_ && state_.mission_ending
                       ? state_.mission_ending_code
                       : FlightCode::OK;
    // MISSION_ENDED just echoes our own request. Keep an action's more specific detail
    // for the same code and retain a different failure that led to recovery.
    if (code != FlightCode::OK && code != FlightCode::MISSION_ENDED) {
      const auto adapter = "the flight adapter ended the mission: " + state_.detail;
      const auto reason = FlightMission::formatCause({0, code, adapter});
      if (cancelled) {
        return "mission cancelled; " + reason;
      }
      if (flight_->cause) {
        const auto cause = FlightMission::formatCause(*flight_->cause);
        return flight_->cause->code == code ? cause : reason + "; before that: " + cause;
      }
      // The adapter may only find the words for the same ending once the drone is down.
      return stop_reason_.empty() || stop_code_ == code ? reason
                                                        : reason + "; before that: " + stop_reason_;
    }
    if (cancelled) {
      return "mission cancelled";
    }
    if (flight_->cause) {
      const auto cause = FlightMission::formatCause(*flight_->cause);
      if (flight_->cause->condition) {
        return (stop_reason_.empty() ? "the tree failed" : stop_reason_) +
               "; last condition not met: " + cause;
      }
      if (stop_reason_.empty() || FlightMission::isOver(flight_->cause->code)) {
        return cause;
      }
      return stop_reason_ + "; before that: " + cause;
    }
    return stop_reason_.empty() ? "the tree failed" : stop_reason_;
  }

  enum class Ending { kNotBegun, kDown, kUnconfirmed };

  /// Tells the adapter that the mission is over, and waits until the drone is down. Returns
  /// whether that is the end that was asked for. The only place that sends EndMission.
  bool endMission(bool completed, const std::string & reason)
  {
    using namespace std::chrono_literals;
    using Begin = FlightMission::Begin;
    if (flight_->begin == Begin::kNotSent || flight_->begin == Begin::kRefused) {
      ending_ = Ending::kNotBegun;
      return completed;
    }
    ending_ = Ending::kUnconfirmed;
    mission_executor::MissionTimer recovery(node()->get_clock());
    // The limit counts flight time. If the simulator's clock stands still for as long, that is the end too.
    double counted = 0.0;
    auto moved_at = std::chrono::steady_clock::now();
    const auto time_is_up = [&] {
      const auto now = std::chrono::steady_clock::now();
      if (recovery.seconds() > counted) {
        counted = recovery.seconds();
        moved_at = now;
      }
      return counted >= recovery_s_ || now - moved_at >= std::chrono::duration<double>(recovery_s_);
    };
    auto request = std::make_shared<EndMission::Request>();
    request->mission_id = id_;
    request->completed = completed;
    request->reason = reason;
    publish("recovering", "confirming landed and disarmed");
    // Asking again is safe, so go on until there is an answer.
    EndMission::Response::SharedPtr reply;
    while (!(reply = askToEnd(request))) {
      if (isTooLate() || time_is_up()) {
        return false;
      }
    }
    const auto states_before = stateUpdateCount();
    std::unique_lock<std::mutex> lock(mutex_);
    const auto down = [this, &reply, states_before] {
      // A state from before the mission says nothing about its end. An adapter that does not know
      // the mission will never name it, so there a state after its answer has to do.
      const bool newer = seen_in_state_ || state_.last_mission_id == id_ ||
                         (!reply->accepted && stateUpdateCount() > states_before);
      return newer && isFreshLocked(std::chrono::steady_clock::now()) && state_.mission_id != id_ &&
             state_.ground != VehicleState::GROUND_UNKNOWN;
    };
    while (!down()) {
      if (stopping() || time_is_up()) {
        return false;
      }
      cv_.wait_for(lock, 50ms);
    }
    ending_ = Ending::kDown;
    if (state_.last_mission_id != id_) {
      if (stop_reason_.empty() && flight_->begin == Begin::kAccepted) {
        stop_reason_ = "the flight adapter no longer knows this mission";
      }
      return false;
    }
    const int code = state_.last_mission_code;
    if (code != (completed ? FlightCode::OK : FlightCode::MISSION_ENDED)) {
      if (!flight_->cause && code == FlightCode::MISSION_ENDED) {
        flight_->failed(0, code, "the flight adapter ended the mission: " + state_.detail);
      }
      return false;
    }
    return completed;
  }

  /// One try. Null without an answer in time.
  EndMission::Response::SharedPtr askToEnd(const EndMission::Request::SharedPtr & request)
  {
    using namespace std::chrono_literals;
    if (!end_->service_is_ready()) {
      // edra: allow EDRA004 -- runs on TreeExecutionServer's own thread, and endMission() limits how often
      std::this_thread::sleep_for(50ms);
      return nullptr;
    }
    auto pending = end_->async_send_request(request);
    const auto sent_at = std::chrono::steady_clock::now();
    while (pending.wait_for(50ms) != std::future_status::ready) {
      const auto limit = stopping() ? std::chrono::duration<double>(kLastTry)
                                    : std::chrono::duration<double>(finish_rpc_timeout_s_);
      if (std::chrono::steady_clock::now() - sent_at >= limit) {
        end_->remove_pending_request(pending);
        return nullptr;
      }
    }
    return pending.get();
  }

  // Only the default callback group may inspect the factory, never state_group_.
  bool hasMissionTree()
  {
    const auto trees = factory().registeredBehaviorTrees();
    return std::find(trees.begin(), trees.end(), mission_) != trees.end();
  }

  void maybePublishReadyLocked(std::chrono::steady_clock::time_point now)
  {
    if (
      trees_loaded_ && !shutting_down_.load() && !busy_ && !ever_admitted_ && !ready_announced_ &&
      isReadyToAskLocked(now)) {
      ready_announced_ = true;
      publish("ready", "ready for mission");
    }
  }

  /// Simulated time is 0 until the first message on /clock arrives.
  bool clockRuns() const { return mission_executor::missionTime(*clock_) > 0; }

  bool isFreshLocked(std::chrono::steady_clock::time_point now) const
  {
    const auto age = mission_executor::missionTime(*clock_) - state_time_;
    return age >= 0 && age * 1e-9 <= adapter_silence_s_ &&
           state_at_ != std::chrono::steady_clock::time_point{} &&
           now - state_at_ <= std::chrono::duration<double>(adapter_silence_s_);
  }

  /// Enough to ask for a mission. If the drone is still not ready, the adapter's answer to
  /// BeginMission says why. The tree ticks on the simulator's clock: before that is heard, a
  /// mission would stand still and send no progress, and the adapter would end it.
  bool isLandedAndIdleLocked(std::chrono::steady_clock::time_point now) const
  {
    return clockRuns() && isFreshLocked(now) && state_.phase == VehicleState::PHASE_IDLE &&
           state_.ground != VehicleState::GROUND_UNKNOWN;
  }

  /// The drone can be prepared, or waiting for that is useless: nothing is missing that comes by
  /// itself. Then the adapter must be asked, because that is what clears an old arm command.
  /// tools/run_mission.py has the same rule.
  bool isReadyToAskLocked(std::chrono::steady_clock::time_point now) const
  {
    return isLandedAndIdleLocked(now) &&
           (state_.ground == VehicleState::GROUND_CAN_BE_PREPARED ||
            (state_.px4_connected && state_.position_valid && state_.heading_valid));
  }

  bool isFlightBlockedLocked(std::chrono::steady_clock::time_point now) const
  {
    return isFreshLocked(now) && !state_.mission_id.empty();
  }

  void publish(const std::string & state, const std::string & detail)
  {
    flight_interfaces::msg::MissionState msg;
    msg.header.stamp = node()->now();
    msg.mission_id = id_;
    msg.mission = mission_;
    msg.state = state;
    msg.detail = detail;
    pub_->publish(msg);
  }

  std::atomic<bool> busy_{false};
  std::atomic<bool> shutting_down_{false};
  std::chrono::steady_clock::time_point stopped_at_;  ///< written before shutting_down_ is set
  std::atomic<uint64_t> state_updates_{0};
  std::string id_, mission_;
  std::vector<std::string> packages_;
  std::unique_ptr<mission_executor::MissionLoader> loader_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr on_set_parameters_;
  double deadline_s_{300.0}, recovery_s_{65.0}, finish_rpc_timeout_s_{3.0}, ready_wait_s_{4.5};
  double adapter_silence_s_{3.0};
  mission_executor::LowFlight low_;
  std::vector<std::pair<std::string, double>> double_values_;
  std::vector<std::pair<std::string, std::string>> string_values_;
  std::vector<std::pair<std::string, bool>> bool_values_;
  rclcpp::Clock::SharedPtr clock_;
  mission_executor::MissionTimer mission_time_;
  int64_t state_time_{0};
  rclcpp::TimerBase::SharedPtr tick_timer_;
  bool tick_due_{false};
  std::chrono::steady_clock::time_point state_at_;
  std::mutex mutex_;
  std::condition_variable cv_;
  VehicleState state_;
  bool seen_in_state_{false};  ///< the adapter has said that it runs our mission
  bool trees_loaded_{false};
  bool ever_admitted_{false};
  bool ready_announced_{false};
  rclcpp::TimerBase::SharedPtr ready_timer_;
  std::shared_ptr<FlightMission> flight_;
  uint32_t completed_ticks_{0};
  bool cancel_requested_{false};
  std::string preflight_error_;
  bool stopped_{false};      ///< by onLoopAfterTick()
  std::string stop_reason_;  ///< other than a failed node
  int stop_code_ = 0;        ///< the adapter's, if it gave the stop reason
  std::optional<Ending> ending_;
  std::unique_ptr<TransitionLogger> logger_;
  rclcpp::CallbackGroup::SharedPtr state_group_;
  rclcpp::Subscription<VehicleState>::SharedPtr sub_;
  rclcpp::Subscription<action_msgs::msg::GoalStatusArray>::SharedPtr status_sub_;
  rclcpp::Publisher<flight_interfaces::msg::MissionState>::SharedPtr pub_;
  rclcpp::Publisher<flight_interfaces::msg::BTTransition>::SharedPtr transitions_;
  rclcpp::CallbackGroup::SharedPtr client_group_;
  rclcpp::Client<EndMission>::SharedPtr end_;
  rclcpp::Publisher<MissionProgress>::SharedPtr progress_;
};
