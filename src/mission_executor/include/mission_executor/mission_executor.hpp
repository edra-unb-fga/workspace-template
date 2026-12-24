#pragma once

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <boost/uuid/random_generator.hpp>
#include <boost/uuid/uuid_io.hpp>
#include <behaviortree_cpp/loggers/abstract_logger.h>
#include <behaviortree_ros2/tree_execution_server.hpp>
#include <flight_interfaces/msg/bt_transition.hpp>
#include <flight_interfaces/msg/flight_state.hpp>
#include <flight_interfaces/msg/mission_state.hpp>
#include <flight_interfaces/srv/finish_execution.hpp>

#include "mission_executor/mission_loader.hpp"
#include "mission_executor/mission_timer.hpp"

class TransitionLogger : public BT::StatusChangeLogger
{
public:
  TransitionLogger(
    const BT::Tree & tree, rclcpp::Node::SharedPtr node,
    rclcpp::Publisher<flight_interfaces::msg::BTTransition>::SharedPtr publisher, std::string id,
    std::string name)
  : StatusChangeLogger(tree.rootNode()),
    node_(std::move(node)),
    id_(std::move(id)),
    tree_(std::move(name)),
    pub_(std::move(publisher))
  {
  }

  void callback(
    BT::Duration, const BT::TreeNode & node, BT::NodeStatus previous,
    BT::NodeStatus current) override
  {
    // The node reports RUNNING no later than in the tick that sends Begin.
    // Once observed, even a missing service response may hide a reservation.
    if (node.registrationName() == "BeginExecution" && current == BT::NodeStatus::RUNNING) {
      begin_started_ = true;
    }
    flight_interfaces::msg::BTTransition msg;
    msg.header.stamp = node_->now();
    msg.execution_id = id_;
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

  bool beginStarted() const { return begin_started_; }

private:
  rclcpp::Node::SharedPtr node_;
  bool begin_started_{false};
  std::string id_, tree_;
  rclcpp::Publisher<flight_interfaces::msg::BTTransition>::SharedPtr pub_;
};

class MissionExecutor : public BT::TreeExecutionServer
{
public:
  using FlightState = flight_interfaces::msg::FlightState;
  using FinishSrv = flight_interfaces::srv::FinishExecution;
  // Stays below tools/scenario.py's MISSION_GOAL_ACCEPT_TIMEOUT_S (10s) so
  // onGoalReceived never outlives client acceptance or starves serialized cancel.
  static constexpr double kMaxReadyWaitS = 5.0;

  explicit MissionExecutor(const rclcpp::Node::SharedPtr & node)
  : TreeExecutionServer(node), mission_time_(node->get_clock())
  {
    using namespace std::chrono_literals;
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

    loadTypedParameters<double>(
      node, "mission_double_keys", "mission_double_values", double_values_);
    loadTypedParameters<std::string>(
      node, "mission_string_keys", "mission_string_values", string_values_);
    loadTypedParameters<bool>(node, "mission_bool_keys", "mission_bool_values", bool_values_);

    pub_ = node->create_publisher<flight_interfaces::msg::MissionState>(
      "/mission/state", rclcpp::QoS(1).transient_local());
    state_group_ = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions state_sub_opts;
    state_sub_opts.callback_group = state_group_;
    sub_ = node->create_subscription<FlightState>(
      "/flight/state", 10,
      [this](FlightState::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        state_ = *msg;
        state_at_ = std::chrono::steady_clock::now();
        state_updates_.fetch_add(1, std::memory_order_release);
        maybePublishReadyLocked(state_at_);
        cv_.notify_all();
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
    transitions_ =
      node->create_publisher<flight_interfaces::msg::BTTransition>("/mission/transitions", 100);
    client_group_ = node->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    finish_ = node->create_client<FinishSrv>(
      "/flight/finish_execution", rclcpp::ServicesQoS(), client_group_);
  }

  ~MissionExecutor() override { shutdown(); }

  /// Loads the mission from its packages and checks it. Call it once, before the node is spun.
  /// Throws MissionError when the mission must not fly.
  void loadMission()
  {
    const auto unchecked = refusal(node()->get_parameters({"plugins", "behavior_trees"}));
    if (!unchecked.empty()) {
      throw mission_executor::MissionError(unchecked);
    }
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
    loader->check(factory(), [this](BT::Blackboard & board) { setMissionValues(board, "check"); });
    loader_ = std::move(loader);
    // hasMissionTree() must stay false until the server has registered them itself.
    factory().clearRegisteredBehaviorTrees();
  }

  void shutdown()
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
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
    if (!loader_) {
      return;
    }
    try {
      loader_->registerTrees(factory);
    } catch (const mission_executor::MissionError & error) {
      // A file changed since the check. This can run in the thread of a goal, which then fails.
      RCLCPP_ERROR(node()->get_logger(), "%s", error.what());
      factory.clearRegisteredBehaviorTrees();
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
    auto now = std::chrono::steady_clock::now();
    using namespace std::chrono_literals;
    if (
      trees_loaded_ && rclcpp::ok() && !shutting_down_.load() && !busy_ &&
      !isFlightReadyLocked(now) && !isFlightBlockedLocked(now) && ready_wait_s_ > 0.0) {
      const auto deadline = now + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                    std::chrono::duration<double>(ready_wait_s_));
      while (rclcpp::ok() && !shutting_down_.load() && !busy_ && !isFlightReadyLocked(now) &&
             !isFlightBlockedLocked(now) && now < deadline) {
        const auto slice_end = std::min(deadline, now + 50ms);
        cv_.wait_until(lock, slice_end, [this] {
          const auto t = std::chrono::steady_clock::now();
          return !rclcpp::ok() || shutting_down_.load() || busy_ || isFlightReadyLocked(t) ||
                 isFlightBlockedLocked(t);
        });
        now = std::chrono::steady_clock::now();
      }
    }
    if (
      !trees_loaded_ || !rclcpp::ok() || shutting_down_.load() || busy_ ||
      !isFlightReadyLocked(now)) {
      const long long state_age_ms =
        state_at_ == std::chrono::steady_clock::time_point{}
          ? -1
          : std::chrono::duration_cast<std::chrono::milliseconds>(now - state_at_).count();
      RCLCPP_WARN(
        node()->get_logger(),
        "Rejecting goal name=%s shutting_down=%d busy=%d ready=%d active=%d recovering=%d fault=%d "
        "trees_loaded=%d state_age_ms=%lld",
        name.c_str(), shutting_down_.load() ? 1 : 0, busy_.load() ? 1 : 0, state_.ready ? 1 : 0,
        state_.active ? 1 : 0, state_.recovering ? 1 : 0, state_.fault ? 1 : 0,
        trees_loaded_ ? 1 : 0, state_age_ms);
      return false;
    }
    // A random ID cannot repeat after a reboot, unlike one made from a clock.
    id_ = "run-" + boost::uuids::to_string(boost::uuids::random_generator()());
    busy_ = true;
    ever_admitted_ = true;
    forced_abort_ = false;
    forced_abort_reason_.clear();
    finalized_ = false;
    initial_finish_sent_ = false;
    initial_finish_timed_out_ = false;
    initial_finish_accepted_ = false;
    initial_finish_safe_ = false;
    initial_finish_status_ = FinishSrv::Response::STATUS_REJECTED;
    final_detail_.clear();
    mission_time_.restart();
    publish("accepted", "checking execution ownership");
    return true;
  }

  void onTreeCreated(BT::Tree & tree) override
  {
    setMissionValues(*tree.rootBlackboard(), id_);
    // onLoopAfterTick() is too late for a tick that begins after the deadline: it could still
    // start a new motion. Stop the tree instead of ticking it.
    tree.rootNode()->setPreTickFunction([this](BT::TreeNode & root) {
      if (mission_time_.seconds() <= deadline_s_) {
        return BT::NodeStatus::IDLE;
      }
      root.haltNode();
      return BT::NodeStatus::FAILURE;
    });
    logger_ = std::make_unique<TransitionLogger>(tree, node(), transitions_, id_, treeName());
    publish("running", "tree created");
  }

  // Limits are compared so that not-a-number means that the time is over, here and above.
  std::optional<BT::NodeStatus> onLoopAfterTick(BT::NodeStatus status) override
  {
    using namespace std::chrono_literals;
    if (!(mission_time_.seconds() <= deadline_s_)) {
      forced_abort_ = true;
      forced_abort_reason_ = "mission timeout";
      return BT::NodeStatus::FAILURE;
    }
    if (status == BT::NodeStatus::SUCCESS) {
      auto call = callFinishExecution(true, "tree finished", 500ms);
      if (call.kind == FinishCallResult::Kind::kNotSent) {
        RCLCPP_WARN(
          node()->get_logger(), "Execution %s: completion service unavailable", id_.c_str());
        forced_abort_ = true;
        forced_abort_reason_ = "completion service unavailable";
        return BT::NodeStatus::FAILURE;
      }
      if (call.kind == FinishCallResult::Kind::kTimedOut) {
        RCLCPP_WARN(
          node()->get_logger(), "Execution %s: completion service deadline expired", id_.c_str());
        initial_finish_sent_ = true;
        initial_finish_timed_out_ = true;
        forced_abort_ = true;
        forced_abort_reason_ = "completion service deadline expired";
        return BT::NodeStatus::FAILURE;
      }
      const auto & reply = *call.response;
      initial_finish_sent_ = true;
      initial_finish_timed_out_ = false;
      initial_finish_accepted_ = reply.accepted;
      initial_finish_safe_ = reply.safe;
      initial_finish_status_ = reply.status;
      if (!reply.accepted || !reply.safe || reply.status != FinishSrv::Response::STATUS_RELEASED) {
        RCLCPP_WARN(
          node()->get_logger(), "Execution %s: completion accepted=%d safe=%d status=%u: %s",
          id_.c_str(), reply.accepted, reply.safe, reply.status, reply.message.c_str());
        forced_abort_ = true;
        forced_abort_reason_ =
          reply.message.empty() ? "mission finished before safe landing" : reply.message;
        return BT::NodeStatus::FAILURE;
      }
    }
    return std::nullopt;
  }

  std::optional<std::string> onTreeExecutionCompleted(
    BT::NodeStatus status, bool cancelled) override
  {
    const bool effective_cancelled = cancelled && !forced_abort_;
    const bool tree_succeeded =
      (status == BT::NodeStatus::SUCCESS) && !effective_cancelled && !forced_abort_;
    const std::string reason =
      forced_abort_ ? forced_abort_reason_
                    : (effective_cancelled ? "mission cancelled" : "mission completed or failed");
    const std::string detail = finalizeExecution(tree_succeeded, effective_cancelled, reason);
    logger_.reset();
    std::lock_guard<std::mutex> lock(mutex_);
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

  void setMissionValues(BT::Blackboard & board, const std::string & execution_id) const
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
    // Execution ID is runtime-owned and cannot be overridden by mission YAML parameters.
    board.set("execution_id", execution_id);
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
      if (keys[i].empty() || keys[i] == "execution_id") {
        throw std::invalid_argument("Invalid or reserved mission parameter key: " + keys[i]);
      }
      out.emplace_back(keys[i], static_cast<T>(values[i]));
    }
  }

  struct FinishCallResult
  {
    enum class Kind { kNotSent, kTimedOut, kResponded } kind{Kind::kNotSent};
    std::optional<FinishSrv::Response> response;
  };

  FinishCallResult callFinishExecution(
    bool success, const std::string & reason, std::chrono::milliseconds wait_service)
  {
    using namespace std::chrono_literals;
    // Explicit component shutdown stops admissions and long state waits.
    // A still-spinning ROS executor can service one bounded finish RPC.
    if (!rclcpp::ok()) {
      return {FinishCallResult::Kind::kNotSent, std::nullopt};
    }
    const auto srv_deadline = std::chrono::steady_clock::now() + wait_service;
    while (!finish_->service_is_ready()) {
      const auto now = std::chrono::steady_clock::now();
      if (shutting_down_.load() || !rclcpp::ok() || now >= srv_deadline) {
        return {FinishCallResult::Kind::kNotSent, std::nullopt};
      }
      const auto rem = std::chrono::duration_cast<std::chrono::milliseconds>(srv_deadline - now);
      // edra: allow EDRA004 -- runs on TreeExecutionServer completion thread, bounded by srv_deadline and shutting_down_
      std::this_thread::sleep_for(
        std::min<std::chrono::milliseconds>(50ms, std::max<std::chrono::milliseconds>(1ms, rem)));
    }
    auto req = std::make_shared<FinishSrv::Request>();
    req->execution_id = id_;
    req->success = success;
    req->reason = reason;
    auto pending = finish_->async_send_request(req);
    const auto sent_at = std::chrono::steady_clock::now();
    const auto rsp_deadline = sent_at + std::chrono::duration<double>(finish_rpc_timeout_s_);
    while (std::chrono::steady_clock::now() < rsp_deadline) {
      if (
        !rclcpp::ok() ||
        (shutting_down_.load() && std::chrono::steady_clock::now() - sent_at >= 500ms)) {
        finish_->remove_pending_request(pending);
        return {FinishCallResult::Kind::kNotSent, std::nullopt};
      }
      if (pending.wait_for(50ms) == std::future_status::ready) {
        return {FinishCallResult::Kind::kResponded, *pending.get()};
      }
    }
    finish_->remove_pending_request(pending);
    return {FinishCallResult::Kind::kTimedOut, std::nullopt};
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
      isFlightReadyLocked(now)) {
      ready_announced_ = true;
      publish("ready", "ready for mission");
    }
  }

  bool isFlightReadyLocked(std::chrono::steady_clock::time_point now) const
  {
    return state_at_ != std::chrono::steady_clock::time_point{} && state_.ready && !state_.active &&
           !state_.recovering && !state_.fault && (now - state_at_) <= std::chrono::seconds(3);
  }

  bool isFlightBlockedLocked(std::chrono::steady_clock::time_point now) const
  {
    return state_at_ != std::chrono::steady_clock::time_point{} &&
           (now - state_at_) <= std::chrono::seconds(3) &&
           (state_.active || state_.recovering || state_.fault);
  }

  bool isFreshReleasedLocked(const std::chrono::steady_clock::time_point & now) const
  {
    using namespace std::chrono_literals;
    return (now - state_at_) < 3s && state_.safe && state_.landed && !state_.armed &&
           !state_.active && !state_.recovering && !state_.fault && state_.execution_id.empty() &&
           state_.last_released_execution_id == id_;
  }

  std::string finalizeExecution(
    bool tree_succeeded, bool user_cancelled, const std::string & reason)
  {
    using namespace std::chrono_literals;
    if (finalized_) {
      return final_detail_;
    }
    finalized_ = true;

    if (user_cancelled && logger_ && !logger_->beginStarted() && !initial_finish_sent_) {
      final_detail_ = "cancelled before BeginExecution; no reservation";
      publish("cancelled", final_detail_);
      return final_detail_;
    }

    // An invalidated origin can reject a successful finish while physically
    // releasing the aircraft. onLoopAfterTick has already forced failure.
    if (
      initial_finish_sent_ && !initial_finish_timed_out_ && initial_finish_safe_ &&
      initial_finish_status_ == FinishSrv::Response::STATUS_RELEASED) {
      final_detail_ =
        initial_finish_accepted_ ? "landed and disarmed confirmed" : forced_abort_reason_;
      publish(
        tree_succeeded ? "succeeded" : (user_cancelled ? "cancelled" : "failed"), final_detail_);
      return final_detail_;
    }

    publish("recovering", "confirming landed and disarmed before releasing execution");

    bool confirmed = false;
    bool fatal_reject_or_unconfirmed = false;
    bool should_wait_on_state = false;

    if (initial_finish_sent_ && !initial_finish_timed_out_) {
      if (
        !initial_finish_accepted_ ||
        initial_finish_status_ == FinishSrv::Response::STATUS_REJECTED ||
        initial_finish_status_ == FinishSrv::Response::STATUS_UNCONFIRMED ||
        initial_finish_status_ == FinishSrv::Response::STATUS_RELEASED) {
        fatal_reject_or_unconfirmed = true;
      } else {
        should_wait_on_state = true;
      }
    } else {
      bool already_released = false;
      if (initial_finish_timed_out_) {
        std::lock_guard<std::mutex> lock(mutex_);
        already_released = isFreshReleasedLocked(std::chrono::steady_clock::now());
      }
      if (already_released) {
        confirmed = true;
      } else {
        auto call = callFinishExecution(false, reason, 2s);
        if (call.kind == FinishCallResult::Kind::kResponded) {
          const auto & reply = *call.response;
          const bool had_initial_timeout = initial_finish_timed_out_;
          initial_finish_sent_ = true;
          initial_finish_timed_out_ = false;
          initial_finish_accepted_ = reply.accepted;
          initial_finish_safe_ = reply.safe;
          initial_finish_status_ = reply.status;
          if (
            reply.accepted && reply.safe && reply.status == FinishSrv::Response::STATUS_RELEASED) {
            confirmed = true;
          } else if (reply.accepted && reply.status == FinishSrv::Response::STATUS_RECOVERING) {
            should_wait_on_state = true;
          } else if (had_initial_timeout && reply.status == FinishSrv::Response::STATUS_REJECTED) {
            // Reconcile if the timed-out first RPC released ownership while the retry was in flight.
            std::unique_lock<std::mutex> lock(mutex_);
            cv_.wait_for(lock, 500ms, [this] {
              if (shutting_down_.load() || !rclcpp::ok()) {
                return true;
              }
              return isFreshReleasedLocked(std::chrono::steady_clock::now());
            });
            confirmed = !shutting_down_.load() && rclcpp::ok() &&
                        isFreshReleasedLocked(std::chrono::steady_clock::now());
            fatal_reject_or_unconfirmed = !confirmed;
          } else {
            fatal_reject_or_unconfirmed = true;
          }
        } else if (call.kind == FinishCallResult::Kind::kTimedOut) {
          should_wait_on_state = true;
        }
      }
    }

    if (!confirmed && !fatal_reject_or_unconfirmed && should_wait_on_state) {
      std::unique_lock<std::mutex> lock(mutex_);
      cv_.wait_for(lock, std::chrono::duration<double>(recovery_s_), [this] {
        if (shutting_down_.load() || !rclcpp::ok()) {
          return true;
        }
        const auto now = std::chrono::steady_clock::now();
        return isFreshReleasedLocked(now) || ((now - state_at_) < 3s && state_.fault);
      });
      confirmed = !shutting_down_.load() && rclcpp::ok() &&
                  isFreshReleasedLocked(std::chrono::steady_clock::now());
      lock.unlock();
    }

    final_detail_ =
      confirmed ? "landed and disarmed confirmed" : "recovery unconfirmed; restart simulation";
    const std::string terminal_state =
      confirmed ? (user_cancelled ? "cancelled" : (tree_succeeded ? "succeeded" : "failed"))
                : "recovery_unconfirmed";
    publish(terminal_state, final_detail_);
    return final_detail_;
  }

  void publish(const std::string & state, const std::string & detail)
  {
    flight_interfaces::msg::MissionState msg;
    msg.header.stamp = node()->now();
    msg.execution_id = id_;
    msg.mission = mission_;
    msg.state = state;
    msg.detail = detail;
    pub_->publish(msg);
  }

  std::atomic<bool> busy_{false};
  std::atomic<bool> shutting_down_{false};
  std::atomic<uint64_t> state_updates_{0};
  std::string id_, mission_;
  std::vector<std::string> packages_;
  std::unique_ptr<mission_executor::MissionLoader> loader_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr on_set_parameters_;
  double deadline_s_{300.0}, recovery_s_{65.0}, finish_rpc_timeout_s_{3.0}, ready_wait_s_{4.5};
  std::vector<std::pair<std::string, double>> double_values_;
  std::vector<std::pair<std::string, std::string>> string_values_;
  std::vector<std::pair<std::string, bool>> bool_values_;
  mission_executor::MissionTimer mission_time_;
  std::chrono::steady_clock::time_point state_at_;
  std::mutex mutex_;
  std::condition_variable cv_;
  FlightState state_;
  bool trees_loaded_{false};
  bool ever_admitted_{false};
  bool ready_announced_{false};
  rclcpp::TimerBase::SharedPtr ready_timer_;
  bool forced_abort_{false};
  std::string forced_abort_reason_;
  bool finalized_{false};
  bool initial_finish_sent_{false};
  bool initial_finish_timed_out_{false};
  bool initial_finish_accepted_{false};
  bool initial_finish_safe_{false};
  uint8_t initial_finish_status_{FinishSrv::Response::STATUS_REJECTED};
  std::string final_detail_;
  std::unique_ptr<TransitionLogger> logger_;
  rclcpp::CallbackGroup::SharedPtr state_group_;
  rclcpp::Subscription<FlightState>::SharedPtr sub_;
  rclcpp::Publisher<flight_interfaces::msg::MissionState>::SharedPtr pub_;
  rclcpp::Publisher<flight_interfaces::msg::BTTransition>::SharedPtr transitions_;
  rclcpp::CallbackGroup::SharedPtr client_group_;
  rclcpp::Client<FinishSrv>::SharedPtr finish_;
};
