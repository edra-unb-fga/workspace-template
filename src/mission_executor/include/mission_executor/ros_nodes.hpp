#pragma once

// Base classes for behavior tree nodes that use a ROS action, service or topic.
//
// A tick never waits. Answers arrive in callbacks on the threads that spin the ROS node, and
// the next tick picks them up. All methods you override run in the tick, on the tree's thread.

#include <algorithm>
#include <chrono>
#include <functional>
#include <limits>
#include <iterator>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_cpp/condition_node.h>
#include <behaviortree_ros2/ros_node_params.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include "mission_executor/mission_timer.hpp"
#include "mission_executor/topics.hpp"

namespace mission_executor
{

/// Why a node failed.
enum class Failure {
  kInvalidInput,  ///< setGoal() or setRequest() returned false
  kNoServer,      ///< no server appeared in time
  kRefused,       ///< the server did not accept the goal
  kTimedOut,      ///< the server did not answer in time
  kAborted,       ///< the server gave up
  kCancelled,     ///< the server ended the goal as cancelled, although the tree did not ask
};

namespace detail
{

using FailureReporter = std::function<void(uint16_t, const std::string &, bool)>;
constexpr const char * kFailureReporterKey = "__edra_failure_reporter";

inline void reportFailure(
  const BT::NodeConfig & config, uint16_t uid, const std::string & text, bool condition = false)
{
  if (!config.blackboard) {
    return;
  }
  FailureReporter report;
  if (config.blackboard->rootBlackboard()->get(kFailureReporterKey, report) && report) {
    report(uid, text, condition);
  }
}

inline const char * toString(Failure failure)
{
  switch (failure) {
    case Failure::kInvalidInput:
      return "invalid input";
    case Failure::kNoServer:
      return "no server";
    case Failure::kRefused:
      return "refused";
    case Failure::kTimedOut:
      return "timed out";
    case Failure::kAborted:
      return "aborted";
    case Failure::kCancelled:
      return "cancelled by the server";
  }
  return "unknown";
}

/// The text field `message` of a result or response, if its type has one.
template <class T>
auto messageOf(const T & reply, int) -> decltype(std::string(reply.message))
{
  return reply.message;
}
template <class T>
std::string messageOf(const T &, long)
{
  return "";
}

inline rclcpp::Node::SharedPtr lockNode(const BT::RosNodeParams & params)
{
  auto node = params.nh.lock();
  if (!node) {
    throw BT::RuntimeError("the ROS node no longer exists");
  }
  return node;
}

template <class ActionT>
struct ActionLink
{
  static constexpr const char * kNamePort = "action_name";
  ActionLink(const rclcpp::Node::SharedPtr & node, const std::string & name)
  : group(node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive)),
    client(rclcpp_action::create_client<ActionT>(node, name, group))
  {
  }
  bool ready() const { return client->action_server_is_ready(); }
  rclcpp::CallbackGroup::SharedPtr group;
  typename rclcpp_action::Client<ActionT>::SharedPtr client;
};

template <class ServiceT>
struct ServiceLink
{
  static constexpr const char * kNamePort = "service_name";
  ServiceLink(const rclcpp::Node::SharedPtr & node, const std::string & name)
  : group(node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive)),
    client(node->create_client<ServiceT>(name, rclcpp::ServicesQoS(), group))
  {
  }
  bool ready() const { return client->service_is_ready(); }
  rclcpp::CallbackGroup::SharedPtr group;
  typename rclcpp::Client<ServiceT>::SharedPtr client;
};

/// One link per ROS node and name. It outlives the tree, so that a cancel still goes out after
/// the mission ended, and the next tree does not have to find the server again.
template <class LinkT>
std::shared_ptr<LinkT> sharedLink(const rclcpp::Node::SharedPtr & node, const std::string & name)
{
  using Entry = std::pair<std::weak_ptr<rclcpp::Node>, std::shared_ptr<LinkT>>;
  static std::mutex mutex;
  // The node itself is the key, because two nodes can have the same name.
  static std::map<std::pair<const rclcpp::Node *, std::string>, Entry> links;
  std::lock_guard<std::mutex> lock(mutex);
  for (auto it = links.begin(); it != links.end();) {
    it = it->second.first.expired() ? links.erase(it) : std::next(it);
  }
  auto & [owner, link] = links[{node.get(), name}];
  if (!link) {
    link = std::make_shared<LinkT>(node, name);
    owner = node;
  }
  return link;
}

/// What ActionNode and ServiceNode share: find the server, ask once, then wait for the answer.
template <class LinkT>
class ServerNode : public BT::StatefulActionNode
{
public:
  ServerNode(
    const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params)
  : StatefulActionNode(name, config),
    logger_(lockNode(params)->get_logger()),
    params_(params),
    timer_(lockNode(params)->get_clock())
  {
    // Connect early, so that the server is known by the first tick. A name that comes from a
    // blackboard entry may only be set later.
    if (auto server = this->template getInput<std::string>(LinkT::kNamePort)) {
      connect(server.value());
    }
  }

  static BT::PortsList providedBasicPorts(BT::PortsList ports)
  {
    ports.insert(BT::InputPort<std::string>(LinkT::kNamePort, "", "Name of the server"));
    return ports;
  }
  static BT::PortsList providedPorts() { return providedBasicPorts({}); }

protected:
  /// Called when the node fails, after the reason was logged. Return SUCCESS to go on anyway.
  /// Like every hook with a status, it must return SUCCESS or FAILURE.
  virtual BT::NodeStatus onFailure(Failure) { return BT::NodeStatus::FAILURE; }
  /// For base classes: the node failed, for this reason. It is in the log already.
  virtual void onFailed(const std::string & reason)
  {
    reportFailure(config(), UID(), reason, false);
  }

  /// For nodes that ask more than once: the tree starts the node, and nothing was asked yet.
  virtual void onBegin() {}

  /// The mission's clock, for the stamp of a message.
  rclcpp::Time now() const { return lockNode(params_)->now(); }

  /// Copies an input port into a message field. Logs what is wrong and returns false if it cannot.
  template <class PortT, class FieldT>
  bool read(const std::string & port, FieldT & field)
  {
    const auto value = this->template getInput<PortT>(port);
    if (!value) {
      RCLCPP_ERROR(logger_, "%s: %s", name().c_str(), value.error().c_str());
      return false;
    }
    field = static_cast<FieldT>(value.value());
    return true;
  }

  // The rest is for ActionNode and ServiceNode.
  virtual bool ask() = 0;
  virtual BT::NodeStatus poll() = 0;
  virtual void forget() = 0;

  BT::NodeStatus onStart() final
  {
    std::string server;
    if (!read<std::string>(LinkT::kNamePort, server)) {
      return fail(Failure::kInvalidInput);
    }
    connect(server);
    onBegin();
    return askAgain();
  }

  BT::NodeStatus onRunning() final
  {
    if (!rclcpp::ok()) {
      forget();
      return BT::NodeStatus::FAILURE;
    }
    if (asked_) {
      return poll();
    }
    if (!link_->ready()) {
      return expired(params_.wait_for_server_timeout) ? fail(Failure::kNoServer)
                                                      : BT::NodeStatus::RUNNING;
    }
    if (!ask()) {
      return fail(Failure::kInvalidInput);
    }
    asked_ = true;
    timer_.restart();
    return BT::NodeStatus::RUNNING;
  }

  void onHalted() final { forget(); }

  BT::NodeStatus askAgain()
  {
    forget();
    asked_ = false;
    timer_.restart();
    return onRunning();
  }

  bool answerExpired() { return expired(params_.server_timeout); }

  BT::NodeStatus fail(Failure failure, const std::string & message = "")
  {
    logFailure(toString(failure) + (message.empty() ? "" : ": " + message));
    forget();
    return decided(onFailure(failure), "onFailure");
  }

  /// The status that a hook of the derived class made of a complete answer.
  BT::NodeStatus finish(BT::NodeStatus status, const char * hook, const std::string & message)
  {
    forget();
    if (decided(status, hook) == BT::NodeStatus::FAILURE) {
      logFailure(message.empty() ? "the server reported a failure" : message);
    }
    return status;
  }

  std::shared_ptr<LinkT> link_;
  rclcpp::Logger logger_;

private:
  // The goal is over, so the node cannot go on. The error ends the mission like any other.
  BT::NodeStatus decided(BT::NodeStatus status, const char * hook)
  {
    if (!BT::isStatusCompleted(status)) {
      throw BT::RuntimeError(
        name(), ": ", hook, "() must return SUCCESS or FAILURE, not ", BT::toStr(status));
    }
    return status;
  }

  void connect(const std::string & port_value)
  {
    const auto & server = port_value.empty() ? params_.default_port_value : port_value;
    if (server.empty()) {
      throw BT::RuntimeError(name(), ": ", LinkT::kNamePort, " is empty");
    }
    if (server != server_) {
      link_ = sharedLink<LinkT>(lockNode(params_), server);
      server_ = server;
    }
  }

  bool expired(std::chrono::milliseconds limit)
  {
    return timer_.seconds() > std::chrono::duration<double>(limit).count();
  }

  void logFailure(const std::string & reason)
  {
    const auto text = name() + " (" + server_ + ") failed: " + reason;
    RCLCPP_WARN(logger_, "%s", text.c_str());
    onFailed(text);
  }

  const BT::RosNodeParams params_;
  MissionTimer timer_;
  std::string server_;
  bool asked_{false};
};

}  // namespace detail

/// Sends one goal to an action server and waits for its result.
///
/// Stopping the node asks the server to cancel and forgets the goal at once. If the server
/// accepts the goal only later, the cancel follows then.
template <class ActionT>
class ActionNode : public detail::ServerNode<detail::ActionLink<ActionT>>
{
  using Link = detail::ActionLink<ActionT>;
  using Client = rclcpp_action::Client<ActionT>;
  using GoalHandle = rclcpp_action::ClientGoalHandle<ActionT>;

public:
  using Goal = typename ActionT::Goal;
  using Feedback = typename ActionT::Feedback;
  using Result = typename ActionT::Result;

  using detail::ServerNode<Link>::ServerNode;
  ~ActionNode() override { forget(); }

protected:
  /// Fills in the goal. Return false if that is not possible.
  virtual bool setGoal(Goal & goal) = 0;
  /// The server finished the goal. Decides whether that is a success.
  virtual BT::NodeStatus onResult(const Result &) { return BT::NodeStatus::SUCCESS; }
  /// Asked first when a goal ended. True: this is not the end yet, send what setGoal() fills in next.
  virtual bool goesOn(const Result &) { return false; }
  /// The newest feedback since the last tick.
  virtual void onFeedback(const Feedback &) {}

  // For base classes. See FlightNode.
  /// setGoal() is done and the goal goes out now.
  virtual void onSend(Goal &) {}
  /// The server ended the goal, in whatever way. onResult() or onFailure() follows.
  virtual void onEnd(const Result &) {}
  /// The goal went out, and the node no longer waits for its end.
  virtual void onGivenUp() {}

private:
  // One goal. Callbacks know only this, never the node, so replies to an old goal cannot reach
  // the next goal, nor a node that was deleted with its tree.
  struct Attempt
  {
    std::mutex mutex;
    bool forgotten{false};
    bool answered{false};
    typename GoalHandle::SharedPtr handle;  // stays null if the server refused
    std::shared_ptr<const Feedback> feedback;
    std::optional<typename GoalHandle::WrappedResult> result;
  };

  // Every goal is sent here and nowhere else.
  bool ask() final
  {
    Goal goal;
    if (!setGoal(goal)) {
      return false;
    }
    onSend(goal);
    attempt_ = std::make_shared<Attempt>();
    typename Client::SendGoalOptions options;
    std::weak_ptr<Client> client = this->link_->client;
    options.goal_response_callback =
      [attempt = attempt_, client, logger = this->logger_](typename GoalHandle::SharedPtr handle) {
        {
          std::lock_guard<std::mutex> lock(attempt->mutex);
          attempt->answered = true;
          attempt->handle = handle;
          if (!attempt->forgotten) {
            return;
          }
        }
        if (handle) {
          cancel(client.lock(), handle, logger);
        }
      };
    std::weak_ptr<Attempt> weak = attempt_;
    options.feedback_callback =
      [weak](typename GoalHandle::SharedPtr, std::shared_ptr<const Feedback> feedback) {
        if (auto attempt = weak.lock()) {
          std::lock_guard<std::mutex> lock(attempt->mutex);
          attempt->feedback = std::move(feedback);
        }
      };
    options.result_callback = [weak](const typename GoalHandle::WrappedResult & result) {
      if (auto attempt = weak.lock()) {
        std::lock_guard<std::mutex> lock(attempt->mutex);
        attempt->result = result;
      }
    };
    this->link_->client->async_send_goal(goal, options);
    return true;
  }

  BT::NodeStatus poll() final
  {
    bool answered, accepted;
    std::shared_ptr<const Feedback> feedback;
    std::optional<typename GoalHandle::WrappedResult> result;
    {
      std::lock_guard<std::mutex> lock(attempt_->mutex);
      answered = attempt_->answered;
      accepted = attempt_->handle != nullptr;
      feedback = std::exchange(attempt_->feedback, nullptr);
      result = attempt_->result;
    }
    if (!answered) {
      return this->answerExpired() ? this->fail(Failure::kTimedOut) : BT::NodeStatus::RUNNING;
    }
    if (!accepted) {
      return this->fail(Failure::kRefused);
    }
    if (feedback) {
      onFeedback(*feedback);
    }
    if (!result) {
      return BT::NodeStatus::RUNNING;
    }
    if (goesOn(*result->result)) {
      return this->askAgain();
    }
    onEnd(*result->result);
    const auto message = detail::messageOf(*result->result, 0);
    switch (result->code) {
      case rclcpp_action::ResultCode::SUCCEEDED:
        return this->finish(onResult(*result->result), "onResult", message);
      case rclcpp_action::ResultCode::CANCELED:
        return this->fail(Failure::kCancelled, message);
      default:
        return this->fail(Failure::kAborted, message);
    }
  }

  // Every goal is given up here and nowhere else.
  void forget() final
  {
    const auto attempt = std::exchange(attempt_, nullptr);
    if (!attempt) {
      return;
    }
    typename GoalHandle::SharedPtr handle;
    {
      std::lock_guard<std::mutex> lock(attempt->mutex);
      attempt->forgotten = true;
      handle = std::exchange(attempt->handle, nullptr);
      if (attempt->result) {
        return;
      }
    }
    onGivenUp();
    if (handle) {
      cancel(this->link_->client, handle, this->logger_);
    }
  }

  static void cancel(
    const typename Client::SharedPtr & client, const typename GoalHandle::SharedPtr & handle,
    const rclcpp::Logger & logger)
  {
    using Response = typename Client::CancelResponse;
    if (!client) {
      RCLCPP_WARN(logger, "Could not cancel a goal: its client no longer exists");
      return;
    }
    try {
      client->async_cancel_goal(handle, [logger](typename Response::SharedPtr reply) {
        if (reply->return_code == Response::ERROR_REJECTED) {
          RCLCPP_WARN(logger, "A server refused to cancel its goal");
        }
      });
    } catch (const rclcpp_action::exceptions::UnknownGoalHandleError &) {
      // The result arrived in the meantime, so there is nothing left to cancel.
    } catch (const rclcpp::exceptions::RCLError & error) {
      RCLCPP_WARN(logger, "Could not cancel a goal: %s", error.what());
    }
  }

  std::shared_ptr<Attempt> attempt_;
};

/// Sends one request to a service and waits for the response. Stopping the node ignores it.
template <class ServiceT>
class ServiceNode : public detail::ServerNode<detail::ServiceLink<ServiceT>>
{
  using Link = detail::ServiceLink<ServiceT>;

public:
  using Request = typename ServiceT::Request;
  using Response = typename ServiceT::Response;

  using detail::ServerNode<Link>::ServerNode;
  ~ServiceNode() override { forget(); }

protected:
  /// Fills in the request. Return false if that is not possible.
  virtual bool setRequest(Request & request) = 0;
  /// Decides whether the response is a success.
  virtual BT::NodeStatus onResponse(const Response & response) = 0;

private:
  // Callbacks know only this, never the node. See ActionNode::Attempt.
  struct Attempt
  {
    std::mutex mutex;
    typename Response::SharedPtr response;
  };

  bool ask() final
  {
    auto request = std::make_shared<Request>();
    if (!setRequest(*request)) {
      return false;
    }
    attempt_ = std::make_shared<Attempt>();
    request_id_ = this->link_->client
                    ->async_send_request(
                      request,
                      [attempt = attempt_](typename rclcpp::Client<ServiceT>::SharedFuture reply) {
                        std::lock_guard<std::mutex> lock(attempt->mutex);
                        attempt->response = reply.get();
                      })
                    .request_id;
    return true;
  }

  BT::NodeStatus poll() final
  {
    typename Response::SharedPtr response;
    {
      std::lock_guard<std::mutex> lock(attempt_->mutex);
      response = attempt_->response;
    }
    if (response) {
      return this->finish(onResponse(*response), "onResponse", detail::messageOf(*response, 0));
    }
    return this->answerExpired() ? this->fail(Failure::kTimedOut) : BT::NodeStatus::RUNNING;
  }

  void forget() final
  {
    if (std::exchange(attempt_, nullptr)) {
      this->link_->client->remove_pending_request(request_id_);
    }
  }

  std::shared_ptr<Attempt> attempt_;
  int64_t request_id_{0};
};

namespace detail
{

/// A subscription with its own callback group, so that nothing else can hold up its messages.
template <class MessageT>
class TopicInput
{
public:
  template <class CallbackT>
  TopicInput(const rclcpp::Node::SharedPtr & node, const BT::TreeNode & owner, CallbackT callback)
  : TopicInput(node, named(owner), callback)
  {
  }

  /// For a topic that no port names.
  template <class CallbackT>
  TopicInput(const rclcpp::Node::SharedPtr & node, const std::string & topic, CallbackT callback)
  : topic_(topic), group_(node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive))
  {
    rclcpp::SubscriptionOptions options;
    options.callback_group = group_;
    // This quality of service accepts every publisher, reliable or not.
    subscription_ =
      node->create_subscription<MessageT>(topic_, topics::kInputQoS, callback, options);
  }

  const std::string & topic() const { return topic_; }

private:
  static std::string named(const BT::TreeNode & owner)
  {
    // Messages count from the start of the mission, so the topic must be known by then.
    const auto topic = owner.getInput<std::string>("topic_name");
    if (!topic || topic->empty()) {
      throw BT::RuntimeError(owner.name(), ": topic_name must be set when the tree is created");
    }
    return *topic;
  }

  std::string topic_;
  rclcpp::CallbackGroup::SharedPtr group_;
  typename rclcpp::Subscription<MessageT>::SharedPtr subscription_;
};

constexpr double kAhead = 0.25;  // s of clock skew allowed between sender and reader

struct Moment
{
  std::chrono::steady_clock::time_point steady;
  int64_t ros{0};
};

/// One subscription, including the history needed to judge a target after a loss of position.
template <class MessageT>
class Newest
{
  using Message = typename MessageT::ConstSharedPtr;

  // Conditions can also listen to messages without a Header.
  template <class T>
  static auto stampOf(const T & msg, int) -> decltype(rclcpp::Time(msg.header.stamp).nanoseconds())
  {
    return static_cast<int64_t>(msg.header.stamp.sec) * 1000000000 + msg.header.stamp.nanosec;
  }
  static int64_t stampOf(const MessageT &, long) { return 0; }

public:
  struct Sample
  {
    Message message;
    std::chrono::steady_clock::time_point came;
    Moment lost;
    double age{};
    bool ahead{};
    bool recent(double limit) const { return age <= limit; }
  };

  template <class TopicT>
  Newest(
    const rclcpp::Node::SharedPtr & node, const TopicT & topic,
    bool (*unsure)(const MessageT &) = nullptr)
  : clock_(node->get_clock()),
    inbox_(std::make_shared<Inbox>()),
    input_(node, topic, [box = inbox_, clock = clock_, unsure](Message message) {
      std::lock_guard<std::mutex> lock(box->mutex);
      const auto now = clock->now().nanoseconds();
      const auto stamp = stampOf(*message, 0);
      const bool back = now<box->now, ahead = (stamp - now) * 1e-9> kAhead;
      const bool bad =
        back || (stamp && stamp < box->stamp) || ahead || (unsure && unsure(*message));
      // A condition judges each message by itself: one bad message does not spoil the next.
      box->refused = ahead || (!back && stamp && stamp < box->accepted);
      if (stamp && !box->refused) {
        box->accepted = stamp;
      }
      box->sample.came = std::chrono::steady_clock::now();
      if (bad || box->bad) {  // Recovery also marks the start of a new watch.
        box->sample.lost = {box->sample.came, now};
      }
      box->bad = bad;
      box->now = now;
      if (stamp) {
        box->stamp = stamp;
      }
      box->sample.message = std::move(message);
      box->received = missionTime(*clock);
    })
  {
  }

  const std::string & topic() const { return input_.topic(); }

  // A condition forgets a failed age check for good. Target nodes need the sample even
  // then, to explain a refusal, or to recall a place without granting landing permission.
  Sample get(std::optional<double> limit = std::nullopt) const
  {
    std::lock_guard<std::mutex> lock(inbox_->mutex);
    auto & box = *inbox_;
    auto & sample = box.sample;
    const auto now = clock_->now().nanoseconds();
    const auto elapsed = missionTime(*clock_) - box.received;
    const auto stamp = sample.message ? stampOf(*sample.message, 0) : 0;
    // A missing stamp is allowed on a condition. A landing needs a time of measurement.
    const auto old = !stamp && limit ? 0 : now - stamp;
    sample.age = !box.received || elapsed < 0 ? std::numeric_limits<double>::infinity()
                                              : std::max(elapsed, old) * 1e-9;
    sample.ahead = old * 1e-9 < -kAhead;
    if (limit) {
      if (now < box.now) {
        box.accepted = 0;  // The clock went back, so smaller stamps are new again.
      }
      if (!box.received || box.refused || now < box.now || sample.ahead || !sample.recent(*limit)) {
        sample.message.reset();
      }
      box.now = now;
    }
    return sample;
  }

private:
  struct Inbox
  {
    std::mutex mutex;
    Sample sample;
    int64_t received{}, now{}, stamp{}, accepted{};
    bool bad{}, refused{};
  };

  rclcpp::Clock::SharedPtr clock_;
  std::shared_ptr<Inbox> inbox_;
  TopicInput<MessageT> input_;
};

}  // namespace detail

/// Test the newest usable message. See docs/mission-framework.md for max_age_s.
template <class MessageT>
class ConditionNode : public BT::ConditionNode
{
public:
  ConditionNode(
    const std::string & name, const BT::NodeConfig & config, const BT::RosNodeParams & params)
  : BT::ConditionNode(name, config), topic_(detail::lockNode(params), *this)
  {
  }

  static BT::PortsList providedBasicPorts(BT::PortsList ports)
  {
    ports.insert(BT::InputPort<std::string>("topic_name", "Topic to listen to"));
    ports.insert(BT::InputPort<double>("max_age_s", 0.5, "Ignore a message older than this"));
    return ports;
  }
  static BT::PortsList providedPorts() { return providedBasicPorts({}); }

protected:
  /// Decides whether this message makes the condition true.
  virtual bool check(const MessageT & message) = 0;
  /// Plain-English reason when this condition returns FAILURE.
  virtual std::string failureDetail(bool has_fresh_message) const
  {
    return has_fresh_message ? name() + ": condition not met on " + topic_.topic()
                             : name() + ": no fresh message arrived on " + topic_.topic();
  }
  const std::string & topicName() const { return topic_.topic(); }

private:
  BT::NodeStatus tick() final
  {
    const auto max_age = getInput<double>("max_age_s");
    if (!max_age) {
      throw BT::RuntimeError(name(), ": ", max_age.error());
    }
    const auto message = topic_.get(*max_age).message;
    if (message && check(*message)) {
      return BT::NodeStatus::SUCCESS;
    }
    detail::reportFailure(config(), UID(), failureDetail(static_cast<bool>(message)), true);
    return BT::NodeStatus::FAILURE;
  }

  detail::Newest<MessageT> topic_;
};

}  // namespace mission_executor
