#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <flight_interfaces/msg/flight_code.hpp>
#include <flight_interfaces/msg/mission_progress.hpp>
#include <flight_interfaces/msg/vehicle_state.hpp>
#include <flight_interfaces/srv/begin_mission.hpp>
#include <flight_interfaces/srv/end_mission.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>

// Polls until the condition holds. Returns false after the timeout.
inline bool eventually(
  const std::function<bool()> & condition,
  std::chrono::milliseconds timeout = std::chrono::seconds(5))
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (!condition()) {
    if (std::chrono::steady_clock::now() >= deadline) {
      return false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  return true;
}

// A folder of installed packages, laid out as colcon installs them. While it exists, it comes
// before the packages of the system.
class Workspace
{
public:
  Workspace() : path_before_(std::getenv("AMENT_PREFIX_PATH"))
  {
    auto name = (std::filesystem::temp_directory_path() / "missions_XXXXXX").string();
    root_ = mkdtemp(name.data());
    setenv("AMENT_PREFIX_PATH", (root_.string() + ":" + path_before_).c_str(), 1);
    plugin("mission_executor", FLIGHT_PLUGIN);
    plugin("mission_executor", MISSION_PLUGIN);
  }
  ~Workspace()
  {
    setenv("AMENT_PREFIX_PATH", path_before_.c_str(), 1);
    std::filesystem::remove_all(root_);
  }

  void package(const std::string & name)
  {
    file(root_ / "share/ament_index/resource_index/packages" / name, "");
  }
  void tree(const std::string & package_name, const std::string & path, const std::string & text)
  {
    package(package_name);
    file(root_ / "share" / package_name / "trees" / path, text);
  }
  void plugin(
    const std::string & package_name, const std::string & library, const std::string & name = "")
  {
    package(package_name);
    const auto directory = root_ / "share" / package_name / "plugins";
    std::filesystem::create_directories(directory);
    const std::filesystem::path file = name.empty() ? library : name;
    std::filesystem::create_symlink(library, directory / file.filename());
  }

private:
  static void file(const std::filesystem::path & path, const std::string & text)
  {
    std::filesystem::create_directories(path.parent_path());
    std::ofstream(path) << text;
  }

  const std::string path_before_;
  std::filesystem::path root_;
};

// Plays the simulator's clock.
class SimClock
{
public:
  SimClock()
  : node_(std::make_shared<rclcpp::Node>("sim_clock")),
    publisher_(node_->create_publisher<rosgraph_msgs::msg::Clock>(
      "/clock", rclcpp::QoS(1).transient_local()))
  {
  }
  // Publishes the time and gives the mission a moment to receive it.
  void set(double seconds)
  {
    rosgraph_msgs::msg::Clock message;
    message.clock = rclcpp::Time(static_cast<int64_t>(seconds * 1e9));
    publisher_->publish(message);
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr publisher_;
};

// An action server that answers only when a test tells it to, in any order. It speaks the
// action protocol directly because rclcpp's own server always answers in a sensible order.
template <class ActionT>
class StandInServer
{
public:
  using Goal = typename ActionT::Goal;
  using Result = typename ActionT::Result;
  using SendGoal = typename ActionT::Impl::SendGoalService;
  using GetResult = typename ActionT::Impl::GetResultService;
  using CancelGoal = typename ActionT::Impl::CancelGoalService;
  using FeedbackMessage = typename ActionT::Impl::FeedbackMessage;
  using StatusMessage = typename ActionT::Impl::GoalStatusMessage;
  using Header = std::shared_ptr<rmw_request_id_t>;
  static constexpr int8_t kSucceeded = 4, kCanceled = 5, kAborted = 6;

  StandInServer(const std::string & action, bool accept_goals, bool answer_cancels)
  : accept_goals_(accept_goals), answer_cancels_(answer_cancels)
  {
    node_ = std::make_shared<rclcpp::Node>("stand_in_server");
    const auto prefix = action + "/_action/";
    send_goal_ = node_->create_service<SendGoal>(
      prefix + "send_goal", [this](Header header, typename SendGoal::Request::SharedPtr request) {
        std::lock_guard<std::mutex> lock(mutex_);
        goals_.push_back({request->goal_id.uuid, request->goal, header, {}, {}, nullptr, 0});
        if (accept_goals_) {
          answerLocked(goals_.size() - 1, true);
        }
      });
    get_result_ = node_->create_service<GetResult>(
      prefix + "get_result", [this](Header header, typename GetResult::Request::SharedPtr request) {
        std::lock_guard<std::mutex> lock(mutex_);
        for (auto & goal : goals_) {
          if (goal.id == request->goal_id.uuid) {
            goal.result_request = header;
            sendResultLocked(goal);
          }
        }
      });
    cancel_ = node_->create_service<CancelGoal>(
      prefix + "cancel_goal",
      [this](Header header, typename CancelGoal::Request::SharedPtr request) {
        std::lock_guard<std::mutex> lock(mutex_);
        for (size_t i = 0; i < goals_.size(); ++i) {
          if (goals_[i].id == request->goal_info.goal_id.uuid) {
            goals_[i].cancel_request = header;
            if (answer_cancels_) {
              answerCancelLocked(i);
            }
          }
        }
      });
    feedback_ = node_->create_publisher<FeedbackMessage>(prefix + "feedback", 10);
    status_ =
      node_->create_publisher<StatusMessage>(prefix + "status", rclcpp::QoS(1).transient_local());
    executor_.add_node(node_);
    thread_ = std::thread([this] { executor_.spin(); });
    // A cancel() before spin() would be lost, and die() would wait for ever.
    eventually([this] { return executor_.is_spinning(); });
  }

  ~StandInServer() { die(); }

  // Stops all answers. The server stays visible, like a frozen or just killed process.
  void die()
  {
    executor_.cancel();
    if (thread_.joinable()) {
      thread_.join();
    }
  }

  size_t goals() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return goals_.size();
  }
  bool waitForGoals(size_t count, std::chrono::milliseconds timeout = std::chrono::seconds(5)) const
  {
    return eventually([&] { return goals() >= count; }, timeout);
  }
  Goal goal(size_t i) const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return goals_.at(i).goal;
  }
  bool cancelRequested(size_t i) const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return goals_.at(i).cancel_request != nullptr;
  }
  bool resultRequested(size_t i) const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return goals_.at(i).result_request != nullptr;
  }

  void answer(size_t i, bool accepted)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    answerLocked(i, accepted);
  }
  void answerCancel(size_t i)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    answerCancelLocked(i);
  }
  // Sent at once, or as soon as the client asks for it.
  void finish(size_t i, int8_t status, const Result & result = Result())
  {
    std::lock_guard<std::mutex> lock(mutex_);
    goals_.at(i).result = std::make_shared<Result>(result);
    goals_.at(i).status = status;
    sendResultLocked(goals_.at(i));
  }
  void sendFeedback(
    size_t i, const typename ActionT::Feedback & feedback = typename ActionT::Feedback())
  {
    std::lock_guard<std::mutex> lock(mutex_);
    FeedbackMessage message;
    message.goal_id.uuid = goals_.at(i).id;
    message.feedback = feedback;
    feedback_->publish(message);
  }

private:
  struct Record
  {
    std::array<uint8_t, 16> id;
    Goal goal;
    Header goal_request, cancel_request, result_request;
    std::shared_ptr<Result> result;
    int8_t status;
  };

  void answerLocked(size_t i, bool accepted)
  {
    typename SendGoal::Response response;
    response.accepted = accepted;
    send_goal_->send_response(*goals_.at(i).goal_request, response);
  }
  void answerCancelLocked(size_t i)
  {
    typename CancelGoal::Response response;
    response.goals_canceling.resize(1);
    response.goals_canceling[0].goal_id.uuid = goals_.at(i).id;
    cancel_->send_response(*goals_.at(i).cancel_request, response);
  }
  void sendResultLocked(Record & goal)
  {
    if (goal.result && goal.result_request) {
      typename GetResult::Response response;
      response.status = goal.status;
      response.result = *goal.result;
      get_result_->send_response(*goal.result_request, response);
    }
  }

  const bool accept_goals_, answer_cancels_;
  mutable std::mutex mutex_;
  std::vector<Record> goals_;
  rclcpp::Node::SharedPtr node_;
  typename rclcpp::Service<SendGoal>::SharedPtr send_goal_;
  typename rclcpp::Service<GetResult>::SharedPtr get_result_;
  typename rclcpp::Service<CancelGoal>::SharedPtr cancel_;
  typename rclcpp::Publisher<FeedbackMessage>::SharedPtr feedback_;
  typename rclcpp::Publisher<StatusMessage>::SharedPtr status_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::thread thread_;
};

using flight_interfaces::msg::VehicleState;

/// The result of a flight goal.
template <class ActionT>
typename ActionT::Result ending(uint16_t code, const std::string & message = "")
{
  typename ActionT::Result result;
  result.code = code;
  result.message = message;
  return result;
}

// The part of the flight adapter that knows about missions. It keeps the rules of
// docs/flight-behaviour.md for BeginMission, EndMission and VehicleState, and flies nothing: a
// StandInServer plays each action.
class StandInAdapter
{
public:
  using Code = flight_interfaces::msg::FlightCode;
  using BeginMission = flight_interfaces::srv::BeginMission;
  using EndMission = flight_interfaces::srv::EndMission;
  using Progress = flight_interfaces::msg::MissionProgress;
  using Header = std::shared_ptr<rmw_request_id_t>;

  explicit StandInAdapter(bool talks) : talks_(talks)
  {
    state_.phase = state_.PHASE_IDLE;
    state_.ground = state_.GROUND_CAN_BE_PREPARED;
    node_ = std::make_shared<rclcpp::Node>("stand_in_adapter");
    publisher_ = node_->create_publisher<VehicleState>("flight/state", 10);
    timer_ = node_->create_wall_timer(std::chrono::milliseconds(50), [this] {
      std::lock_guard<std::mutex> lock(mutex_);
      publishLocked();
    });
    begin_ = node_->create_service<BeginMission>(
      "flight/begin_mission", [this](Header header, BeginMission::Request::SharedPtr request) {
        std::lock_guard<std::mutex> lock(mutex_);
        BeginMission::Response reply;
        const bool used =
          std::find(begun_.begin(), begun_.end(), request->mission_id) != begun_.end();
        reply.code = used ? static_cast<uint16_t>(Code::WRONG_MISSION) : refusal_;
        reply.accepted = reply.code == Code::OK;
        reply.message = used ? "this mission ID was used before" : refusal_text_;
        if (reply.accepted) {
          begun_.push_back(request->mission_id);
          state_.mission_id = request->mission_id;
          state_.phase = flies_ ? state_.PHASE_HOVERING : state_.PHASE_WAITING;
          state_.ground = flies_ ? state_.GROUND_UNKNOWN : state_.GROUND_CAN_BE_PREPARED;
          publishLocked();
        }
        if (answers_begin_ || !reply.accepted) {
          begin_->send_response(*header, reply);
        }
      });
    end_ = node_->create_service<EndMission>(
      "flight/end_mission", [this](Header header, EndMission::Request::SharedPtr request) {
        std::lock_guard<std::mutex> lock(mutex_);
        ends_.push_back(*request);
        if (ends_.size() <= ignored_ends_) {
          return;
        }
        EndMission::Response reply;
        const bool current = !state_.mission_id.empty() && request->mission_id == state_.mission_id;
        reply.accepted = current || (request->mission_id == state_.last_mission_id);
        reply.code = reply.accepted ? Code::OK : Code::WRONG_MISSION;
        reply.on_ground = state_.ground != state_.GROUND_UNKNOWN;
        if (current) {
          if (last_code_ == Code::MISSION_ENDED && request->completed) {
            last_code_ = Code::OK;
          }
          if (!state_.mission_ending) {
            state_.mission_ending = true;
            state_.mission_ending_code = last_code_ == Code::OK ? Code::MISSION_ENDED : last_code_;
          }
          if (reply.on_ground) {
            releaseLocked();
          } else if (state_.phase != state_.PHASE_HANDED_OVER) {
            state_.phase = state_.PHASE_LANDING;
          }
          publishLocked();
        }
        end_->send_response(*header, reply);
      });
    progress_sub_ =
      node_->create_subscription<Progress>("flight/mission_progress", 100, [this](Progress msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        progress_.emplace_back(std::chrono::steady_clock::now(), msg);
      });
    executor_.add_node(node_);
    thread_ = std::thread([this] { executor_.spin(); });
    eventually([this] { return executor_.is_spinning(); });
  }
  ~StandInAdapter()
  {
    executor_.cancel();
    thread_.join();
  }

  // What a test makes it do.
  void talk()
  {
    set([&] { talks_ = true; });
  }
  void fallSilent()
  {
    set([&] { talks_ = false; });
  }
  void change(const std::function<void(VehicleState &)> & edit)
  {
    set([&] { edit(state_); });
  }
  void refuseToBegin(uint16_t code, const std::string & text)
  {
    set([&] {
      refusal_ = code;
      refusal_text_ = text;
    });
  }
  void beginWithoutAnswer()
  {
    set([&] { answers_begin_ = false; });
  }
  void flyWhenBegun()
  {
    set([&] { flies_ = true; });
  }
  void ignoreEnds(size_t count)
  {
    set([&] { ignored_ends_ = count; });
  }
  void endWith(uint16_t code, const std::string & detail)
  {
    set([&] {
      last_code_ = code;
      state_.detail = detail;
    });
  }
  void touchDown()
  {
    set([&] { releaseLocked(); });
  }

  // What it saw.
  std::vector<std::string> begun() const { return get(begun_); }
  std::vector<EndMission::Request> ends() const { return get(ends_); }
  std::vector<std::pair<std::chrono::steady_clock::time_point, Progress>> progress() const
  {
    return get(progress_);
  }

private:
  template <class CallbackT>
  void set(CallbackT edit)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    edit();
    publishLocked();
  }
  template <class T>
  T get(const T & value) const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return value;
  }
  void publishLocked()
  {
    if (talks_) {
      state_.header.stamp = node_->now();
      publisher_->publish(state_);
    }
  }
  void releaseLocked()
  {
    state_.last_mission_id = state_.mission_id;
    state_.last_mission_code = last_code_;
    state_.mission_id.clear();
    state_.mission_ending = false;
    state_.mission_ending_code = Code::OK;
    state_.phase = state_.PHASE_IDLE;
    state_.ground = state_.GROUND_CAN_BE_PREPARED;
    last_code_ = Code::MISSION_ENDED;
  }

  mutable std::mutex mutex_;
  bool talks_, answers_begin_{true}, flies_{false};
  uint16_t refusal_{Code::OK}, last_code_{Code::MISSION_ENDED};
  std::string refusal_text_;
  size_t ignored_ends_{0};
  VehicleState state_;
  std::vector<std::string> begun_;
  std::vector<EndMission::Request> ends_;
  std::vector<std::pair<std::chrono::steady_clock::time_point, Progress>> progress_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<VehicleState>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Service<BeginMission>::SharedPtr begin_;
  rclcpp::Service<EndMission>::SharedPtr end_;
  rclcpp::Subscription<Progress>::SharedPtr progress_sub_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::thread thread_;
};
