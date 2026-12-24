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
