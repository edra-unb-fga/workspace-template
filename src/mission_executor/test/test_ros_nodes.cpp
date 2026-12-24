#include <gtest/gtest.h>

#include <chrono>
#include <cstdarg>
#include <cstdlib>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include <behaviortree_ros2/plugins.hpp>
#include <flight_interfaces/action/go_to.hpp>
#include <flight_interfaces/action/land.hpp>
#include <flight_interfaces/action/takeoff.hpp>
#include <flight_interfaces/srv/begin_execution.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rcutils/logging.h>
#include <vision_msgs/msg/detection3_d_array.hpp>

#include "mission_executor/ros_nodes.hpp"
#include "test_support.hpp"

using namespace std::chrono_literals;
using flight_interfaces::action::GoTo;
using flight_interfaces::action::Land;
using flight_interfaces::action::Takeoff;
using flight_interfaces::srv::BeginExecution;
using vision_msgs::msg::Detection3DArray;

namespace
{

constexpr auto kLongestTick = 100ms;

// Plugins with a mistake: the hooks must decide between SUCCESS and FAILURE.
class UndecidedAction : public mission_executor::ActionNode<GoTo>
{
public:
  using ActionNode::ActionNode;
  bool setGoal(Goal &) override { return true; }
  BT::NodeStatus onResult(const Result &) override { return BT::NodeStatus::RUNNING; }
  BT::NodeStatus onFailure(mission_executor::Failure) override { return BT::NodeStatus::RUNNING; }
};
class UndecidedService : public mission_executor::ServiceNode<BeginExecution>
{
public:
  using ServiceNode::ServiceNode;
  bool setRequest(Request &) override { return true; }
  BT::NodeStatus onResponse(const Response &) override { return BT::NodeStatus::SKIPPED; }
};

// Keeps the feedback it gets, and goes on after a failure.
class ForgivingAction : public mission_executor::ActionNode<GoTo>
{
public:
  using ActionNode::ActionNode;
  static inline std::vector<float> distances;  // only used by the thread that ticks
  bool setGoal(Goal &) override { return true; }
  void onFeedback(const Feedback & feedback) override { distances.push_back(feedback.distance_m); }
  BT::NodeStatus onFailure(mission_executor::Failure) override { return BT::NodeStatus::SUCCESS; }
};
// Counts the requests that are still waiting for a response when it sends a new one.
class CountingService : public mission_executor::ServiceNode<BeginExecution>
{
public:
  using ServiceNode::ServiceNode;
  static inline std::vector<size_t> waiting;
  bool setRequest(Request &) override
  {
    waiting.push_back(link_->client->prune_pending_requests());
    return true;
  }
  BT::NodeStatus onResponse(const Response &) override { return BT::NodeStatus::SUCCESS; }
};

// A tree with the shipped plugins on a ROS node that is spun by other threads, as in the
// mission executor.
class Mission
{
public:
  explicit Mission(
    const std::string & body, std::chrono::milliseconds server_timeout = 5s, bool sim_time = false,
    const std::string & node_name = "")
  {
    static int count = 0;
    node_ = std::make_shared<rclcpp::Node>(
      node_name.empty() ? "mission_" + std::to_string(count++) : node_name,
      rclcpp::NodeOptions().parameter_overrides({{"use_sim_time", sim_time}}));
    BT::RosNodeParams params(node_);
    params.server_timeout = params.wait_for_server_timeout = server_timeout;
    RegisterRosNode(factory_, FLIGHT_PLUGIN, params);
    RegisterRosNode(factory_, MISSION_PLUGIN, params);
    factory_.registerNodeType<ForgivingAction>("ForgivingAction", params);
    factory_.registerNodeType<CountingService>("CountingService", params);
    factory_.registerNodeType<UndecidedAction>("UndecidedAction", params);
    factory_.registerNodeType<UndecidedService>("UndecidedService", params);
    factory_.registerBehaviorTreeFromText(
      R"(<root BTCPP_format="4"><BehaviorTree ID="Test">)" + body + "</BehaviorTree></root>");
    board_ = BT::Blackboard::create();
    board_->set("stop", false);
    restart();
    executor_.add_node(node_);
    thread_ = std::thread([this] { executor_.spin(); });
    // A cancel() before spin() would be lost, and the destructor would wait for ever.
    eventually([this] { return executor_.is_spinning(); });
  }
  ~Mission()
  {
    tree_ = {};
    executor_.cancel();
    thread_.join();
  }

  // A new mission on the same ROS node, as on the same mission executor.
  void restart() { tree_ = factory_.createTree("Test", board_); }
  void endMission() { tree_ = {}; }
  void stop(bool stop) { board_->set("stop", stop); }

  void halt()
  {
    const auto start = std::chrono::steady_clock::now();
    tree_.haltTree();
    last_tick_ = since(start);
  }
  BT::NodeStatus tick()
  {
    const auto start = std::chrono::steady_clock::now();
    const auto status = tree_.tickExactlyOnce();
    last_tick_ = since(start);
    return status;
  }
  // How long the last tick() or halt() took.
  std::chrono::milliseconds lastTick() const { return last_tick_; }

  // Ticks until the tree is done. RUNNING means that it was not done in time.
  BT::NodeStatus run(std::chrono::milliseconds timeout = 5s)
  {
    auto status = BT::NodeStatus::RUNNING;
    eventually([&] { return (status = tick()) != BT::NodeStatus::RUNNING; }, timeout);
    return status;
  }
  // Ticks for a while and expects the tree to stay in this state.
  void expect(BT::NodeStatus expected, std::chrono::milliseconds duration)
  {
    EXPECT_FALSE(eventually([&] { return tick() != expected; }, duration))
      << "expected " << BT::toStr(expected);
  }

private:
  static std::chrono::milliseconds since(std::chrono::steady_clock::time_point start)
  {
    return std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::steady_clock::now() - start);
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::executors::MultiThreadedExecutor executor_{rclcpp::ExecutorOptions(), 2};
  std::thread thread_;
  BT::BehaviorTreeFactory factory_;
  BT::Blackboard::Ptr board_;
  BT::Tree tree_;
  std::chrono::milliseconds last_tick_{0};
};

// Collects log messages while it exists.
class LogCapture
{
public:
  LogCapture() : previous_(rcutils_logging_get_output_handler())
  {
    text().clear();
    rcutils_logging_set_output_handler(record);
  }
  ~LogCapture() { rcutils_logging_set_output_handler(previous_); }
  static bool contains(const std::string & part)
  {
    std::lock_guard<std::mutex> lock(mutex());
    return text().find(part) != std::string::npos;
  }
  static std::string all()
  {
    std::lock_guard<std::mutex> lock(mutex());
    return text();
  }

private:
  static std::mutex & mutex()
  {
    static std::mutex mutex;
    return mutex;
  }
  static std::string & text()
  {
    static std::string text;
    return text;
  }
  static void record(
    const rcutils_log_location_t *, int, const char *, rcutils_time_point_value_t,
    const char * format, va_list * args)
  {
    char line[1024];
    va_list copy;
    va_copy(copy, *args);
    vsnprintf(line, sizeof(line), format, copy);
    va_end(copy);
    std::lock_guard<std::mutex> lock(mutex());
    text() += std::string(line) + "\n";
  }
  rcutils_logging_output_handler_t previous_;
};

std::string goTo(double x)
{
  return R"(<GoTo action_name="/mock/go_to" execution_id="test" y="0" z="2" tolerance_m="0.3"
             hold_s="1" timeout_s="30" x=")" +
         std::to_string(x) + R"("/>)";
}

// Flies to x=1 until told to stop, then to x=2.
std::string goToThenReplace()
{
  return "<Sequence><ReactiveFallback><ScriptCondition code=\"stop\"/>" + goTo(1) +
         "</ReactiveFallback>" + goTo(2) + "</Sequence>";
}

template <class ActionT>
typename ActionT::Result succeeded()
{
  typename ActionT::Result result;
  result.success = true;
  return result;
}

}  // namespace

// ---- Stopping an action: one tick stops the first goal and sends the next one. ----

TEST(HaltTest, ServerIsMissing)
{
  Mission mission(goToThenReplace());
  ASSERT_EQ(mission.tick(), BT::NodeStatus::RUNNING);
  mission.stop(true);
  EXPECT_EQ(mission.tick(), BT::NodeStatus::RUNNING);
  EXPECT_LE(mission.lastTick(), kLongestTick);
}

TEST(HaltTest, ServerIsDead)
{
  StandInServer<GoTo> server("/mock/go_to", true, true);
  Mission mission(goToThenReplace());
  ASSERT_TRUE(eventually([&] {
    mission.tick();
    return server.goals() == 1 && server.resultRequested(0);
  }));
  server.die();
  mission.stop(true);
  EXPECT_EQ(mission.tick(), BT::NodeStatus::RUNNING);
  EXPECT_LE(mission.lastTick(), kLongestTick);
}

TEST(HaltTest, ServerIsSlowToAccept)
{
  StandInServer<GoTo> server("/mock/go_to", false, true);
  Mission mission(goToThenReplace());
  ASSERT_TRUE(eventually([&] {
    mission.tick();
    return server.goals() == 1;
  }));
  mission.stop(true);
  EXPECT_EQ(mission.tick(), BT::NodeStatus::RUNNING);
  EXPECT_LE(mission.lastTick(), kLongestTick);
  ASSERT_TRUE(server.waitForGoals(2));
  EXPECT_FALSE(server.cancelRequested(0));
  // The cancel reaches the first goal as soon as the server accepts it, without another tick.
  server.answer(0, true);
  EXPECT_TRUE(eventually([&] { return server.cancelRequested(0); }));
  EXPECT_FALSE(server.cancelRequested(1));
}

TEST(HaltTest, ServerNeverAnswersTheCancel)
{
  StandInServer<GoTo> server("/mock/go_to", true, false);
  Mission mission(goToThenReplace());
  ASSERT_TRUE(eventually([&] {
    mission.tick();
    return server.goals() == 1 && server.resultRequested(0);
  }));
  mission.stop(true);
  EXPECT_EQ(mission.tick(), BT::NodeStatus::RUNNING);
  EXPECT_LE(mission.lastTick(), kLongestTick);
  ASSERT_TRUE(server.waitForGoals(2));
  EXPECT_TRUE(eventually([&] { return server.cancelRequested(0); }));
  EXPECT_EQ(server.goal(0).position_enu_m.x, 1.0);
  EXPECT_EQ(server.goal(1).position_enu_m.x, 2.0);
  server.finish(1, server.kSucceeded, succeeded<GoTo>());
  EXPECT_EQ(mission.run(), BT::NodeStatus::SUCCESS);
}

TEST(HaltTest, GoalAcceptedAfterTheMissionEndedIsCancelled)
{
  StandInServer<GoTo> server("/mock/go_to", false, true);
  Mission mission(goTo(1));
  ASSERT_TRUE(eventually([&] {
    mission.tick();
    return server.goals() == 1;
  }));
  mission.endMission();
  server.answer(0, true);
  EXPECT_TRUE(eventually([&] { return server.cancelRequested(0); }));
}

TEST(HaltTest, RosNodesWithTheSameNameAreIndependent)
{
  StandInServer<GoTo> server("/mock/go_to", false, true);
  auto first = std::make_unique<Mission>(goTo(1), 5s, false, "twin");
  ASSERT_TRUE(eventually([&] {
    first->tick();
    return server.goals() == 1;
  }));
  first->endMission();
  Mission second(goTo(2), 5s, false, "twin");
  // The second node does not drop the pending cancel of the first.
  server.answer(0, true);
  EXPECT_TRUE(eventually([&] { return server.cancelRequested(0); }));
  // Nor does it depend on the first, which is not spun any more.
  first.reset();
  ASSERT_TRUE(eventually([&] {
    second.tick();
    return server.goals() == 2;
  }));
  server.answer(1, true);
  server.finish(1, server.kSucceeded, succeeded<GoTo>());
  EXPECT_EQ(second.run(), BT::NodeStatus::SUCCESS);
}

TEST(HaltTest, RosWasShutDown)
{
  // In a process of its own, because ROS cannot be used again afterwards.
  testing::FLAGS_gtest_death_test_style = "threadsafe";
  const auto stop_after_shutdown = [] {
    StandInServer<GoTo> server("/mock/go_to", true, true);
    Mission halted(goTo(1)), ticked(goTo(2));
    EXPECT_TRUE(eventually([&] {
      halted.tick();
      ticked.tick();
      return server.goals() == 2 && server.resultRequested(0) && server.resultRequested(1);
    }));
    rclcpp::shutdown();
    halted.halt();
    EXPECT_LE(halted.lastTick(), kLongestTick);
    EXPECT_EQ(ticked.tick(), BT::NodeStatus::FAILURE);
    EXPECT_LE(ticked.lastTick(), kLongestTick);
    return testing::Test::HasFailure() ? 1 : 0;
  };
  EXPECT_EXIT(std::exit(stop_after_shutdown()), testing::ExitedWithCode(0), "");
}

// ---- Late replies ----

TEST(LateReplyTest, OldGoalNeverTouchesTheNextOneOfTheSameNode)
{
  StandInServer<GoTo> server("/mock/go_to", false, false);
  Mission mission(goTo(1));
  auto next_goal = [&, count = size_t{0}]() mutable {
    ++count;
    return eventually([&] {
      mission.tick();
      return server.goals() == count;
    });
  };
  ASSERT_TRUE(next_goal());
  mission.halt();
  ASSERT_TRUE(next_goal());
  server.answer(1, true);
  ASSERT_TRUE(eventually([&] { return server.resultRequested(1); }));

  // Everything about the first goal arrives only now, while the second one runs.
  server.answer(0, true);
  ASSERT_TRUE(eventually([&] { return server.cancelRequested(0) && server.resultRequested(0); }));
  server.sendFeedback(0);
  server.finish(0, server.kSucceeded, succeeded<GoTo>());
  server.answerCancel(0);
  mission.expect(BT::NodeStatus::RUNNING, 300ms);
  EXPECT_FALSE(server.cancelRequested(1));

  // The other way round: a late refusal must not end a running goal either.
  mission.halt();
  ASSERT_TRUE(next_goal());
  mission.halt();
  ASSERT_TRUE(next_goal());
  server.answer(3, true);
  server.answer(2, false);
  mission.expect(BT::NodeStatus::RUNNING, 300ms);
  server.finish(3, server.kSucceeded, succeeded<GoTo>());
  EXPECT_EQ(mission.run(), BT::NodeStatus::SUCCESS);
}

TEST(LateReplyTest, ManyQuickRestartsWithRepliesInRandomOrder)
{
  constexpr size_t kCycles = 300;
  StandInServer<GoTo> server("/mock/go_to", false, false);
  Mission mission(goTo(1));
  std::mt19937 random(7);
  std::vector<std::function<void()>> pending;
  auto reply_to_some = [&](size_t keep) {
    while (pending.size() > keep) {
      std::swap(pending[random() % pending.size()], pending.back());
      auto reply = std::move(pending.back());
      pending.pop_back();
      reply();
    }
  };
  for (size_t i = 0; i < kCycles; ++i) {
    ASSERT_TRUE(eventually([&] {
      EXPECT_EQ(mission.tick(), BT::NodeStatus::RUNNING) << "cycle " << i;
      return server.goals() == i + 1;
    }));
    pending.emplace_back([&, i, refuse = random() % 4 == 0] { server.answer(i, !refuse); });
    pending.emplace_back([&, i] { server.finish(i, server.kSucceeded, succeeded<GoTo>()); });
    pending.emplace_back([&, i] { server.sendFeedback(i); });
    // The current goal gets its replies only later, after it was stopped.
    mission.halt();
    reply_to_some(random() % 12);
  }
  ASSERT_TRUE(eventually([&] {
    mission.tick();
    return server.goals() == kCycles + 1;
  }));
  server.answer(kCycles, true);
  reply_to_some(0);
  mission.expect(BT::NodeStatus::RUNNING, 300ms);
  EXPECT_FALSE(server.cancelRequested(kCycles));
  server.finish(kCycles, server.kSucceeded, succeeded<GoTo>());
  EXPECT_EQ(mission.run(), BT::NodeStatus::SUCCESS);
}

TEST(LateReplyTest, OldResponseNeverReachesTheNextRequest)
{
  auto node = std::make_shared<rclcpp::Node>("slow_service");
  std::vector<std::shared_ptr<rmw_request_id_t>> requests;
  auto service = node->create_service<BeginExecution>(
    "/mock/begin",
    [&](std::shared_ptr<rmw_request_id_t> header, BeginExecution::Request::SharedPtr) {
      requests.push_back(header);
    });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  Mission mission(R"(<BeginExecution service_name="/mock/begin" execution_id="test"/>)");
  auto next_request = [&, count = size_t{0}]() mutable {
    ++count;
    return eventually([&] {
      mission.tick();
      executor.spin_some();
      return requests.size() == count;
    });
  };
  ASSERT_TRUE(next_request());
  mission.halt();
  ASSERT_TRUE(next_request());
  BeginExecution::Response response;
  response.accepted = false;
  service->send_response(*requests[0], response);
  mission.expect(BT::NodeStatus::RUNNING, 250ms);
  response.accepted = true;
  service->send_response(*requests[1], response);
  EXPECT_EQ(mission.run(), BT::NodeStatus::SUCCESS);
}

TEST(LateReplyTest, StoppedRequestIsNotKept)
{
  auto node = std::make_shared<rclcpp::Node>("silent_service");
  auto service = node->create_service<BeginExecution>(
    "/mock/begin", [](BeginExecution::Request::SharedPtr, BeginExecution::Response::SharedPtr) {});
  Mission mission(R"(<CountingService service_name="/mock/begin"/>)");
  CountingService::waiting.clear();
  for (size_t i = 1; i <= 3; ++i) {
    ASSERT_TRUE(eventually([&] {
      mission.tick();
      return CountingService::waiting.size() == i;
    }));
    mission.halt();
  }
  EXPECT_EQ(CountingService::waiting, std::vector<size_t>({0, 0, 0}));
}

// ---- Hooks ----

TEST(HookTest, OnFeedbackGetsEachMessageOnce)
{
  StandInServer<GoTo> server("/mock/go_to", true, true);
  Mission mission(R"(<ForgivingAction action_name="/mock/go_to"/>)");
  ForgivingAction::distances.clear();
  ASSERT_TRUE(eventually([&] {
    mission.tick();
    return server.goals() == 1 && server.resultRequested(0);
  }));
  GoTo::Feedback feedback;
  for (const float distance : {3.0f, 2.0f}) {
    feedback.distance_m = distance;
    server.sendFeedback(0, feedback);
    EXPECT_TRUE(eventually([&] {
      mission.tick();
      return !ForgivingAction::distances.empty() && ForgivingAction::distances.back() == distance;
    }));
  }
  mission.expect(BT::NodeStatus::RUNNING, 100ms);
  EXPECT_EQ(ForgivingAction::distances, std::vector<float>({3.0f, 2.0f}));
}

TEST(HookTest, OnFailureCanGoOnAnyway)
{
  StandInServer<GoTo> server("/mock/go_to", true, true);
  Mission mission(R"(<ForgivingAction action_name="/mock/go_to"/>)");
  ASSERT_TRUE(eventually([&] {
    mission.tick();
    return server.goals() == 1;
  }));
  server.finish(0, server.kAborted);
  EXPECT_EQ(mission.run(), BT::NodeStatus::SUCCESS);
}

// ---- What the flight nodes send, and what they make of the answer ----

TEST(FlightNodeTest, GoalsCarryEveryPort)
{
  StandInServer<Takeoff> takeoff("/mock/takeoff", true, true);
  StandInServer<GoTo> go_to("/mock/go_to", true, true);
  StandInServer<Land> land("/mock/land", true, true);
  Mission mission(R"(<Sequence>
    <Takeoff action_name="/mock/takeoff" execution_id="run" altitude_m="2.5" timeout_s="11"/>
    <GoTo action_name="/mock/go_to" execution_id="run" x="1" y="2" z="3" tolerance_m="0.25"
          hold_s="4" timeout_s="12"/>
    <Land action_name="/mock/land" execution_id="run" timeout_s="13"/></Sequence>)");
  auto sent = [&](auto & server) {
    return eventually([&] {
      mission.tick();
      return server.goals() == 1;
    });
  };
  ASSERT_TRUE(sent(takeoff));
  EXPECT_EQ(takeoff.goal(0).execution_id, "run");
  EXPECT_FLOAT_EQ(takeoff.goal(0).altitude_m, 2.5f);
  EXPECT_FLOAT_EQ(takeoff.goal(0).timeout_s, 11.0f);
  takeoff.finish(0, takeoff.kSucceeded, succeeded<Takeoff>());
  ASSERT_TRUE(sent(go_to));
  EXPECT_EQ(go_to.goal(0).execution_id, "run");
  EXPECT_DOUBLE_EQ(go_to.goal(0).position_enu_m.x, 1.0);
  EXPECT_DOUBLE_EQ(go_to.goal(0).position_enu_m.y, 2.0);
  EXPECT_DOUBLE_EQ(go_to.goal(0).position_enu_m.z, 3.0);
  EXPECT_FLOAT_EQ(go_to.goal(0).tolerance_m, 0.25f);
  EXPECT_FLOAT_EQ(go_to.goal(0).hold_s, 4.0f);
  EXPECT_FLOAT_EQ(go_to.goal(0).timeout_s, 12.0f);
  go_to.finish(0, go_to.kSucceeded, succeeded<GoTo>());
  ASSERT_TRUE(sent(land));
  EXPECT_EQ(land.goal(0).execution_id, "run");
  EXPECT_FLOAT_EQ(land.goal(0).timeout_s, 13.0f);
  land.finish(0, land.kSucceeded, succeeded<Land>());
  EXPECT_EQ(mission.run(), BT::NodeStatus::SUCCESS);
}

TEST(FlightNodeTest, BeginExecutionFollowsTheAnswer)
{
  auto node = std::make_shared<rclcpp::Node>("begin_server");
  std::string id;
  auto service = node->create_service<BeginExecution>(
    "/mock/begin",
    [&](BeginExecution::Request::SharedPtr request, BeginExecution::Response::SharedPtr response) {
      id = request->execution_id;
      response->accepted = id == "good";
      response->message = "not on the ground";
    });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread thread([&] { executor.spin(); });
  ASSERT_TRUE(eventually([&] { return executor.is_spinning(); }));
  for (const std::string name : {"good", "bad"}) {
    LogCapture log;
    Mission mission(
      R"(<BeginExecution service_name="/mock/begin" execution_id=")" + name + R"("/>)");
    EXPECT_EQ(mission.run(), name == "good" ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE);
    EXPECT_EQ(id, name);
    EXPECT_EQ(log.contains("not on the ground"), name == "bad") << log.all();
  }
  executor.cancel();
  thread.join();
}

TEST(FailureReasonTest, NoServer)
{
  LogCapture log;
  Mission mission(goTo(1), 300ms);
  EXPECT_EQ(mission.run(), BT::NodeStatus::FAILURE);
  EXPECT_TRUE(log.contains("GoTo (/mock/go_to) failed: no server")) << log.all();
}

TEST(FailureReasonTest, Refused)
{
  LogCapture log;
  StandInServer<GoTo> server("/mock/go_to", false, true);
  Mission mission(goTo(1));
  ASSERT_TRUE(eventually([&] {
    mission.tick();
    return server.goals() == 1;
  }));
  server.answer(0, false);
  EXPECT_EQ(mission.run(), BT::NodeStatus::FAILURE);
  EXPECT_TRUE(log.contains("GoTo (/mock/go_to) failed: refused")) << log.all();
}

TEST(FailureReasonTest, TimedOutAndCancelledWhenAcceptedLater)
{
  LogCapture log;
  StandInServer<GoTo> server("/mock/go_to", false, true);
  Mission mission(goTo(1), 500ms);
  EXPECT_EQ(mission.run(), BT::NodeStatus::FAILURE);
  EXPECT_TRUE(log.contains("GoTo (/mock/go_to) failed: timed out")) << log.all();
  ASSERT_EQ(server.goals(), 1u);
  server.answer(0, true);
  EXPECT_TRUE(eventually([&] { return server.cancelRequested(0); }));
}

TEST(FailureReasonTest, EndedByTheServer)
{
  StandInServer<GoTo> server("/mock/go_to", true, true);
  GoTo::Result result;
  result.message = "position lost";
  const std::vector<std::pair<int8_t, std::string>> endings = {
    {server.kAborted, "failed: aborted: position lost"},
    {server.kCanceled, "failed: cancelled by the server: position lost"},
    {server.kSucceeded, "failed: position lost"},  // finished, but success=false
  };
  Mission mission(goTo(1));
  for (size_t i = 0; i < endings.size(); ++i) {
    LogCapture log;
    ASSERT_TRUE(eventually([&] {
      mission.tick();
      return server.goals() == i + 1;
    }));
    server.finish(i, endings[i].first, result);
    EXPECT_EQ(mission.run(), BT::NodeStatus::FAILURE);
    EXPECT_TRUE(log.contains("GoTo (/mock/go_to) " + endings[i].second)) << log.all();
    EXPECT_FALSE(server.cancelRequested(i));
  }
}

TEST(FailureReasonTest, MissingPortIsNamed)
{
  LogCapture log;
  StandInServer<GoTo> server("/mock/go_to", true, true);
  Mission mission(
    R"(<GoTo action_name="/mock/go_to" execution_id="test" x="{pad_x}" y="0" z="2"
             tolerance_m="0.3" hold_s="1" timeout_s="30"/>)");
  EXPECT_EQ(mission.run(), BT::NodeStatus::FAILURE);
  EXPECT_TRUE(log.contains("pad_x")) << log.all();
  EXPECT_EQ(server.goals(), 0u);
}

// ---- A hook that does not decide ends the mission with a clear error. ----

namespace
{

std::string errorOf(Mission & mission)
{
  try {
    return "no error, but " + BT::toStr(mission.run());
  } catch (const std::exception & error) {
    return error.what();
  }
}

}  // namespace

TEST(UndecidedHookTest, OnResultAndOnFailure)
{
  StandInServer<GoTo> server("/mock/go_to", true, true);
  Mission mission(R"(<UndecidedAction name="MyNode" action_name="/mock/go_to"/>)");
  for (const auto & [status, hook] : std::vector<std::pair<int8_t, std::string>>{
         {server.kSucceeded, "onResult"}, {server.kAborted, "onFailure"}}) {
    const auto i = server.goals();
    ASSERT_TRUE(eventually([&] {
      mission.tick();
      return server.goals() == i + 1;
    }));
    server.finish(i, status);
    // Two ticks would crash without the error.
    ASSERT_FALSE(eventually([&] { return mission.tick() != BT::NodeStatus::RUNNING; }, 0ms));
    const auto error = errorOf(mission);
    EXPECT_NE(
      error.find("MyNode: " + hook + "() must return SUCCESS or FAILURE, not RUNNING"),
      std::string::npos)
      << error;
    mission.halt();
  }
}

TEST(UndecidedHookTest, OnResponse)
{
  auto node = std::make_shared<rclcpp::Node>("begin_server");
  auto service = node->create_service<BeginExecution>(
    "/mock/begin", [](BeginExecution::Request::SharedPtr, BeginExecution::Response::SharedPtr) {});
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread thread([&] { executor.spin(); });
  ASSERT_TRUE(eventually([&] { return executor.is_spinning(); }));
  {
    Mission mission(R"(<UndecidedService name="MyNode" service_name="/mock/begin"/>)");
    const auto error = errorOf(mission);
    EXPECT_NE(
      error.find("MyNode: onResponse() must return SUCCESS or FAILURE, not SKIPPED"),
      std::string::npos)
      << error;
  }
  executor.cancel();
  thread.join();
}

// ---- Conditions ----

namespace
{

class Detector
{
public:
  Detector()
  : node_(std::make_shared<rclcpp::Node>("detector")),
    publisher_(node_->create_publisher<Detection3DArray>("/mock/detections", 10))
  {
  }
  bool waitForSubscribers(size_t count)
  {
    return eventually([&] { return publisher_->get_subscription_count() == count; });
  }
  void report(size_t targets)
  {
    Detection3DArray message;
    message.detections.resize(targets);
    publisher_->publish(message);
  }

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<Detection3DArray>::SharedPtr publisher_;
};

const char * const kVisible = R"(<TargetVisible topic_name="/mock/detections" max_age_s="0.5"/>)";
const char * const kDetected = R"(<TargetDetected topic_name="/mock/detections"/>)";

}  // namespace

TEST(ConditionTest, VisibleDoesNotFlickerWithASlowerDetector)
{
  Detector detector;
  Mission mission(kVisible);
  EXPECT_EQ(mission.tick(), BT::NodeStatus::FAILURE);
  ASSERT_TRUE(detector.waitForSubscribers(1));
  detector.report(1);
  ASSERT_TRUE(eventually([&] { return mission.tick() == BT::NodeStatus::SUCCESS; }));
  // Tree at 20 Hz, detector at 10 Hz.
  for (int i = 0; i < 40; ++i) {
    if (i % 2 == 0) {
      detector.report(1);
    }
    EXPECT_EQ(mission.tick(), BT::NodeStatus::SUCCESS) << "tick " << i;
    std::this_thread::sleep_for(50ms);
  }
}

TEST(ConditionTest, VisibleEndsWhenNothingIsSeen)
{
  Detector detector;
  Mission mission(R"(<TargetVisible topic_name="/mock/detections" max_age_s="60"/>)");
  ASSERT_TRUE(detector.waitForSubscribers(1));
  detector.report(2);
  ASSERT_TRUE(eventually([&] { return mission.tick() == BT::NodeStatus::SUCCESS; }));
  detector.report(0);
  EXPECT_TRUE(eventually([&] { return mission.tick() == BT::NodeStatus::FAILURE; }, kLongestTick));
}

TEST(ConditionTest, VisibleExpiresWhenTheDetectorGoesSilent)
{
  Detector detector;
  Mission mission(kVisible);
  ASSERT_TRUE(detector.waitForSubscribers(1));
  detector.report(1);
  ASSERT_TRUE(eventually([&] { return mission.tick() == BT::NodeStatus::SUCCESS; }));
  mission.expect(BT::NodeStatus::SUCCESS, 300ms);
  std::this_thread::sleep_for(300ms);
  mission.expect(BT::NodeStatus::FAILURE, 200ms);
}

TEST(ConditionTest, DetectedStaysTrueUntilTheMissionEnds)
{
  Detector detector;
  Mission mission(kDetected);
  ASSERT_TRUE(detector.waitForSubscribers(1));
  detector.report(0);
  mission.expect(BT::NodeStatus::FAILURE, 200ms);
  // Seen for one message only, between two ticks.
  detector.report(1);
  detector.report(0);
  std::this_thread::sleep_for(200ms);
  EXPECT_EQ(mission.tick(), BT::NodeStatus::SUCCESS);
  mission.halt();
  mission.expect(BT::NodeStatus::SUCCESS, 700ms);
  mission.restart();
  mission.expect(BT::NodeStatus::FAILURE, 200ms);
}

TEST(ConditionTest, TopicMustBeKnownWhenTheTreeIsCreated)
{
  EXPECT_THROW(Mission(R"(<TargetDetected topic_name="{unset}"/>)"), BT::RuntimeError);
}

TEST(ConditionTest, NotANumberMeansTooOld)
{
  Detector detector;
  Mission mission(R"(<TargetVisible topic_name="/mock/detections" max_age_s="nan"/>)");
  ASSERT_TRUE(detector.waitForSubscribers(1));
  detector.report(1);
  mission.expect(BT::NodeStatus::FAILURE, 300ms);
}

TEST(TimerTest, NotANumberMeansTheTimeIsOver)
{
  Mission wait(R"(<Wait seconds="nan"/>)");
  EXPECT_EQ(wait.tick(), BT::NodeStatus::SUCCESS);
  Mission limit(R"(<TimeLimit seconds="nan"><Wait seconds="60"/></TimeLimit>)");
  EXPECT_EQ(limit.tick(), BT::NodeStatus::FAILURE);
}

// ---- Mission time follows the simulator's clock ----

TEST(SimTimeTest, Wait)
{
  Mission mission(R"(<Wait seconds="0.2"/>)", 5s, true);
  // Before the first clock message the time reads 0. The jump to the present is not a wait.
  ASSERT_EQ(mission.tick(), BT::NodeStatus::RUNNING);
  SimClock clock;
  ASSERT_TRUE(eventually([&] {
    clock.set(100.0);
    return true;
  }));
  mission.expect(BT::NodeStatus::RUNNING, 400ms);
  clock.set(100.1);
  mission.expect(BT::NodeStatus::RUNNING, 300ms);
  clock.set(100.3);
  EXPECT_EQ(mission.tick(), BT::NodeStatus::SUCCESS);
}

TEST(SimTimeTest, TimeLimitStopsItsChild)
{
  SimClock clock;
  clock.set(100.0);
  StandInServer<GoTo> server("/mock/go_to", true, true);
  Mission mission("<TimeLimit seconds=\"0.2\">" + goTo(1) + "</TimeLimit>", 5s, true);
  clock.set(100.0);
  ASSERT_TRUE(eventually([&] {
    mission.tick();
    return server.goals() == 1 && server.resultRequested(0);
  }));
  mission.expect(BT::NodeStatus::RUNNING, 400ms);
  clock.set(100.3);
  EXPECT_EQ(mission.tick(), BT::NodeStatus::FAILURE);
  EXPECT_LE(mission.lastTick(), kLongestTick);
  EXPECT_TRUE(eventually([&] { return server.cancelRequested(0); }));
}

TEST(SimTimeTest, ServerTimeout)
{
  SimClock clock;
  clock.set(100.0);
  StandInServer<GoTo> server("/mock/go_to", false, true);
  Mission mission(goTo(1), 200ms, true);
  clock.set(100.0);
  ASSERT_TRUE(eventually([&] {
    mission.tick();
    return server.goals() == 1;
  }));
  mission.expect(BT::NodeStatus::RUNNING, 400ms);
  clock.set(100.3);
  EXPECT_EQ(mission.tick(), BT::NodeStatus::FAILURE);
}

TEST(SimTimeTest, DetectionsExpire)
{
  SimClock clock;
  clock.set(100.0);
  Detector detector;
  Mission mission(kVisible, 5s, true);
  clock.set(100.0);
  ASSERT_TRUE(detector.waitForSubscribers(1));
  detector.report(1);
  ASSERT_TRUE(eventually([&] { return mission.tick() == BT::NodeStatus::SUCCESS; }));
  mission.expect(BT::NodeStatus::SUCCESS, 700ms);
  clock.set(100.6);
  EXPECT_EQ(mission.tick(), BT::NodeStatus::FAILURE);
}

TEST(SimTimeTest, TimeLimitStartsNothingWhenTheTimeIsOver)
{
  SimClock clock;
  clock.set(100.0);
  StandInServer<GoTo> server("/mock/go_to", true, true);
  Mission mission(
    "<TimeLimit seconds=\"1\"><Sequence><Wait seconds=\"2\"/>" + goTo(1) +
      "</Sequence></TimeLimit>",
    5s, true);
  clock.set(100.0);
  ASSERT_EQ(mission.tick(), BT::NodeStatus::RUNNING);
  clock.set(103.0);
  EXPECT_EQ(mission.tick(), BT::NodeStatus::FAILURE);
  EXPECT_FALSE(server.waitForGoals(1, 500ms));
}

TEST(SimTimeTest, TimersKeepTheirTimeWhenTheClockGoesBack)
{
  SimClock clock;
  clock.set(100.0);
  Mission mission(R"(<Wait seconds="1"/>)", 5s, true);
  clock.set(100.0);
  ASSERT_EQ(mission.tick(), BT::NodeStatus::RUNNING);
  clock.set(100.6);
  ASSERT_EQ(mission.tick(), BT::NodeStatus::RUNNING);
  clock.set(1.0);
  ASSERT_EQ(mission.tick(), BT::NodeStatus::RUNNING);
  clock.set(1.6);
  EXPECT_EQ(mission.tick(), BT::NodeStatus::SUCCESS);
}

TEST(SimTimeTest, DetectionOfUnknownAgeIsTooOld)
{
  Detector detector;
  Mission mission(kVisible, 5s, true);
  ASSERT_TRUE(detector.waitForSubscribers(1));
  // Received before the clock started.
  detector.report(1);
  mission.expect(BT::NodeStatus::FAILURE, 300ms);
  SimClock clock;
  clock.set(100.0);
  clock.set(102.0);
  EXPECT_EQ(mission.tick(), BT::NodeStatus::FAILURE);
  detector.report(1);
  ASSERT_TRUE(eventually([&] { return mission.tick() == BT::NodeStatus::SUCCESS; }));
  // The clock goes back while the detection is fresh.
  clock.set(1.0);
  EXPECT_EQ(mission.tick(), BT::NodeStatus::FAILURE);
  detector.report(1);
  EXPECT_TRUE(eventually([&] { return mission.tick() == BT::NodeStatus::SUCCESS; }));
}

TEST(SimTimeTest, ExpiredDetectionStaysExpiredWhenTheClockGoesBack)
{
  SimClock clock;
  clock.set(100.0);
  Detector detector;
  Mission mission(kVisible, 5s, true);
  clock.set(100.0);
  ASSERT_TRUE(detector.waitForSubscribers(1));
  detector.report(1);
  ASSERT_TRUE(eventually([&] { return mission.tick() == BT::NodeStatus::SUCCESS; }));
  // It must not come back when the clock reaches the same time again either.
  for (const double time : {101.0, 1.0, 100.1}) {
    clock.set(time);
    EXPECT_EQ(mission.tick(), BT::NodeStatus::FAILURE) << time;
  }
}

TEST(SimTimeTest, DetectedDoesNotDependOnTheClock)
{
  Detector detector;
  Mission mission(kDetected, 5s, true);
  ASSERT_TRUE(detector.waitForSubscribers(1));
  detector.report(1);  // before the clock started
  EXPECT_TRUE(eventually([&] { return mission.tick() == BT::NodeStatus::SUCCESS; }));
  SimClock clock;
  for (const double time : {100.0, 1.0}) {
    clock.set(time);
    EXPECT_EQ(mission.tick(), BT::NodeStatus::SUCCESS) << time;
  }
}
