#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdlib>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <random>
#include <string>
#include <thread>
#include <tuple>
#include <vector>

#include <behaviortree_ros2/plugins.hpp>
#include <flight_interfaces/action/go_to.hpp>
#include <flight_interfaces/action/hold.hpp>
#include <flight_interfaces/action/land.hpp>
#include <flight_interfaces/action/takeoff.hpp>
#include <flight_interfaces/srv/begin_mission.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rcutils/logging.h>
#include <vision_msgs/msg/detection3_d_array.hpp>

#include "mission_executor/flight_node.hpp"
#include "mission_executor/ros_nodes.hpp"
#include "test_support.hpp"

using namespace std::chrono_literals;
using flight_interfaces::action::GoTo;
using flight_interfaces::action::Hold;
using flight_interfaces::action::Land;
using flight_interfaces::action::Takeoff;
using flight_interfaces::srv::BeginMission;
using mission_executor::FlightMission;
using Code = mission_executor::FlightCode;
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
class UndecidedService : public mission_executor::ServiceNode<BeginMission>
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
  void onFeedback(const Feedback & feedback) override
  {
    distances.push_back(feedback.distance_remaining);
  }
  BT::NodeStatus onFailure(mission_executor::Failure) override { return BT::NodeStatus::SUCCESS; }
};
// What a student's own flight node may want: the clock, the place where it ended, and the code.
class RelativeGoTo : public mission_executor::FlightNode<GoTo>
{
public:
  using FlightNode::FlightNode;
  static inline double final_x;
  static inline std::vector<int> codes;
  bool setGoal(Goal & goal) override
  {
    goal.target.header.frame_id = "body_level";
    goal.target.header.stamp = now();
    return true;
  }
  BT::NodeStatus onResult(const Result & result) override
  {
    final_x = result.final_pose.pose.position.x;
    codes.push_back(code());
    return FlightNode::onResult(result);
  }
  BT::NodeStatus onFailure(mission_executor::Failure) override
  {
    codes.push_back(code());
    return code() == Code::OUTSIDE_LIMITS ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }
};

// Counts the requests that are still waiting for a response when it sends a new one.
class CountingService : public mission_executor::ServiceNode<BeginMission>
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
    factory_.registerNodeType<RelativeGoTo>("RelativeGoTo", params);
    factory_.registerNodeType<UndecidedAction>("UndecidedAction", params);
    factory_.registerNodeType<UndecidedService>("UndecidedService", params);
    factory_.registerBehaviorTreeFromText(
      R"(<root BTCPP_format="4"><BehaviorTree ID="Test">)" + body + "</BehaviorTree></root>");
    board_ = BT::Blackboard::create();
    board_->set("stop", false);
    board_->set("code", 0);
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
  void restart()
  {
    flight = std::make_shared<FlightMission>("test");
    FlightMission::share(flight, *board_);
    tree_ = factory_.createTree("Test", BT::Blackboard::create(board_));
  }
  void endMission() { tree_ = {}; }
  void stop(bool stop) { board_->set("stop", stop); }
  int code() { return board_->get<int>("code"); }
  std::shared_ptr<FlightMission> flight;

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
  return R"(<GoTo action_name="/mock/go_to" code="{@code}" frame="mission" y="0" z="2" x=")" +
         std::to_string(x) + R"("/>)";
}

// Flies to x=1 until told to stop, then to x=2.
std::string goToThenReplace()
{
  return "<Sequence><ReactiveFallback><ScriptCondition code=\"@stop\"/>" + goTo(1) +
         "</ReactiveFallback>" + goTo(2) + "</Sequence>";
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
  EXPECT_EQ(server.goal(0).target.point.x, 1.0);
  EXPECT_EQ(server.goal(1).target.point.x, 2.0);
  server.finish(1, server.kSucceeded);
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
  server.finish(1, server.kSucceeded);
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
  server.finish(0, server.kSucceeded);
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
  server.finish(3, server.kSucceeded);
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
    pending.emplace_back([&, i] { server.finish(i, server.kSucceeded); });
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
  server.finish(kCycles, server.kSucceeded);
  EXPECT_EQ(mission.run(), BT::NodeStatus::SUCCESS);
}

TEST(LateReplyTest, OldResponseNeverReachesTheNextRequest)
{
  auto node = std::make_shared<rclcpp::Node>("slow_service");
  std::vector<std::shared_ptr<rmw_request_id_t>> requests;
  auto service = node->create_service<BeginMission>(
    "/mock/begin", [&](std::shared_ptr<rmw_request_id_t> header, BeginMission::Request::SharedPtr) {
      requests.push_back(header);
    });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  Mission mission(R"(<BeginMission service_name="/mock/begin"/>)");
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
  BeginMission::Response response;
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
  auto service = node->create_service<BeginMission>(
    "/mock/begin", [](BeginMission::Request::SharedPtr, BeginMission::Response::SharedPtr) {});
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
    feedback.distance_remaining = distance;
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

namespace
{

template <class ServerT>
bool sent(Mission & mission, ServerT & server, size_t count = 1)
{
  return eventually([&] {
    mission.tick();
    return server.goals() == count;
  });
}

// Answers each BeginMission with the same words.
class BeginServer
{
public:
  BeginServer(uint16_t code, const std::string & message)
  : node_(std::make_shared<rclcpp::Node>("begin_server"))
  {
    service_ = node_->create_service<BeginMission>(
      "/mock/begin",
      [this, code, message](
        BeginMission::Request::SharedPtr request, BeginMission::Response::SharedPtr response) {
        this->request = *request;
        response->accepted = code == Code::OK;
        response->limits.min_height = 0.5f;
        response->code = code;
        response->message = message;
      });
    executor_.add_node(node_);
    thread_ = std::thread([this] { executor_.spin(); });
    eventually([this] { return executor_.is_spinning(); });
  }
  ~BeginServer()
  {
    executor_.cancel();
    thread_.join();
  }
  BeginMission::Request request;  // read it only when the node is done

private:
  rclcpp::Node::SharedPtr node_;
  rclcpp::Service<BeginMission>::SharedPtr service_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::thread thread_;
};

}  // namespace

TEST(FlightNodeTest, GoalsCarryEveryPort)
{
  StandInServer<Takeoff> takeoff("/mock/takeoff", true, true);
  StandInServer<GoTo> go_to("/mock/go_to", true, true);
  StandInServer<Hold> hold("/mock/hold", true, true);
  StandInServer<Land> land("/mock/land", true, true);
  Mission mission(R"(<Sequence>
    <Takeoff action_name="/mock/takeoff" height="2.5" max_climb_speed="0.5" timeout="11"/>
    <GoTo action_name="/mock/go_to" x="1" y="2" z="3" frame="takeoff" heading_mode="angle"
          heading="0.5" max_horizontal_speed="1.5" max_vertical_speed="0.75" max_yaw_rate="0.25"
          tolerance="0.125" settle_time="4" timeout="12"/>
    <Hold action_name="/mock/hold" duration="7"/>
    <Hold action_name="/mock/hold" until_replaced="true"/>
    <Land action_name="/mock/land"/></Sequence>)");
  ASSERT_TRUE(sent(mission, takeoff));
  EXPECT_EQ(takeoff.goal(0).mission_id, "test");
  EXPECT_EQ(takeoff.goal(0).sequence, 1u);
  EXPECT_FLOAT_EQ(takeoff.goal(0).height, 2.5f);
  EXPECT_FLOAT_EQ(takeoff.goal(0).max_climb_speed, 0.5f);
  EXPECT_FLOAT_EQ(takeoff.goal(0).timeout, 11.0f);
  takeoff.finish(0, takeoff.kSucceeded);

  ASSERT_TRUE(sent(mission, go_to));
  const auto goal = go_to.goal(0);
  EXPECT_EQ(goal.mission_id, "test");
  EXPECT_EQ(goal.sequence, 2u);
  EXPECT_EQ(goal.target.header.frame_id, "takeoff");
  EXPECT_DOUBLE_EQ(goal.target.point.x, 1.0);
  EXPECT_DOUBLE_EQ(goal.target.point.y, 2.0);
  EXPECT_DOUBLE_EQ(goal.target.point.z, 3.0);
  EXPECT_EQ(goal.heading_mode, GoTo::Goal::HEADING_ANGLE);
  EXPECT_FLOAT_EQ(goal.heading, 0.5f);
  EXPECT_FLOAT_EQ(goal.max_horizontal_speed, 1.5f);
  EXPECT_FLOAT_EQ(goal.max_vertical_speed, 0.75f);
  EXPECT_FLOAT_EQ(goal.max_yaw_rate, 0.25f);
  EXPECT_FLOAT_EQ(goal.tolerance, 0.125f);
  EXPECT_FLOAT_EQ(goal.settle_time, 4.0f);
  EXPECT_FLOAT_EQ(goal.timeout, 12.0f);
  go_to.finish(0, go_to.kSucceeded);

  ASSERT_TRUE(sent(mission, hold));
  EXPECT_EQ(hold.goal(0).mission_id, "test");
  EXPECT_EQ(hold.goal(0).sequence, 3u);
  EXPECT_FLOAT_EQ(hold.goal(0).duration, 7.0f);
  EXPECT_FALSE(hold.goal(0).until_replaced);
  hold.finish(0, hold.kSucceeded);
  ASSERT_TRUE(sent(mission, hold, 2));
  EXPECT_FLOAT_EQ(hold.goal(1).duration, 0.0f);
  EXPECT_TRUE(hold.goal(1).until_replaced);
  hold.finish(1, hold.kSucceeded);

  ASSERT_TRUE(sent(mission, land));
  EXPECT_EQ(land.goal(0).mission_id, "test");
  EXPECT_EQ(land.goal(0).sequence, 5u);
  land.finish(0, land.kSucceeded);
  EXPECT_EQ(mission.run(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(mission.flight->cancelled_through, 0u);
}

TEST(FlightNodeTest, WhatATreeLeavesOutIsLeftToTheAdapter)
{
  StandInServer<GoTo> go_to("/mock/go_to", true, true);
  Mission mission(goTo(1));
  const auto before = rclcpp::Clock().now();
  ASSERT_TRUE(sent(mission, go_to));
  auto goal = go_to.goal(0);
  // body_level needs to know when. The stamp says when the goal was sent.
  const auto age =
    (rclcpp::Time(goal.target.header.stamp).nanoseconds() - before.nanoseconds()) * 1e-9;
  EXPECT_GE(age, 0.0);
  EXPECT_LT(age, 5.0);
  GoTo::Goal expected;
  expected.mission_id = "test";
  expected.sequence = 1;
  expected.target.header.frame_id = "mission";
  expected.target.point.x = 1.0;
  expected.target.point.z = 2.0;
  expected.target.header.stamp = goal.target.header.stamp;
  expected.face_point.header.stamp = goal.face_point.header.stamp;
  EXPECT_EQ(goal, expected);
}

TEST(FlightNodeTest, EveryWayToFace)
{
  StandInServer<GoTo> go_to("/mock/go_to", true, true);
  const auto flies = [](const std::string & heading) {
    return R"(<GoTo action_name="/mock/go_to" frame="mission" x="1" y="0" z="2" )" + heading + "/>";
  };
  Mission mission(
    "<Sequence>" + flies("") + flies(R"(heading_mode="keep")") +
    flies(R"(heading_mode="face_path")") +
    flies(R"(heading_mode="face_point" face_x="4" face_y="5" face_frame="takeoff")") +
    "</Sequence>");
  using Goal = GoTo::Goal;
  const std::vector<uint8_t> modes = {
    Goal::HEADING_KEEP, Goal::HEADING_KEEP, Goal::HEADING_FACE_PATH, Goal::HEADING_FACE_POINT};
  for (size_t i = 0; i < modes.size(); ++i) {
    ASSERT_TRUE(sent(mission, go_to, i + 1));
    EXPECT_EQ(go_to.goal(i).heading_mode, modes[i]);
    go_to.finish(i, go_to.kSucceeded);
  }
  EXPECT_EQ(go_to.goal(3).face_point.header.frame_id, "takeoff");
  EXPECT_DOUBLE_EQ(go_to.goal(3).face_point.point.x, 4.0);
  EXPECT_DOUBLE_EQ(go_to.goal(3).face_point.point.y, 5.0);
  EXPECT_EQ(mission.run(), BT::NodeStatus::SUCCESS);

  // A mistake is named, and nothing is sent.
  const std::vector<std::pair<std::string, std::string>> mistakes = {
    {R"(heading="1.5")", "heading_mode 'keep' does not use heading"},
    {R"(heading_mode="angle")", "heading"},
    {R"(heading_mode="north")", "unknown heading_mode 'north'"},
    {R"(heading_mode="face_point" face_x="1" face_y="1")", "face_frame"},
    {R"(heading_mode="angle" heading="1" face_x="1")", "does not use face_x"}};
  for (const auto & [heading, reason] : mistakes) {
    LogCapture log;
    Mission wrong(flies(heading));
    EXPECT_EQ(wrong.run(), BT::NodeStatus::FAILURE) << heading;
    EXPECT_TRUE(log.contains(reason)) << log.all();
  }
  EXPECT_EQ(go_to.goals(), modes.size());
}

TEST(FlightNodeTest, BeginMissionFollowsTheAnswer)
{
  using Begin = FlightMission::Begin;
  for (const uint16_t code : {Code::OK, Code::NOT_READY}) {
    BeginServer server(code, "PX4 has no valid position");
    LogCapture log;
    Mission mission(
      R"(<BeginMission service_name="/mock/begin" code="{@code}" max_radius="20" min_height="2"
                       max_height="5"/>)");
    EXPECT_EQ(mission.flight->begin, Begin::kNotSent);
    const bool ok = code == Code::OK;
    EXPECT_EQ(mission.run(), ok ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE);
    EXPECT_EQ(server.request.mission_id, "test");
    EXPECT_FLOAT_EQ(server.request.limits.max_radius, 20.0f);
    EXPECT_FLOAT_EQ(server.request.limits.max_horizontal_speed, 0.0f);
    EXPECT_TRUE(server.request.limits.set_heights);
    EXPECT_FLOAT_EQ(server.request.limits.min_height, 2.0f);
    EXPECT_FLOAT_EQ(server.request.limits.max_height, 5.0f);
    EXPECT_EQ(mission.code(), code);
    EXPECT_EQ(mission.flight->begin, ok ? Begin::kAccepted : Begin::kRefused);
    EXPECT_EQ(log.contains("PX4 has no valid position"), !ok) << log.all();
    ASSERT_EQ(mission.flight->cause.has_value(), !ok);
    if (!ok) {
      EXPECT_EQ(mission.flight->cause->code, Code::NOT_READY);
    }
  }
  BeginServer server(Code::OK, "");
  Mission plain(R"(<BeginMission service_name="/mock/begin"/>)");
  EXPECT_EQ(plain.run(), BT::NodeStatus::SUCCESS);
  EXPECT_FALSE(server.request.limits.set_heights);
  EXPECT_EQ(plain.flight->min_height, 0.5);
  Mission half(R"(<BeginMission service_name="/mock/begin" max_height="5"/>)");
  EXPECT_EQ(half.run(), BT::NodeStatus::FAILURE);
  EXPECT_EQ(half.flight->begin, Begin::kNotSent);
}

TEST(FlightNodeTest, TheCodeDecidesAndNotTheText)
{
  StandInServer<GoTo> go_to("/mock/go_to", true, true);
  // Tries the second place only if the first one is outside the limits.
  Mission mission(
    "<Fallback>" + goTo(1) + R"(<Sequence><ScriptCondition code="@code == 105"/>)" + goTo(2) +
    "</Sequence></Fallback>");
  size_t goals = 0;
  for (const auto & [code, text, goes_on] :
       {std::tuple{Code::OUTSIDE_LIMITS, "", true},
        std::tuple{Code::WRONG_PHASE, "outside", false}}) {
    ASSERT_TRUE(sent(mission, go_to, ++goals));
    go_to.finish(goals - 1, go_to.kAborted, ending<GoTo>(code, text));
    if (goes_on) {
      ASSERT_TRUE(sent(mission, go_to, ++goals));
      go_to.finish(goals - 1, go_to.kSucceeded);
    }
    EXPECT_EQ(mission.run(), goes_on ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE);
    EXPECT_EQ(mission.code(), goes_on ? Code::OK : code);
  }
  // Nor does the way in which the action ended.
  ASSERT_TRUE(sent(mission, go_to, ++goals));
  go_to.finish(goals - 1, go_to.kSucceeded, ending<GoTo>(Code::WRONG_PHASE));
  EXPECT_EQ(mission.run(), BT::NodeStatus::FAILURE);
  EXPECT_EQ(mission.code(), Code::WRONG_PHASE);
}

TEST(FlightNodeTest, OwnNodeSeesTheClockTheResultAndTheCode)
{
  StandInServer<GoTo> go_to("/mock/go_to", true, true);
  Mission mission(R"(<RelativeGoTo action_name="/mock/go_to"/>)", 300ms);
  auto result = ending<GoTo>(Code::OK);
  result.final_pose.pose.position.x = 4;
  ASSERT_TRUE(sent(mission, go_to));
  EXPECT_GT(rclcpp::Time(go_to.goal(0).target.header.stamp).nanoseconds(), 0);
  go_to.finish(0, go_to.kSucceeded, result);
  EXPECT_EQ(mission.run(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(RelativeGoTo::final_x, 4);
  ASSERT_TRUE(sent(mission, go_to, 2));
  go_to.finish(1, go_to.kAborted, ending<GoTo>(Code::OUTSIDE_LIMITS));
  EXPECT_EQ(mission.run(), BT::NodeStatus::SUCCESS);
  go_to.die();  // no answer, so no code either, and not the last one
  EXPECT_EQ(mission.run(), BT::NodeStatus::FAILURE);
  EXPECT_EQ(RelativeGoTo::codes, std::vector<int>({Code::OK, Code::OUTSIDE_LIMITS, -1}));
}

// The example is what students copy.
TEST(ExampleTest, Airborne)
{
  auto node = std::make_shared<rclcpp::Node>("example_airborne");
  auto publisher = node->create_publisher<VehicleState>("/mock/state", 10);
  BT::BehaviorTreeFactory factory;
  RegisterRosNode(factory, EXAMPLE_COPY_a, BT::RosNodeParams(node));
  auto tree = factory.createTreeFromText(
    R"(<root BTCPP_format="4"><BehaviorTree ID="Test">
         <Airborne topic_name="/mock/state" max_age_s="5"/></BehaviorTree></root>)");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  using V = VehicleState;
  for (const auto & [phase, ground, armed, airborne] :
       std::vector<std::tuple<int, int, bool, bool>>{
         {V::PHASE_IDLE, V::GROUND_CAN_BE_PREPARED, false, false},
         {V::PHASE_IDLE, V::GROUND_UNKNOWN, false, false},
         {V::PHASE_TAKING_OFF, V::GROUND_UNKNOWN, true, true},
         {V::PHASE_MOVING, V::GROUND_UNKNOWN, true, true},
         {V::PHASE_LANDING, V::GROUND_UNKNOWN, true, true},
         {V::PHASE_LANDING, V::GROUND_SAFE, false, false},
         {V::PHASE_HANDED_OVER, V::GROUND_UNKNOWN, true, false}}) {
    V state;
    state.phase = phase;
    state.ground = ground;
    state.armed = armed;
    ASSERT_TRUE(eventually(
      [&] {
        publisher->publish(state);
        executor.spin_some();
        return (tree.tickExactlyOnce() == BT::NodeStatus::SUCCESS) == airborne;
      },
      1s))
      << phase << " " << ground;
    // Nothing left of the state before: the newest message decides, again.
    std::this_thread::sleep_for(20ms);
    executor.spin_some();
    EXPECT_EQ(tree.tickExactlyOnce() == BT::NodeStatus::SUCCESS, airborne)
      << phase << " " << ground;
  }
}

// ---- A goal to the side that is refused near the ground ----

namespace
{

// The adapter's answer, with PX4's place of the drone.
GoTo::Result at(double z, uint16_t code = Code::OK, double x = 3)
{
  auto result = ending<GoTo>(code, code == Code::OK ? "" : "climb first");
  result.final_pose.header.frame_id = "mission";
  result.final_pose.pose.position.x = x;
  result.final_pose.pose.position.y = -2;
  result.final_pose.pose.position.z = z;
  return result;
}
std::string travel(const std::string & more)
{
  return R"(<GoTo action_name="/mock/go_to" code="{@code}" )" + more + "/>";
}
const std::string kAcross = R"(frame="mission" x="9" y="0" z="2")";

}  // namespace

TEST(ClimbFirstTest, LowDroneClimbsStraightUpAndThenGoes)
{
  StandInServer<GoTo> server("/mock/go_to", true, true);
  Mission mission(travel(kAcross + R"( max_horizontal_speed="3" max_vertical_speed="0.5")"));
  LogCapture log;
  for (size_t i = 0; i < 6; i += 3) {  // the second time shows that nothing is left of the first
    ASSERT_TRUE(sent(mission, server, i + 1));
    server.finish(i, server.kAborted, at(0.6, Code::OUTSIDE_LIMITS));
    ASSERT_TRUE(sent(mission, server, i + 2));
    const auto climb = server.goal(i + 1);
    EXPECT_EQ(climb.target.header.frame_id, "mission");
    EXPECT_DOUBLE_EQ(climb.target.point.x, 3);
    EXPECT_DOUBLE_EQ(climb.target.point.y, -2);
    EXPECT_DOUBLE_EQ(climb.target.point.z, 1.4);
    EXPECT_EQ(climb.heading_mode, GoTo::Goal::HEADING_KEEP);
    EXPECT_FLOAT_EQ(climb.max_vertical_speed, 0.5f);
    EXPECT_EQ(climb.sequence, i + 2);
    server.finish(i + 1, server.kSucceeded, at(1.35));
    ASSERT_TRUE(sent(mission, server, i + 3));
    const auto again = server.goal(i + 2);
    EXPECT_DOUBLE_EQ(again.target.point.x, 9);
    EXPECT_DOUBLE_EQ(again.target.point.z, 2);
    EXPECT_FLOAT_EQ(again.max_horizontal_speed, 3.0f);
    EXPECT_EQ(again.sequence, i + 3);
    server.finish(i + 2, server.kSucceeded, at(2, Code::OK, 9));
    EXPECT_EQ(mission.run(), BT::NodeStatus::SUCCESS);
    EXPECT_EQ(mission.code(), Code::OK);
  }
  EXPECT_FALSE(mission.flight->cause) << mission.flight->cause->text;
  EXPECT_EQ(mission.flight->cancelled_through, 0u);
  EXPECT_TRUE(log.contains("climbs to 1.4 m first, because the goal was refused: climb first"))
    << log.all();
}

TEST(ClimbFirstTest, ItClimbsOnlyOnce)
{
  StandInServer<GoTo> server("/mock/go_to", true, true);
  Mission mission(travel(kAcross));
  ASSERT_TRUE(sent(mission, server, 1));
  server.finish(0, server.kAborted, at(0.6, Code::OUTSIDE_LIMITS));
  ASSERT_TRUE(sent(mission, server, 2));
  server.finish(1, server.kSucceeded, at(1.3));
  ASSERT_TRUE(sent(mission, server, 3));
  server.finish(2, server.kAborted, at(0.9, Code::OUTSIDE_LIMITS));
  EXPECT_EQ(mission.run(), BT::NodeStatus::FAILURE);
  EXPECT_EQ(mission.code(), Code::OUTSIDE_LIMITS);
  EXPECT_EQ(server.goals(), 3u);
}

TEST(ClimbFirstTest, AGoalFromTheDroneKeepsItsHeight)
{
  // From 0.6 m, 1 m up means 1.6 m. After the climb to 1.4 m that is only 0.2 m up.
  StandInServer<GoTo> server("/mock/go_to", true, true);
  Mission mission(travel(R"(frame="body_level" x="5" y="0" z="1")"));
  ASSERT_TRUE(sent(mission, server, 1));
  server.finish(0, server.kAborted, at(0.6, Code::OUTSIDE_LIMITS));
  ASSERT_TRUE(sent(mission, server, 2));
  server.finish(1, server.kSucceeded, at(1.4));
  ASSERT_TRUE(sent(mission, server, 3));
  EXPECT_EQ(server.goal(2).target.header.frame_id, "body_level");
  EXPECT_DOUBLE_EQ(server.goal(2).target.point.x, 5);
  EXPECT_NEAR(server.goal(2).target.point.z, 0.2, 1e-9);
}

TEST(ClimbFirstTest, NoClimbWhereItWouldNotHelpOrNobodyAskedForIt)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  auto elsewhere = at(0.6, Code::OUTSIDE_LIMITS);
  elsewhere.final_pose.header.frame_id = "";
  struct Case
  {
    const char * why;
    std::string goal;
    GoTo::Result answer;
    double max_height{20};
  };
  const std::vector<Case> cases = {
    {"on the ground", kAcross, at(0, Code::WRONG_PHASE)},
    {"a pilot took over", kAcross, at(0.6, Code::PILOT_TOOK_OVER)},
    {"PX4 lands", kAcross, at(0.6, Code::PX4_FAILSAFE)},
    {"the tree replaced it", kAcross, at(0.6, Code::REPLACED)},
    {"it took too long", kAcross, at(0.6, Code::TIMEOUT)},
    {"high enough: another limit", kAcross, at(1.1, Code::OUTSIDE_LIMITS)},
    {"the goal itself is low", R"(frame="mission" x="9" y="0" z="0.8")",
     at(0.6, Code::OUTSIDE_LIMITS)},
    {"low from the drone", R"(frame="body_level" x="5" y="0" z="0")",
     at(0.6, Code::OUTSIDE_LIMITS)},
    {"no room above", kAcross, at(0.6, Code::OUTSIDE_LIMITS), 1.1},
    {"place not known", kAcross, at(nan, Code::OUTSIDE_LIMITS)},
    {"no place at all", kAcross, elsewhere}};
  for (const auto & one : cases) {
    SCOPED_TRACE(one.why);
    StandInServer<GoTo> server("/mock/go_to", true, true);
    Mission mission(travel(one.goal));
    mission.flight->max_height = one.max_height;
    ASSERT_TRUE(sent(mission, server, 1));
    server.finish(0, server.kAborted, one.answer);
    EXPECT_EQ(mission.run(), BT::NodeStatus::FAILURE);
    EXPECT_EQ(mission.code(), one.answer.code);
    EXPECT_EQ(server.goals(), 1u);
  }
}

TEST(ClimbFirstTest, TheClimbStaysInsideTheMissionsHeights)
{
  for (const auto & [min, max, expected] :
       std::vector<std::tuple<double, double, double>>{{0.3, 1.25, 1.25}, {1.8, 5, 1.8}}) {
    StandInServer<GoTo> server("/mock/go_to", true, true);
    Mission mission(travel(kAcross));
    mission.flight->min_height = min;
    mission.flight->max_height = max;
    ASSERT_TRUE(sent(mission, server, 1));
    server.finish(0, server.kAborted, at(0.6, Code::OUTSIDE_LIMITS));
    ASSERT_TRUE(sent(mission, server, 2));
    EXPECT_DOUBLE_EQ(server.goal(1).target.point.z, expected);
  }
}

TEST(ClimbFirstTest, WhatEndsTheClimbEndsTheNode)
{
  for (const int code : {Code::PILOT_TOOK_OVER, Code::WRONG_PHASE, Code::REPLACED}) {
    StandInServer<GoTo> server("/mock/go_to", true, true);
    Mission mission(travel(kAcross));
    ASSERT_TRUE(sent(mission, server, 1));
    server.finish(0, server.kAborted, at(0.6, Code::OUTSIDE_LIMITS));
    ASSERT_TRUE(sent(mission, server, 2));
    server.finish(1, server.kAborted, at(0.8, code));
    EXPECT_EQ(mission.run(), BT::NodeStatus::FAILURE);
    EXPECT_EQ(mission.code(), code);
    EXPECT_EQ(server.goals(), 2u);
  }
}

TEST(ClimbFirstTest, StoppedClimbIsCancelledAndForgotten)
{
  StandInServer<GoTo> server("/mock/go_to", true, true);
  Mission mission(travel(kAcross));
  ASSERT_TRUE(sent(mission, server, 1));
  server.finish(0, server.kAborted, at(0.6, Code::OUTSIDE_LIMITS));
  ASSERT_TRUE(sent(mission, server, 2));
  mission.halt();
  EXPECT_TRUE(eventually([&] { return server.cancelRequested(1); }));
  EXPECT_EQ(mission.flight->cancelled_through, 2u);
  ASSERT_TRUE(sent(mission, server, 3));
  EXPECT_DOUBLE_EQ(server.goal(2).target.point.x, 9);
}

TEST(FlightNodeTest, NoAnswerHasNoCode)
{
  StandInServer<GoTo> go_to("/mock/go_to", false, true);
  Mission mission(goTo(1), 300ms);
  EXPECT_EQ(mission.run(), BT::NodeStatus::FAILURE);
  EXPECT_EQ(mission.code(), -1);
  // Nobody knows whether the adapter has it, so it counts as cancelled.
  EXPECT_EQ(mission.flight->cancelled_through, 1u);
}

TEST(FlightNodeTest, NumbersOfGoalsThatTheTreeGaveUp)
{
  StandInServer<GoTo> go_to("/mock/go_to", false, true);
  Mission mission(goTo(1));
  ASSERT_TRUE(sent(mission, go_to));
  EXPECT_EQ(mission.flight->cancelled_through, 0u);
  mission.halt();  // before it was accepted
  EXPECT_EQ(mission.flight->cancelled_through, 1u);
  ASSERT_TRUE(sent(mission, go_to, 2));
  EXPECT_EQ(go_to.goal(1).sequence, 2u);
  go_to.answer(1, true);
  ASSERT_TRUE(eventually([&] { return go_to.resultRequested(1); }));
  EXPECT_EQ(mission.flight->cancelled_through, 1u);
  mission.halt();  // while it runs
  EXPECT_EQ(mission.flight->cancelled_through, 2u);
  EXPECT_TRUE(eventually([&] { return go_to.cancelRequested(1); }));
}

TEST(FlightNodeTest, GoalReplacedByAnotherOneOfTheTree)
{
  StandInServer<GoTo> go_to("/mock/go_to", true, true);
  StandInServer<Hold> hold("/mock/hold", true, true);
  // Both run. A replaced goal fails, and the tree goes on with the other.
  Mission mission(
    "<Parallel success_count=\"1\" failure_count=\"2\">" + goTo(1) +
    R"(<Hold action_name="/mock/hold" duration="1"/></Parallel>)");
  ASSERT_TRUE(sent(mission, go_to));
  ASSERT_TRUE(sent(mission, hold));
  EXPECT_EQ(go_to.goal(0).sequence, 1u);
  EXPECT_EQ(hold.goal(0).sequence, 2u);
  go_to.finish(0, go_to.kAborted, ending<GoTo>(Code::REPLACED, "replaced by goal 2"));
  mission.expect(BT::NodeStatus::RUNNING, 200ms);
  EXPECT_EQ(mission.code(), Code::REPLACED);
  EXPECT_FALSE(hold.cancelRequested(0));
  hold.finish(0, hold.kSucceeded);
  EXPECT_EQ(mission.run(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(mission.flight->cancelled_through, 0u);
}

TEST(FlightNodeTest, OnlyAMissionCanFly)
{
  // Such a tree can be created, to check it, and not flown.
  auto node = std::make_shared<rclcpp::Node>("no_mission");
  BT::RosNodeParams params(node);
  BT::BehaviorTreeFactory factory;
  RegisterRosNode(factory, FLIGHT_PLUGIN, params);
  StandInServer<GoTo> go_to("/mock/go_to", true, true);
  auto tree = factory.createTreeFromText(
    R"(<root BTCPP_format="4"><BehaviorTree ID="Test">)" + goTo(1) + "</BehaviorTree></root>");
  std::string error;
  eventually([&] {
    try {
      tree.tickExactlyOnce();
      return false;
    } catch (const std::exception & caught) {
      error = caught.what();
      return true;
    }
  });
  EXPECT_NE(error.find("only a mission can fly"), std::string::npos) << error;
  EXPECT_EQ(go_to.goals(), 0u);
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
  const auto result = ending<GoTo>(Code::POSITION_LOST, "position lost");
  const std::vector<std::pair<int8_t, std::string>> endings = {
    {server.kAborted, "failed: aborted: position lost"},
    {server.kCanceled, "failed: cancelled by the server: position lost"},
    {server.kSucceeded, "failed: position lost"},  // finished, but not with OK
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
  Mission mission(R"(<GoTo action_name="/mock/go_to" frame="mission" x="{pad_x}" y="0" z="2"/>)");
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
  auto service = node->create_service<BeginMission>(
    "/mock/begin", [](BeginMission::Request::SharedPtr, BeginMission::Response::SharedPtr) {});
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
  void report(size_t targets, double stamp = 0)
  {
    Detection3DArray message;
    message.header.stamp = rclcpp::Time(std::llround(stamp * 1e9));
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

TEST(SimTimeTest, VisibleNeedsRecentArrivalAndMeasurement)
{
  SimClock clock;
  Detector detector;
  Mission mission(kVisible, 5s, true);
  clock.set(100.0);
  ASSERT_TRUE(detector.waitForSubscribers(1));
  detector.report(1, 99);  // new arrival, old image
  mission.expect(BT::NodeStatus::FAILURE, 200ms);
  detector.report(1, 100);
  ASSERT_TRUE(eventually([&] { return mission.tick() == BT::NodeStatus::SUCCESS; }));
  clock.set(100.4);
  EXPECT_EQ(mission.tick(), BT::NodeStatus::SUCCESS);
  clock.set(100.2);  // back, but still after arrival
  EXPECT_EQ(mission.tick(), BT::NodeStatus::FAILURE);
  detector.report(1, 101);  // beyond the allowed clock lead
  mission.expect(BT::NodeStatus::FAILURE, 200ms);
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

TEST(SimTimeTest, VisibleRefusesAFutureOrOvertakenMessageForGood)
{
  SimClock clock;
  clock.set(100.0);
  Detector detector;
  Mission mission(kVisible, 5s, true);
  clock.set(100.0);
  ASSERT_TRUE(detector.waitForSubscribers(1));
  detector.report(1, 100.4);  // too far ahead, and nobody looks before the clock catches up
  std::this_thread::sleep_for(200ms);
  clock.set(100.2);
  EXPECT_EQ(mission.tick(), BT::NodeStatus::FAILURE);
  detector.report(0, 100.2);
  mission.expect(BT::NodeStatus::FAILURE, 200ms);
  detector.report(1, 100.0);  // young enough, but older than the empty one
  mission.expect(BT::NodeStatus::FAILURE, 200ms);
  // After a tick has seen the clock go back, smaller stamps count again.
  clock.set(50.0);
  EXPECT_EQ(mission.tick(), BT::NodeStatus::FAILURE);
  detector.report(1, 50);
  EXPECT_TRUE(eventually([&] { return mission.tick() == BT::NodeStatus::SUCCESS; }));
}

TEST(SimTimeTest, OneGoodMessageIsEnoughAfterABadOne)
{
  SimClock clock;
  clock.set(100.0);
  Detector detector;
  Mission mission(kVisible, 5s, true);
  clock.set(100.0);
  ASSERT_TRUE(detector.waitForSubscribers(1));
  detector.report(1, 101);  // beyond the allowed clock lead
  mission.expect(BT::NodeStatus::FAILURE, 200ms);
  detector.report(1, 100);
  EXPECT_TRUE(eventually([&] { return mission.tick() == BT::NodeStatus::SUCCESS; }));
  // The clock goes back, and nobody looks before the next message.
  clock.set(50.0);
  detector.report(1, 50);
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
