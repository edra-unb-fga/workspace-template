#include <gtest/gtest.h>

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdarg>
#include <cstdlib>
#include <functional>
#include <future>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_ros2/bt_action_node.hpp>
#include <behaviortree_ros2/plugins.hpp>
#include <boost/uuid/string_generator.hpp>
#include <btcpp_ros2_interfaces/action/execute_tree.hpp>
#include <btcpp_ros2_interfaces/srv/get_trees.hpp>
#include <flight_interfaces/action/go_to.hpp>
#include <flight_interfaces/action/hold.hpp>
#include <flight_interfaces/action/land.hpp>
#include <flight_interfaces/action/takeoff.hpp>
#include <flight_interfaces/msg/mission_state.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/wait_for_message.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rcutils/logging.h>
#include <vision_msgs/msg/detection3_d_array.hpp>

#include "mission_executor/mission_executor.hpp"
#include "mission_executor/ros_nodes.hpp"
#include "test_support.hpp"

using namespace std::chrono_literals;
using ExecuteTree = btcpp_ros2_interfaces::action::ExecuteTree;
using MissionState = flight_interfaces::msg::MissionState;
using flight_interfaces::action::GoTo;
using flight_interfaces::action::Hold;
using flight_interfaces::action::Land;
using flight_interfaces::action::Takeoff;
using Code = flight_interfaces::msg::FlightCode;
using rclcpp_action::ResultCode;

struct CapturedBoard
{
  bool has_id{true};
  double custom_gain{0.0};
  std::string custom_label;
  bool use_filter{false};
};

class InspectBoardNode : public BT::SyncActionNode
{
public:
  InspectBoardNode(
    const std::string & name, const BT::NodeConfig & config, std::shared_ptr<CapturedBoard> capture)
  : BT::SyncActionNode(name, config), capture_(std::move(capture))
  {
  }

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<double>("custom_gain"),
      BT::InputPort<std::string>("custom_label"),
      BT::InputPort<bool>("use_filter"),
    };
  }

  BT::NodeStatus tick() override
  {
    auto gain = getInput<double>("custom_gain");
    auto label = getInput<std::string>("custom_label");
    auto flag = getInput<bool>("use_filter");
    if (!gain || !label || !flag) {
      return BT::NodeStatus::FAILURE;
    }
    capture_->has_id = false;
    for (const auto & key : config().blackboard->getKeyNames()) {
      capture_->has_id |= key == "mission_id";
    }
    capture_->custom_gain = *gain;
    capture_->custom_label = *label;
    capture_->use_filter = *flag;
    return BT::NodeStatus::SUCCESS;
  }

private:
  std::shared_ptr<CapturedBoard> capture_;
};

// A plugin with a mistake: onResult() must decide between SUCCESS and FAILURE.
// Like a node of another package that keeps the name of its server to itself.
class PrivateServerName : public BT::RosActionNode<Takeoff>
{
public:
  PrivateServerName(
    const std::string & name, const BT::NodeConfig & config, BT::RosNodeParams params)
  : RosActionNode(name, config, withServer(params))
  {
  }
  bool setGoal(Goal &) override { return true; }
  BT::NodeStatus onResultReceived(const WrappedResult &) override
  {
    return BT::NodeStatus::SUCCESS;
  }

private:
  static BT::RosNodeParams withServer(BT::RosNodeParams params)
  {
    params.default_port_value = "flight/missing";
    params.wait_for_server_timeout = std::chrono::milliseconds(100);
    return params;
  }
};

class UndecidedTakeoff : public mission_executor::ActionNode<Takeoff>
{
public:
  using ActionNode::ActionNode;
  bool setGoal(Goal &) override { return true; }
  BT::NodeStatus onResult(const Result &) override { return BT::NodeStatus::RUNNING; }
};

// Another mistake: it blocks the tree. This is what the sign of life is for.
class Freeze : public BT::SyncActionNode
{
public:
  using SyncActionNode::SyncActionNode;
  static BT::PortsList providedPorts() { return {}; }
  BT::NodeStatus tick() override
  {
    std::this_thread::sleep_for(1s);
    return BT::NodeStatus::SUCCESS;
  }
};

class TestableMissionExecutor : public MissionExecutor
{
public:
  TestableMissionExecutor(
    const rclcpp::Node::SharedPtr & node, std::string tree_xml,
    std::shared_ptr<CapturedBoard> capture)
  : MissionExecutor(node), tree_xml_(std::move(tree_xml)), capture_(std::move(capture))
  {
  }

  void setOnGoalEntered(std::function<void()> cb)
  {
    std::lock_guard<std::mutex> lock(cb_mu_);
    on_goal_entered_ = std::move(cb);
  }

  using MissionExecutor::stateUpdateCount;

  /// The last tick did not let the tree go on.
  std::atomic<bool> stopped_after_tick{false};

protected:
  std::optional<BT::NodeStatus> onLoopAfterTick(BT::NodeStatus status) override
  {
    const auto answer = MissionExecutor::onLoopAfterTick(status);
    stopped_after_tick = answer.has_value();
    return answer;
  }

  bool onGoalReceived(const std::string & name, const std::string & payload) override
  {
    std::function<void()> cb;
    {
      std::lock_guard<std::mutex> lock(cb_mu_);
      cb = on_goal_entered_;
    }
    if (cb) {
      cb();
    }
    return MissionExecutor::onGoalReceived(name, payload);
  }

  void registerNodesIntoFactory(BT::BehaviorTreeFactory & factory) override
  {
    if (tree_xml_.empty()) {
      return MissionExecutor::registerNodesIntoFactory(factory);
    }
    factory.registerBuilder<InspectBoardNode>(
      "InspectBoard", [cap = capture_](const std::string & name, const BT::NodeConfig & cfg) {
        return std::make_unique<InspectBoardNode>(name, cfg, cap);
      });
    BT::RosNodeParams params(node());
    params.wait_for_server_timeout = 5s;
    params.server_timeout = 2s;
    RegisterRosNode(factory, FLIGHT_PLUGIN, params);
    RegisterRosNode(factory, MISSION_PLUGIN, params);
    factory.registerNodeType<UndecidedTakeoff>("UndecidedTakeoff", params);
    factory.registerNodeType<PrivateServerName>("PrivateServerName", params);
    factory.registerNodeType<Freeze>("Freeze");
    factory.registerBehaviorTreeFromText(tree_xml_);
  }

private:
  std::string tree_xml_;
  std::shared_ptr<CapturedBoard> capture_;
  std::mutex cb_mu_;
  std::function<void()> on_goal_entered_;
};

struct ScopedThread
{
  std::thread t;
  explicit ScopedThread(std::thread thread) : t(std::move(thread)) {}
  ~ScopedThread()
  {
    if (t.joinable()) {
      t.join();
    }
  }
};

struct ExecutorHarness
{
  std::unique_ptr<StandInAdapter> adapter;
  rclcpp::Node::SharedPtr executor_node;
  std::shared_ptr<TestableMissionExecutor> server;
  rclcpp::Node::SharedPtr harness_node;
  rclcpp::Subscription<MissionState>::SharedPtr mission_sub;
  rclcpp_action::Client<ExecuteTree>::SharedPtr action_client;
  rclcpp::Client<btcpp_ros2_interfaces::srv::GetTrees>::SharedPtr get_trees_client;
  std::unique_ptr<rclcpp::executors::MultiThreadedExecutor> ros_exec;
  std::thread spin_thread;
  std::shared_ptr<CapturedBoard> capture{std::make_shared<CapturedBoard>()};
  std::mutex obs_mu;
  std::vector<MissionState> observed_states;

  // body: what is inside the tree "TestMission". With adapter_talks=false it sends no state yet.
  // Without a body, the mission comes from the packages in the parameters.
  explicit ExecutorHarness(
    const std::string & body, const std::vector<rclcpp::Parameter> & more = {},
    bool adapter_talks = true, const std::string & tree_id = "TestMission",
    const std::vector<std::string> & arguments = {})
  : adapter(std::make_unique<StandInAdapter>(adapter_talks))
  {
    std::vector<rclcpp::Parameter> params = {
      {"action_name", "/mission/execute"},
      {"tick_frequency", 20},
      {"mission", "TestMission"},
      {"mission_timeout_s", 30.0},
      {"recovery_timeout_s", 5.0}};
    params.insert(params.end(), more.begin(), more.end());
    executor_node = std::make_shared<rclcpp::Node>(
      "mission_executor", rclcpp::NodeOptions().parameter_overrides(params).arguments(arguments));
    server = std::make_shared<TestableMissionExecutor>(
      executor_node,
      body.empty() ? ""
                   : "<root BTCPP_format=\"4\"><BehaviorTree ID=\"" + tree_id + "\">" + body +
                       "</BehaviorTree></root>",
      capture);
    if (body.empty()) {
      server->loadMission();
    }

    harness_node = std::make_shared<rclcpp::Node>("test_harness");
    mission_sub = harness_node->create_subscription<MissionState>(
      "/mission/state", rclcpp::QoS(20).transient_local(), [this](MissionState::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(obs_mu);
        observed_states.push_back(*msg);
      });
    action_client = rclcpp_action::create_client<ExecuteTree>(harness_node, "/mission/execute");
    get_trees_client =
      harness_node->create_client<btcpp_ros2_interfaces::srv::GetTrees>("get_loaded_trees");

    ros_exec =
      std::make_unique<rclcpp::executors::MultiThreadedExecutor>(rclcpp::ExecutorOptions(), 4);
    ros_exec->add_node(executor_node);
    ros_exec->add_node(harness_node);
    spin_thread = std::thread([this] { ros_exec->spin(); });
    waitUntilLoaded(adapter_talks);
  }

  ~ExecutorHarness()
  {
    server->shutdown();
    ros_exec->cancel();
    spin_thread.join();
    server.reset();
  }

  void waitUntilLoaded(bool adapter_talks)
  {
    ASSERT_TRUE(action_client->wait_for_action_server(5s));
    ASSERT_TRUE(get_trees_client->wait_for_service(5s));
    ASSERT_TRUE(eventually([&] {
      auto trees = get_trees_client->async_send_request(
        std::make_shared<btcpp_ros2_interfaces::srv::GetTrees::Request>());
      return trees.wait_for(500ms) == std::future_status::ready && !trees.get()->tree_ids.empty();
    }));
    ASSERT_TRUE(!adapter_talks || waitForStateUpdates(1, 5s));
  }

  bool waitForStateUpdates(uint64_t more, std::chrono::milliseconds timeout)
  {
    const auto expected = server->stateUpdateCount() + more;
    return eventually([&] { return server->stateUpdateCount() >= expected; }, timeout);
  }

  std::shared_ptr<rclcpp_action::ClientGoalHandle<ExecuteTree>> sendGoal(
    const std::string & tree = "TestMission")
  {
    ExecuteTree::Goal goal;
    goal.target_tree = tree;
    auto goal_future = action_client->async_send_goal(goal);
    if (goal_future.wait_for(6s) != std::future_status::ready) {
      return nullptr;
    }
    return goal_future.get();
  }

  using Wrapped = rclcpp_action::ClientGoalHandle<ExecuteTree>::WrappedResult;
  std::shared_ptr<rclcpp_action::ClientGoalHandle<ExecuteTree>> finishing;
  std::shared_future<Wrapped> result;
  // Null if the mission was not accepted or did not end in time.
  std::optional<Wrapped> finish(
    const std::shared_ptr<rclcpp_action::ClientGoalHandle<ExecuteTree>> & handle,
    std::chrono::milliseconds timeout = 8s)
  {
    if (!handle) {
      return std::nullopt;
    }
    // Asked once per goal, so that a test can go on waiting for the same one.
    if (handle != finishing) {
      finishing = handle;
      result = action_client->async_get_result(handle);
    }
    if (result.wait_for(timeout) != std::future_status::ready) {
      return std::nullopt;
    }
    return result.get();
  }

  std::vector<std::string> stateNames()
  {
    std::lock_guard<std::mutex> lock(obs_mu);
    std::vector<std::string> names;
    for (const auto & s : observed_states) {
      names.push_back(s.state);
    }
    return names;
  }
  std::string lastDetail()
  {
    std::lock_guard<std::mutex> lock(obs_mu);
    return observed_states.empty() ? "" : observed_states.back().detail;
  }

  bool waitForState(const std::string & expected, std::chrono::milliseconds timeout = 3s)
  {
    return eventually(
      [&] {
        const auto names = stateNames();
        return std::count(names.begin(), names.end(), expected) > 0;
      },
      timeout);
  }
  // The newest state. Terminal states are the last ones of a mission.
  bool endedAs(const std::string & expected)
  {
    return eventually([&] { return stateNames().back() == expected; }, 1s);
  }
};

const std::string kBegin = R"(<BeginMission/>)";
const std::string kTakeoff = R"(<Takeoff height="2"/>)";
const std::string kHold = R"(<Hold duration="5"/>)";
const std::string kLand = R"(<Land/>)";
const std::string kSleep = R"(<Sleep msec="60000"/>)";
std::string goTo(int x)
{
  return "<GoTo frame=\"mission\" y=\"0\" z=\"2\" x=\"" + std::to_string(x) + "\"/>";
}
std::string sequence(const std::vector<std::string> & nodes)
{
  std::string all = "<Sequence>";
  for (const auto & node : nodes) {
    all += node;
  }
  return all + "</Sequence>";
}
bool has(const std::string & text, const std::string & part)
{
  return text.find(part) != std::string::npos;
}

// ---- Admission ----

TEST(MissionExecutorLifecycleTest, DefaultReadyWaitExceedsFastDdsDiscoveryInterval)
{
  auto node = std::make_shared<rclcpp::Node>("default_ready_wait");
  MissionExecutor server(node);
  const double ready_wait_s = node->get_parameter("ready_wait_s").as_double();
  EXPECT_DOUBLE_EQ(ready_wait_s, 4.5);
  EXPECT_GE(ready_wait_s, 4.0);
  EXPECT_LE(ready_wait_s, MissionExecutor::kMaxReadyWaitS);
}

static bool tcpPortListening(int port)
{
  const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
  if (fd < 0) {
    return false;
  }
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(static_cast<uint16_t>(port));
  ::inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);
  const bool connected =
    ::connect(fd, reinterpret_cast<const sockaddr *>(&addr), sizeof(addr)) == 0;
  ::close(fd);
  return connected;
}

TEST(MissionExecutorLifecycleTest, Groot2RemoteViewerPortIsOffByDefault)
{
  {
    ExecutorHarness h(kSleep);
    EXPECT_EQ(h.executor_node->get_parameter("groot2_port").as_int(), 0);
    auto handle = h.sendGoal();
    ASSERT_TRUE(h.waitForState("running"));
    EXPECT_FALSE(tcpPortListening(1667));
    h.action_client->async_cancel_goal(handle);
    ASSERT_TRUE(h.finish(handle));
  }
  {
    ExecutorHarness h(kSleep, {{"groot2_port", 1669}});
    EXPECT_EQ(h.executor_node->get_parameter("groot2_port").as_int(), 1669);
    auto handle = h.sendGoal();
    ASSERT_TRUE(h.waitForState("running"));
    EXPECT_TRUE(eventually([&] { return tcpPortListening(1669); }, 2s));
    h.action_client->async_cancel_goal(handle);
    ASSERT_TRUE(h.finish(handle));
  }
}

TEST(
  MissionExecutorLifecycleTest,
  PublishesReadyMissionStateOnceTreesLoadedAndFlightReadyAndPreservesTerminalState)
{
  ExecutorHarness h(sequence({kBegin, "<AlwaysSuccess/>"}), {}, false);
  EXPECT_FALSE(h.waitForState("ready", 100ms));
  h.adapter->change([](VehicleState & s) { s.ground = s.GROUND_SAFE; });
  h.adapter->talk();
  ASSERT_TRUE(h.waitForStateUpdates(1, 3s));
  EXPECT_FALSE(h.waitForState("ready", 100ms));

  h.adapter->change([](VehicleState & s) { s.ground = s.GROUND_CAN_BE_PREPARED; });
  ASSERT_TRUE(h.waitForState("ready"));
  auto observer = std::make_shared<rclcpp::Node>("late_observer");
  MissionState retained;
  const auto qos = rclcpp::QoS(1).transient_local();
  ASSERT_TRUE(rclcpp::wait_for_message(retained, observer, "/mission/state", 5s, qos));
  EXPECT_EQ(retained.state, "ready");
  EXPECT_EQ(retained.mission, "TestMission");
  EXPECT_TRUE(retained.mission_id.empty());

  for (int run = 0; run < 2; ++run) {
    ASSERT_TRUE(h.waitForStateUpdates(2, 3s));
    const auto names = h.stateNames();
    EXPECT_EQ(std::count(names.begin(), names.end(), "ready"), 1);
    if (run == 1) {
      EXPECT_EQ(names.back(), "succeeded");
      ASSERT_TRUE(rclcpp::wait_for_message(retained, observer, "/mission/state", 5s, qos));
      EXPECT_EQ(retained.state, "succeeded");
    }
    const auto result = h.finish(h.sendGoal());
    ASSERT_TRUE(result);
    EXPECT_EQ(result->code, ResultCode::SUCCEEDED);
    ASSERT_TRUE(h.waitForState("succeeded"));
  }
  EXPECT_EQ(h.adapter->ends().size(), 2u);
}

TEST(MissionExecutorLifecycleTest, RejectsUnregisteredMissionWithoutWaitingForFlight)
{
  ExecutorHarness h("<AlwaysSuccess/>", {}, false, "Other");
  const auto start = std::chrono::steady_clock::now();
  EXPECT_EQ(h.sendGoal(), nullptr);
  EXPECT_LT(std::chrono::steady_clock::now() - start, 1s);
  h.adapter->talk();
  ASSERT_TRUE(h.waitForStateUpdates(1, 3s));
  EXPECT_FALSE(h.waitForState("ready", 100ms));
  EXPECT_EQ(h.sendGoal(), nullptr);
}

TEST(MissionExecutorLifecycleTest, RejectsMismatchedParameterLengthsAndBadReadyWait)
{
  rclcpp::NodeOptions mismatch_opts;
  mismatch_opts.parameter_overrides({
    rclcpp::Parameter("mission_double_keys", std::vector<std::string>{"a", "b"}),
    rclcpp::Parameter("mission_double_values", std::vector<double>{1.0}),
  });
  auto mismatch_node = std::make_shared<rclcpp::Node>("mismatch_param_node", mismatch_opts);
  EXPECT_THROW({ MissionExecutor exec(mismatch_node); }, std::invalid_argument);

  for (double invalid : {
         -1.0,
         MissionExecutor::kMaxReadyWaitS + 0.1,
         std::numeric_limits<double>::quiet_NaN(),
         std::numeric_limits<double>::infinity(),
         -std::numeric_limits<double>::infinity(),
       }) {
    rclcpp::NodeOptions bad_ready_wait_opts;
    bad_ready_wait_opts.parameter_overrides({
      rclcpp::Parameter("ready_wait_s", invalid),
    });
    auto bad_ready_wait_node =
      std::make_shared<rclcpp::Node>("bad_ready_wait_node", bad_ready_wait_opts);
    EXPECT_THROW({ MissionExecutor exec(bad_ready_wait_node); }, std::invalid_argument);
  }
  for (double valid : {0.0, MissionExecutor::kMaxReadyWaitS}) {
    rclcpp::NodeOptions ok_ready_wait_opts;
    ok_ready_wait_opts.parameter_overrides({
      rclcpp::Parameter("ready_wait_s", valid),
    });
    auto ok_ready_wait_node =
      std::make_shared<rclcpp::Node>("ok_ready_wait_node", ok_ready_wait_opts);
    EXPECT_NO_THROW({
      MissionExecutor exec(ok_ready_wait_node);
      exec.shutdown();
    });
  }
}

TEST(MissionExecutorLifecycleTest, CustomParametersPopulateTheBlackboardAndTheMissionIdDoesNot)
{
  ExecutorHarness h(
    R"(<InspectBoard custom_gain="{custom_gain}" custom_label="{custom_label}"
                     use_filter="{use_filter}"/>)",
    {{"mission_double_keys", std::vector<std::string>{"custom_gain"}},
     {"mission_double_values", std::vector<double>{2.5}},
     {"mission_string_keys", std::vector<std::string>{"custom_label"}},
     {"mission_string_values", std::vector<std::string>{"pad-check"}},
     {"mission_bool_keys", std::vector<std::string>{"use_filter"}},
     {"mission_bool_values", std::vector<bool>{true}}});
  const auto result = h.finish(h.sendGoal());
  ASSERT_TRUE(result);
  EXPECT_EQ(result->code, ResultCode::SUCCEEDED);
  EXPECT_FALSE(h.capture->has_id);
  EXPECT_DOUBLE_EQ(h.capture->custom_gain, 2.5);
  EXPECT_EQ(h.capture->custom_label, "pad-check");
  EXPECT_TRUE(h.capture->use_filter);
}

// The state comes 20 ms after the goal. Returns the accepted goal.
static auto sendGoalBeforeTheFirstState(ExecutorHarness & h)
{
  std::promise<void> entered;
  std::atomic<bool> signaled{false};
  h.server->setOnGoalEntered([&] {
    if (!signaled.exchange(true)) {
      entered.set_value();
    }
  });
  ScopedThread delayed_ready(std::thread([&, arrival = entered.get_future()]() mutable {
    ASSERT_EQ(arrival.wait_for(3s), std::future_status::ready);
    std::this_thread::sleep_for(20ms);
    h.adapter->talk();
  }));
  auto handle = h.sendGoal();
  delayed_ready.t.join();
  h.server->setOnGoalEntered({});
  return handle;
}

TEST(MissionExecutorLifecycleTest, AcceptsGoalWhenReadyStateArrivesShortlyAfterGoalRequest)
{
  ExecutorHarness h(sequence({kBegin, "<AlwaysSuccess/>"}), {{"ready_wait_s", 2.0}}, false);
  const auto result = h.finish(sendGoalBeforeTheFirstState(h));
  ASSERT_TRUE(result);
  EXPECT_EQ(result->code, ResultCode::SUCCEEDED);
  EXPECT_EQ(h.adapter->ends().size(), 1u);
}

TEST(MissionExecutorLifecycleTest, MaxReadyWaitAcceptsDelayedStateAndSupportsCancel)
{
  ExecutorHarness h(kSleep, {{"ready_wait_s", MissionExecutor::kMaxReadyWaitS}}, false);
  auto handle = sendGoalBeforeTheFirstState(h);
  ASSERT_NE(handle, nullptr);
  ASSERT_TRUE(h.waitForState("running"));
  h.action_client->async_cancel_goal(handle);
  const auto result = h.finish(handle);
  ASSERT_TRUE(result);
  EXPECT_EQ(result->code, ResultCode::CANCELED);
  EXPECT_TRUE(h.endedAs("cancelled"));
}

TEST(MissionExecutorLifecycleTest, RejectsGoalImmediatelyWhileAnotherMissionFlies)
{
  ExecutorHarness h("<AlwaysSuccess/>", {{"ready_wait_s", 3.0}});
  h.adapter->change([](VehicleState & s) {
    s.mission_id = "somebody-else";
    s.phase = s.PHASE_MOVING;
    s.ground = s.GROUND_UNKNOWN;
  });
  ASSERT_TRUE(h.waitForStateUpdates(2, 3s));
  const auto start = std::chrono::steady_clock::now();
  EXPECT_EQ(h.sendGoal(), nullptr);
  EXPECT_LT(std::chrono::steady_clock::now() - start, 500ms);
}

TEST(MissionExecutorLifecycleTest, RejectsGoalWhenReadyStateNeverArrives)
{
  for (const auto & [wait_s, least, most] :
       {std::tuple{0.0, 0ms, 250ms}, std::tuple{0.25, 200ms, 1500ms}}) {
    ExecutorHarness h("<AlwaysSuccess/>", {{"ready_wait_s", wait_s}}, false);
    const auto start = std::chrono::steady_clock::now();
    EXPECT_EQ(h.sendGoal(), nullptr);
    const auto elapsed = std::chrono::steady_clock::now() - start;
    EXPECT_GE(elapsed, least);
    EXPECT_LT(elapsed, most);
  }
}

TEST(MissionExecutorLifecycleTest, RejectsGoalWhileTheDroneIsNotKnownToBeDown)
{
  ExecutorHarness h("<AlwaysSuccess/>", {{"ready_wait_s", 0.2}});
  for (const auto phase : {VehicleState::PHASE_HANDED_OVER, VehicleState::PHASE_IDLE}) {
    h.adapter->change([&](VehicleState & s) {
      s.phase = phase;
      s.ground = s.GROUND_UNKNOWN;
    });
    ASSERT_TRUE(h.waitForStateUpdates(2, 3s));
    EXPECT_EQ(h.sendGoal(), nullptr);
  }
}

// An old arm command is only cleared when a mission asks to begin, so the adapter must be asked.
TEST(MissionExecutorLifecycleTest, AsksForAMissionOnTheGroundAndPassesOnWhyItWasRefused)
{
  ExecutorHarness h(sequence({kBegin, kSleep}), {{"ready_wait_s", 0.2}});
  h.adapter->change([](VehicleState & s) { s.ground = s.GROUND_SAFE; });
  h.adapter->refuseToBegin(Code::NOT_READY, "clearing an old arm command, try again");
  ASSERT_TRUE(h.waitForStateUpdates(2, 3s));
  const auto result = h.finish(h.sendGoal());
  ASSERT_TRUE(result);
  EXPECT_EQ(result->code, ResultCode::ABORTED);
  EXPECT_TRUE(
    has(result->result->return_message, "clearing an old arm command, try again (code 106)"))
    << result->result->return_message;
  EXPECT_TRUE(h.endedAs("failed"));
  EXPECT_TRUE(h.adapter->ends().empty());  // the adapter said that nothing had begun
}

// Without this, a mission program that has just started would never say that it can be asked.
TEST(MissionExecutorLifecycleTest, ReadyWhenWaitingForTheDroneIsUseless)
{
  ExecutorHarness h(kSleep, {}, false);
  h.adapter->change([](VehicleState & s) {
    s.ground = s.GROUND_SAFE;
    s.px4_connected = s.position_valid = true;
  });
  h.adapter->talk();
  EXPECT_FALSE(h.waitForState("ready", 300ms));  // the heading may still come
  h.adapter->change([](VehicleState & s) { s.heading_valid = true; });
  EXPECT_TRUE(h.waitForState("ready"));
}

TEST(MissionExecutorLifecycleTest, StartsAtOnceWhenWaitingForTheDroneIsUseless)
{
  ExecutorHarness h(sequence({kBegin, "<AlwaysSuccess/>"}), {{"ready_wait_s", 3.0}});
  h.adapter->change([](VehicleState & s) {
    s.ground = s.GROUND_SAFE;
    s.px4_connected = s.position_valid = s.heading_valid = true;
  });
  ASSERT_TRUE(h.waitForStateUpdates(2, 3s));
  const auto start = std::chrono::steady_clock::now();
  EXPECT_NE(h.sendGoal(), nullptr);
  EXPECT_LT(std::chrono::steady_clock::now() - start, 1s);
}

// ---- The end of a mission ----

TEST(MissionExecutorLifecycleTest, SuccessEndsTheMissionOnce)
{
  ExecutorHarness h(sequence({kBegin, "<AlwaysSuccess/>"}));
  const auto result = h.finish(h.sendGoal());
  ASSERT_TRUE(result);
  EXPECT_EQ(result->code, ResultCode::SUCCEEDED);
  const auto ends = h.adapter->ends();
  ASSERT_EQ(ends.size(), 1u);
  EXPECT_TRUE(ends[0].completed);
  ASSERT_EQ(ends[0].mission_id.rfind("run-", 0), 0u);
  const auto uuid = boost::uuids::string_generator()(ends[0].mission_id.substr(4));
  EXPECT_EQ(uuid.version(), boost::uuids::uuid::version_random_number_based);
  EXPECT_EQ(h.adapter->begun(), std::vector<std::string>({ends[0].mission_id}));
  EXPECT_EQ(result->result->return_message, ends[0].mission_id + " landed and disarmed confirmed");
  EXPECT_TRUE(h.endedAs("succeeded"));
}

TEST(MissionExecutorLifecycleTest, SuccessIsNotReportedWhenTheAdapterSaysOtherwise)
{
  ExecutorHarness h(sequence({kBegin, "<AlwaysSuccess/>"}));
  h.adapter->endWith(Code::LAND_NOW, "land now: a visitor on the field");
  const auto result = h.finish(h.sendGoal());
  ASSERT_TRUE(result);
  EXPECT_EQ(result->code, ResultCode::ABORTED);
  EXPECT_TRUE(has(result->result->return_message, "land now: a visitor on the field (code 306)"))
    << result->result->return_message;
  EXPECT_TRUE(h.endedAs("failed"));
  EXPECT_EQ(h.adapter->ends().size(), 1u);
}

TEST(MissionExecutorLifecycleTest, TreeThatFinishesInTheAirSucceedsOnceTheDroneIsDown)
{
  ExecutorHarness h(sequence({kBegin, "<AlwaysSuccess/>"}));
  h.adapter->flyWhenBegun();
  auto handle = h.sendGoal();
  ASSERT_NE(handle, nullptr);
  ASSERT_TRUE(h.waitForState("recovering"));
  EXPECT_FALSE(h.waitForState("succeeded", 300ms));
  h.adapter->touchDown();
  const auto result = h.finish(handle);
  ASSERT_TRUE(result);
  EXPECT_EQ(result->code, ResultCode::SUCCEEDED);
  EXPECT_TRUE(h.endedAs("succeeded"));
}

TEST(MissionExecutorLifecycleTest, LandingThatIsNeverConfirmedIsNotClaimed)
{
  // Released, but the adapter cannot say that the drone is down.
  ExecutorHarness h(sequence({kBegin, "<AlwaysFailure/>"}), {{"recovery_timeout_s", 0.6}});
  h.adapter->flyWhenBegun();
  auto handle = h.sendGoal();
  ASSERT_TRUE(eventually([&] { return h.adapter->ends().size() == 1; }));
  h.adapter->change([](VehicleState & s) {
    s.last_mission_id = std::exchange(s.mission_id, "");
    s.last_mission_code = Code::MISSION_ENDED;
    s.phase = s.PHASE_IDLE;
  });
  const auto result = h.finish(handle, 3s);
  ASSERT_TRUE(result);
  EXPECT_EQ(result->code, ResultCode::ABORTED);
  EXPECT_TRUE(h.endedAs("recovery_unconfirmed"));
  EXPECT_TRUE(has(h.lastDetail(), "landing and disarming not confirmed")) << h.lastDetail();
}

TEST(MissionExecutorLifecycleTest, EndIsRepeatedUntilItIsAnswered)
{
  ExecutorHarness h(sequence({kBegin, "<AlwaysFailure/>"}), {{"finish_rpc_timeout_s", 0.2}});
  h.adapter->ignoreEnds(2);
  const auto result = h.finish(h.sendGoal());
  ASSERT_TRUE(result);
  EXPECT_EQ(result->code, ResultCode::ABORTED);
  EXPECT_EQ(h.adapter->ends().size(), 3u);
  EXPECT_TRUE(h.endedAs("failed"));
}

TEST(MissionExecutorLifecycleTest, BeginWithoutAnAnswerIsEndedToo)
{
  ExecutorHarness h(sequence({kBegin, kSleep}));
  h.adapter->beginWithoutAnswer();
  const auto result = h.finish(h.sendGoal());
  ASSERT_TRUE(result);
  EXPECT_EQ(result->code, ResultCode::ABORTED);
  const auto ends = h.adapter->ends();
  ASSERT_EQ(ends.size(), 1u);
  EXPECT_FALSE(ends[0].completed);
  EXPECT_TRUE(
    has(result->result->return_message, "BeginMission (flight/begin_mission) failed: timed out"))
    << result->result->return_message;
}

TEST(MissionExecutorLifecycleTest, StateFromBeforeTheQuestionConfirmsNoLanding)
{
  // The adapter began the mission, but neither its answer nor a state came through. Then it started
  // again and knows nothing. The last state that came says "on the ground".
  ExecutorHarness h(sequence({kBegin, kSleep}), {{"recovery_timeout_s", 0.8}});
  h.adapter->beginWithoutAnswer();
  h.adapter->fallSilent();
  auto handle = h.sendGoal();
  ASSERT_TRUE(eventually([&] { return h.adapter->begun().size() == 1; }));
  h.adapter->change([](VehicleState & s) { s.mission_id.clear(); });
  auto result = h.finish(handle);
  ASSERT_TRUE(result);
  ASSERT_EQ(h.adapter->ends().size(), 1u);
  EXPECT_TRUE(h.endedAs("recovery_unconfirmed")) << h.lastDetail();
}

TEST(MissionExecutorLifecycleTest, BeginThatWasAskedAgainIsEndedToo)
{
  // The first answer was lost. The adapter runs the mission, so it refuses the second request.
  ExecutorHarness h(sequence(
    {"<ForceSuccess><RetryUntilSuccessful num_attempts=\"2\">" + kBegin +
       "</RetryUntilSuccessful></ForceSuccess>",
     kSleep}));
  h.adapter->flyWhenBegun();
  h.adapter->beginWithoutAnswer();
  auto handle = h.sendGoal();
  ASSERT_TRUE(handle);
  EXPECT_FALSE(h.finish(handle, 3s));
  EXPECT_EQ(h.adapter->begun().size(), 1u);
  // What the adapter says about this mission counts, although no answer said that it began.
  h.adapter->change([](VehicleState & s) { s.mission_ending = true; });
  ASSERT_TRUE(h.waitForState("recovering"));
  ASSERT_TRUE(eventually([&] { return h.adapter->ends().size() == 1; }));
  h.adapter->touchDown();
  const auto result = h.finish(handle);
  ASSERT_TRUE(result);
  EXPECT_EQ(result->code, ResultCode::ABORTED);
  EXPECT_TRUE(has(h.lastDetail(), "landed and disarmed confirmed")) << h.lastDetail();
}

TEST(MissionExecutorLifecycleTest, TimeoutForcedAbortPublishesFailedNotCancelled)
{
  ExecutorHarness h(sequence({kBegin, kSleep}), {{"mission_timeout_s", 0.25}});
  const auto result = h.finish(h.sendGoal());
  ASSERT_TRUE(result);
  EXPECT_EQ(result->code, ResultCode::ABORTED);
  EXPECT_TRUE(h.endedAs("failed"));
  const auto names = h.stateNames();
  EXPECT_EQ(std::count(names.begin(), names.end(), "cancelled"), 0);
  const auto ends = h.adapter->ends();
  ASSERT_EQ(ends.size(), 1u);
  EXPECT_FALSE(ends[0].completed);
  EXPECT_EQ(ends[0].reason, "mission timeout");
}

TEST(MissionExecutorLifecycleTest, CancelBeforeBeginHasNothingToEnd)
{
  ExecutorHarness h(kSleep);
  auto handle = h.sendGoal();
  ASSERT_NE(handle, nullptr);
  ASSERT_TRUE(h.waitForState("running"));
  h.action_client->async_cancel_goal(handle);
  const auto result = h.finish(handle);
  ASSERT_TRUE(result);
  EXPECT_EQ(result->code, ResultCode::CANCELED);
  EXPECT_TRUE(h.adapter->ends().empty());
  // tools/run_mission.py looks for exactly this.
  EXPECT_TRUE(has(result->result->return_message, " the mission had not begun"));
  EXPECT_TRUE(h.endedAs("cancelled"));
}

// Cancels a mission while the goal of each phase is on its way, and again while it runs.
TEST(MissionExecutorLifecycleTest, CancelInEveryPhaseOfAFlightEndsTheMission)
{
  const std::string flight = sequence({kBegin, kTakeoff, goTo(1), kHold, kLand});
  for (size_t phase = 0; phase < 4; ++phase) {
    for (const bool accepted : {false, true}) {
      SCOPED_TRACE("goal " + std::to_string(phase + 1) + (accepted ? " running" : " on its way"));
      ExecutorHarness h(flight);
      StandInServer<Takeoff> takeoff("flight/takeoff", false, true);
      StandInServer<GoTo> go_to("flight/go_to", false, true);
      StandInServer<Hold> hold("flight/hold", false, true);
      StandInServer<Land> land("flight/land", false, true);
      auto handle = h.sendGoal();
      ASSERT_NE(handle, nullptr);
      const auto reach = [&](auto & server, size_t its_phase) {
        if (its_phase > phase) {
          return;
        }
        ASSERT_TRUE(server.waitForGoals(1));
        EXPECT_EQ(server.goal(0).sequence, its_phase + 1);
        EXPECT_EQ(server.goal(0).mission_id, h.adapter->begun().at(0));
        if (its_phase < phase || accepted) {
          server.answer(0, true);
          ASSERT_TRUE(eventually([&] { return server.resultRequested(0); }));
        }
        if (its_phase < phase) {
          server.finish(0, server.kSucceeded);
        }
      };
      reach(takeoff, 0);
      reach(go_to, 1);
      reach(hold, 2);
      reach(land, 3);
      ASSERT_FALSE(HasFatalFailure());
      h.action_client->async_cancel_goal(handle);
      const auto result = h.finish(handle, 2s);
      ASSERT_TRUE(result);
      EXPECT_EQ(result->code, ResultCode::CANCELED);
      EXPECT_TRUE(h.endedAs("cancelled"));
      const auto ends = h.adapter->ends();
      ASSERT_EQ(ends.size(), 1u);
      EXPECT_FALSE(ends[0].completed);
      EXPECT_EQ(ends[0].reason, "mission cancelled");
      // The tree gave up this goal after its last tick.
      EXPECT_TRUE(eventually(
        [&] { return h.adapter->progress().back().second.cancelled_through == phase + 1; }, 1s));
      if (accepted) {
        EXPECT_TRUE(eventually([&] {
          return phase == 0   ? takeoff.cancelRequested(0)
                 : phase == 1 ? go_to.cancelRequested(0)
                 : phase == 2 ? hold.cancelRequested(0)
                              : land.cancelRequested(0);
        }));
      }
    }
  }
}

TEST(MissionExecutorLifecycleTest, ShutdownDuringRecoveryWakesWaitAndJoinsBeforeDestruction)
{
  ExecutorHarness h(sequence({kBegin, "<AlwaysSuccess/>"}), {{"recovery_timeout_s", 30.0}});
  h.adapter->flyWhenBegun();
  auto handle = h.sendGoal();
  ASSERT_NE(handle, nullptr);
  ASSERT_TRUE(h.waitForState("recovering"));
  const auto shutdown_start = std::chrono::steady_clock::now();
  h.server->shutdown();
  EXPECT_LT(std::chrono::steady_clock::now() - shutdown_start, 2000ms);
  const auto result = h.finish(handle);
  ASSERT_TRUE(result);
  EXPECT_EQ(result->code, ResultCode::ABORTED);
  EXPECT_TRUE(h.waitForState("recovery_unconfirmed", 1s));
}

TEST(MissionExecutorLifecycleTest, LiveShutdownEndsTheMissionAndStopsAdmissions)
{
  ExecutorHarness h(sequence({kBegin, kSleep}));
  h.adapter->flyWhenBegun();
  auto handle = h.sendGoal();
  ASSERT_NE(handle, nullptr);
  ASSERT_TRUE(eventually([&] { return h.adapter->begun().size() == 1; }));
  const auto shutdown_start = std::chrono::steady_clock::now();
  h.server->shutdown();
  EXPECT_LT(std::chrono::steady_clock::now() - shutdown_start, 2000ms);
  const auto result = h.finish(handle);
  ASSERT_TRUE(result);
  EXPECT_EQ(result->code, ResultCode::ABORTED);
  const auto ends = h.adapter->ends();
  ASSERT_EQ(ends.size(), 1u);
  EXPECT_FALSE(ends[0].completed);
  EXPECT_EQ(ends[0].reason, "the mission program was stopped");
  EXPECT_EQ(h.sendGoal(), nullptr);
}

TEST(MissionExecutorLifecycleTest, LastWordOfAStoppedProgramIsSaidAgain)
{
  // The first question gets lost: asked by the stop itself, or long open when the stop comes.
  for (const bool open : {false, true}) {
    SCOPED_TRACE(open ? "already asked" : "asked by the stop");
    ExecutorHarness h(sequence({kBegin, goTo(1), open ? "<AlwaysFailure/>" : kSleep}));
    h.adapter->flyWhenBegun();
    h.adapter->ignoreEnds(1);
    StandInServer<GoTo> go_to("flight/go_to", true, true);
    auto handle = h.sendGoal();
    ASSERT_TRUE(go_to.waitForGoals(1));
    if (open) {
      go_to.finish(0, go_to.kSucceeded);
      ASSERT_TRUE(eventually([&] { return h.adapter->ends().size() == 1; }));
      std::this_thread::sleep_for(700ms);
    }
    const auto stopped_at = std::chrono::steady_clock::now();
    h.server->shutdown();
    EXPECT_LT(std::chrono::steady_clock::now() - stopped_at, 700ms);
    EXPECT_EQ(h.adapter->ends().size(), 2u);
    EXPECT_EQ(h.adapter->progress().back().second.cancelled_through, open ? 0u : 1u);
  }
}

TEST(MissionExecutorLifecycleTest, MistakeInAPluginEndsTheMissionAtTheAdapter)
{
  ExecutorHarness h(
    sequence({kBegin, R"(<UndecidedTakeoff name="MyTakeoff" action_name="flight/takeoff"/>)"}));
  StandInServer<Takeoff> takeoff("flight/takeoff", true, true);
  auto handle = h.sendGoal();
  ASSERT_NE(handle, nullptr);
  ASSERT_TRUE(takeoff.waitForGoals(1));
  takeoff.finish(0, takeoff.kSucceeded);
  const auto result = h.finish(handle);
  ASSERT_TRUE(result);
  EXPECT_EQ(result->code, ResultCode::ABORTED);
  EXPECT_TRUE(
    has(result->result->return_message, "MyTakeoff: onResult() must return SUCCESS or FAILURE"))
    << result->result->return_message;
  const auto ends = h.adapter->ends();
  ASSERT_EQ(ends.size(), 1u);
  EXPECT_FALSE(ends[0].completed);
  EXPECT_TRUE(has(ends[0].reason, "onResult() must return")) << ends[0].reason;
  EXPECT_TRUE(h.endedAs("failed"));
  EXPECT_TRUE(has(h.lastDetail(), "onResult() must return")) << h.lastDetail();
}

// ---- What the adapter answers decides ----

TEST(MissionExecutorFlightTest, RefusedGoalFailsTheMissionWithItsOwnWords)
{
  ExecutorHarness h(sequence({kBegin, goTo(60)}));
  StandInServer<GoTo> go_to("flight/go_to", true, true);
  auto handle = h.sendGoal();
  ASSERT_TRUE(go_to.waitForGoals(1));
  go_to.finish(0, go_to.kAborted, ending<GoTo>(Code::OUTSIDE_LIMITS, "60 m, max_radius is 50 m"));
  const auto result = h.finish(handle);
  ASSERT_TRUE(result);
  EXPECT_EQ(result->code, ResultCode::ABORTED);
  const std::string cause = "60 m, max_radius is 50 m (code 105)";
  EXPECT_TRUE(has(result->result->return_message, cause)) << result->result->return_message;
  EXPECT_TRUE(h.endedAs("failed"));
  EXPECT_TRUE(has(h.lastDetail(), cause)) << h.lastDetail();
  const auto ends = h.adapter->ends();
  ASSERT_EQ(ends.size(), 1u);
  EXPECT_TRUE(has(ends[0].reason, cause)) << ends[0].reason;
}

TEST(MissionExecutorFlightTest, LastFailureThatLedToEndIsReportedAndOverCodeAlwaysWins)
{
  // The Fallback tries a second goal after the first fails. The last failure that led to the end
  // is reported; a code from 300 on always wins (also tested when first in MissionEndingCodeAlwaysWinsOverLaterFailure).
  const std::vector<std::tuple<uint16_t, std::string>> seconds = {
    {Code::WRONG_PHASE, "the second (code 103)"}, {Code::LAND_NOW, "the second (code 306)"}};
  for (const auto & [code, cause] : seconds) {
    ExecutorHarness h(sequence({kBegin, "<Fallback>" + goTo(1) + goTo(0) + "</Fallback>"}));
    StandInServer<GoTo> go_to("flight/go_to", true, true);
    auto handle = h.sendGoal();
    ASSERT_TRUE(go_to.waitForGoals(1));
    go_to.finish(0, go_to.kAborted, ending<GoTo>(Code::TIMEOUT, "it took too long"));
    ASSERT_TRUE(go_to.waitForGoals(2));
    EXPECT_EQ(go_to.goal(1).sequence, 2u);
    go_to.finish(1, go_to.kAborted, ending<GoTo>(code, "the second"));
    const auto result = h.finish(handle);
    ASSERT_TRUE(result);
    EXPECT_TRUE(has(result->result->return_message, cause)) << result->result->return_message;
  }
}

TEST(MissionExecutorFlightTest, RetryThatWorkedIsNoCause)
{
  ExecutorHarness h(sequence(
    {kBegin, "<RetryUntilSuccessful num_attempts=\"2\">" + goTo(1) + "</RetryUntilSuccessful>",
     "<AlwaysFailure/>"}));
  StandInServer<GoTo> go_to("flight/go_to", true, true);
  auto handle = h.sendGoal();
  ASSERT_TRUE(go_to.waitForGoals(1));
  go_to.finish(0, go_to.kAborted, ending<GoTo>(Code::TIMEOUT, "it took too long"));
  ASSERT_TRUE(go_to.waitForGoals(2));
  go_to.finish(1, go_to.kSucceeded);
  const auto result = h.finish(handle);
  ASSERT_TRUE(result);
  EXPECT_FALSE(has(result->result->return_message, "it took too long"))
    << result->result->return_message;
}

TEST(MissionExecutorFlightTest, FailureThatTheTreeDealtWithIsNoCause)
{
  // The Fallback finds another way. Later something else fails.
  ExecutorHarness h(sequence({kBegin, "<Fallback>" + goTo(1) + goTo(2) + "</Fallback>", goTo(3)}));
  StandInServer<GoTo> go_to("flight/go_to", true, true);
  auto handle = h.sendGoal();
  ASSERT_TRUE(go_to.waitForGoals(1));
  go_to.finish(0, go_to.kAborted, ending<GoTo>(Code::OUTSIDE_LIMITS, "too far"));
  ASSERT_TRUE(go_to.waitForGoals(2));
  go_to.finish(1, go_to.kSucceeded);
  ASSERT_TRUE(go_to.waitForGoals(3));
  go_to.finish(2, go_to.kAborted, ending<GoTo>(Code::TIMEOUT, "it took too long"));
  const auto result = h.finish(handle);
  ASSERT_TRUE(result);
  const auto message = result->result->return_message;
  EXPECT_TRUE(has(message, "it took too long (code 202)")) << message;
  EXPECT_FALSE(has(message, "too far")) << message;
}

TEST(MissionExecutorFlightTest, GoalThatTheTreeReplacedIsNotToBlame)
{
  ExecutorHarness h(sequence(
    {kBegin,
     "<Parallel success_count=\"1\" failure_count=\"2\">" + kHold + goTo(1) + "</Parallel>"}));
  StandInServer<Hold> hold("flight/hold", true, true);
  StandInServer<GoTo> go_to("flight/go_to", true, true);
  auto handle = h.sendGoal();
  ASSERT_TRUE(hold.waitForGoals(1));
  ASSERT_TRUE(go_to.waitForGoals(1));
  hold.finish(0, hold.kAborted, ending<Hold>(Code::REPLACED, "replaced by goal 2"));
  EXPECT_FALSE(h.finish(handle, 300ms));
  go_to.finish(0, go_to.kAborted, ending<GoTo>(Code::TIMEOUT, "it took too long"));
  const auto result = h.finish(handle);
  ASSERT_TRUE(result);
  const auto message = result->result->return_message;
  EXPECT_TRUE(has(message, "it took too long (code 202)")) << message;
}

TEST(MissionExecutorFlightTest, MissionThatTheAdapterEndedStopsTheTree)
{
  // Nothing in this tree waits for the adapter, so only the state can tell.
  ExecutorHarness h(sequence({kBegin, kSleep}));
  h.adapter->flyWhenBegun();
  auto handle = h.sendGoal();
  ASSERT_TRUE(eventually([&] { return h.adapter->begun().size() == 1; }));
  EXPECT_FALSE(h.waitForState("recovering", 300ms));
  h.adapter->endWith(Code::PILOT_TOOK_OVER, "a pilot took over");
  h.adapter->change([](VehicleState & s) {
    s.phase = s.PHASE_HANDED_OVER;
    s.mission_ending = true;
    s.detail = "a pilot took over";
  });
  ASSERT_TRUE(h.waitForState("recovering", 1s));
  h.adapter->touchDown();
  const auto result = h.finish(handle);
  ASSERT_TRUE(result);
  EXPECT_EQ(result->code, ResultCode::ABORTED);
  EXPECT_TRUE(has(result->result->return_message, "a pilot took over (code 300)"))
    << result->result->return_message;
  EXPECT_TRUE(h.endedAs("failed"));
}

TEST(MissionExecutorFlightTest, MissingServerIsRefusedBeforeBeginWithoutArming)
{
  ExecutorHarness h(
    sequence(
      {kBegin, kTakeoff,
       R"(<GoTo action_name="flight/missing" frame="mission" x="1" y="0" z="2"/>)"}),
    {{"ros_plugins_timeout", 300}});
  StandInServer<Takeoff> takeoff("flight/takeoff", true, true);
  const auto result = h.finish(h.sendGoal(), 5s);
  ASSERT_TRUE(result);
  EXPECT_EQ(result->code, ResultCode::ABORTED);
  EXPECT_TRUE(has(result->result->return_message, "missing server before takeoff"))
    << result->result->return_message;
  EXPECT_TRUE(has(result->result->return_message, "flight/missing"))
    << result->result->return_message;
  EXPECT_TRUE(has(result->result->return_message, "the mission had not begun"))
    << result->result->return_message;
  EXPECT_TRUE(h.adapter->begun().empty());
  EXPECT_EQ(takeoff.goals(), 0u);
}

TEST(MissionExecutorFlightTest, NothingFoundAndTimeLimitReportRealCause)
{
  {
    ExecutorHarness h(sequence({kBegin, R"(<TargetVisible topic_name="/mock/none"/>)"}));
    const auto result = h.finish(h.sendGoal());
    ASSERT_TRUE(result);
    EXPECT_EQ(result->code, ResultCode::ABORTED);
    EXPECT_TRUE(has(
      result->result->return_message,
      "the tree failed; last condition not met: TargetVisible: no detections arrived on "
      "/mock/none"))
      << result->result->return_message;
  }
  {
    ExecutorHarness h(
      sequence({kBegin, R"(<TimeLimit seconds="0.2"><Wait seconds="60"/></TimeLimit>)"}));
    const auto result = h.finish(h.sendGoal());
    ASSERT_TRUE(result);
    EXPECT_EQ(result->code, ResultCode::ABORTED);
    EXPECT_TRUE(has(result->result->return_message, "TimeLimit timed out after 0.2 s"))
      << result->result->return_message;
  }
  {
    // A hard failure beats a soft condition failure inside a ReactiveFallback.
    ExecutorHarness h(sequence(
      {kBegin, "<ReactiveFallback><TargetDetected topic_name=\"/mock/none\"/>" + goTo(60) +
                 "</ReactiveFallback>"}));
    StandInServer<GoTo> go_to("flight/go_to", true, true);
    auto handle = h.sendGoal();
    ASSERT_TRUE(go_to.waitForGoals(1));
    go_to.finish(0, go_to.kAborted, ending<GoTo>(Code::OUTSIDE_LIMITS, "60 m, max_radius is 50 m"));
    const auto result = h.finish(handle);
    ASSERT_TRUE(result);
    EXPECT_TRUE(has(result->result->return_message, "60 m, max_radius is 50 m (code 105)"))
      << result->result->return_message;
  }
}

TEST(MissionExecutorFlightTest, PilotTakeoverWithTersePx4DetailSaysPilotTookOver)
{
  ExecutorHarness h(sequence({kBegin, kSleep}));
  h.adapter->flyWhenBegun();
  auto handle = h.sendGoal();
  ASSERT_TRUE(eventually([&] { return h.adapter->begun().size() == 1; }));
  h.adapter->endWith(Code::PILOT_TOOK_OVER, "PX4 is in mode 2");
  h.adapter->change([](VehicleState & s) {
    s.phase = s.PHASE_HANDED_OVER;
    s.mission_ending = true;
    s.detail = "PX4 is in mode 2";
  });
  ASSERT_TRUE(h.waitForState("recovering", 1s));
  h.adapter->touchDown();
  const auto result = h.finish(handle);
  ASSERT_TRUE(result);
  EXPECT_EQ(result->code, ResultCode::ABORTED);
  EXPECT_TRUE(has(result->result->return_message, "a pilot took over"))
    << result->result->return_message;
  EXPECT_TRUE(has(result->result->return_message, "PX4 is in mode 2 (code 300)"))
    << result->result->return_message;
}

TEST(MissionExecutorFlightTest, EndingCodeDoesNotFollowCurrentControl)
{
  // In both cases the pilot is flying now, after the failsafe ended the mission.
  for (const bool landed : {false, true}) {
    ExecutorHarness h(sequence({kBegin, kSleep}), {{"recovery_timeout_s", 0.8}});
    h.adapter->flyWhenBegun();
    auto handle = h.sendGoal();
    ASSERT_TRUE(eventually([&] { return !h.adapter->begun().empty(); }));
    h.adapter->change([](VehicleState & s) {
      s.phase = s.PHASE_HANDED_OVER;
      s.control = s.CONTROL_PILOT;
      s.mission_ending = true;
      s.mission_ending_code = Code::PX4_FAILSAFE;
      s.detail = "the battery is critical";
    });
    ASSERT_TRUE(h.waitForState("recovering"));
    if (landed) {
      h.adapter->endWith(Code::PX4_FAILSAFE, "the battery is critical");
      h.adapter->touchDown();
    }
    const auto result = h.finish(handle);
    ASSERT_TRUE(result);
    ASSERT_TRUE(h.endedAs(landed ? "failed" : "recovery_unconfirmed"));
    EXPECT_TRUE(has(h.lastDetail(), "the battery is critical (code 301)")) << h.lastDetail();
    EXPECT_FALSE(has(h.lastDetail(), "a pilot took over")) << h.lastDetail();
  }
}

TEST(MissionExecutorFlightTest, EndingCodeDuringRecoveryWithoutDisarm)
{
  for (const bool reply : {false, true}) {
    ExecutorHarness h(
      sequence({kBegin, "<AlwaysSuccess/>"}),
      {{"recovery_timeout_s", 0.8}, {"finish_rpc_timeout_s", 0.2}});
    h.adapter->flyWhenBegun();
    if (!reply) {
      h.adapter->ignoreEnds(100);
    }
    auto handle = h.sendGoal();
    ASSERT_TRUE(eventually([&] { return !h.adapter->ends().empty(); }));
    h.adapter->change([](VehicleState & s) {
      s.phase = s.PHASE_HANDED_OVER;
      s.control = s.CONTROL_UNKNOWN;
      s.mission_ending = true;
      s.mission_ending_code = Code::PILOT_TOOK_OVER;
      s.detail = "PX4 is in mode 4";
    });
    const auto result = h.finish(handle);
    ASSERT_TRUE(result);
    EXPECT_TRUE(h.endedAs("recovery_unconfirmed"));
    EXPECT_TRUE(has(h.lastDetail(), "a pilot took over")) << h.lastDetail();
    EXPECT_TRUE(has(h.lastDetail(), "PX4 is in mode 4 (code 300)")) << h.lastDetail();
    EXPECT_TRUE(has(h.lastDetail(), "landing and disarming not confirmed")) << h.lastDetail();
  }
}

TEST(MissionExecutorFlightTest, OneEndingIsNotReportedTwice)
{
  // "Land now" during the last landing: the adapter names the reason only when it is down.
  ExecutorHarness h(sequence({kBegin, kSleep}), {{"recovery_timeout_s", 5.0}});
  h.adapter->flyWhenBegun();
  auto handle = h.sendGoal();
  ASSERT_TRUE(eventually([&] { return !h.adapter->begun().empty(); }));
  h.adapter->change([](VehicleState & s) {
    s.phase = s.PHASE_LANDING;
    s.mission_ending = true;
    s.mission_ending_code = Code::LAND_NOW;
    s.detail = "goal 2";
  });
  ASSERT_TRUE(h.waitForState("recovering"));
  h.adapter->endWith(Code::LAND_NOW, "land now: operator");
  h.adapter->touchDown();
  ASSERT_TRUE(h.finish(handle));
  ASSERT_TRUE(h.endedAs("failed"));
  EXPECT_TRUE(has(h.lastDetail(), "land now: operator (code 306)")) << h.lastDetail();
  EXPECT_FALSE(has(h.lastDetail(), "before that")) << h.lastDetail();
}

TEST(MissionExecutorFlightTest, EndingCodePreservesTheEarlierGoalFailure)
{
  ExecutorHarness h(sequence({kBegin, goTo(1)}), {{"recovery_timeout_s", 0.8}});
  h.adapter->flyWhenBegun();
  StandInServer<GoTo> go_to("flight/go_to", true, true);
  auto handle = h.sendGoal();
  ASSERT_TRUE(go_to.waitForGoals(1));
  go_to.finish(0, go_to.kAborted, ending<GoTo>(Code::TIMEOUT, "it took too long"));
  ASSERT_TRUE(eventually([&] { return !h.adapter->ends().empty(); }));
  h.adapter->change([](VehicleState & s) {
    s.phase = s.PHASE_HANDED_OVER;
    s.mission_ending_code = Code::POSITION_LOST;
    s.detail = "no position";
  });
  ASSERT_TRUE(h.finish(handle));
  ASSERT_TRUE(h.endedAs("recovery_unconfirmed"));
  EXPECT_TRUE(has(h.lastDetail(), "it took too long (code 202)")) << h.lastDetail();
  EXPECT_TRUE(has(h.lastDetail(), "no position (code 304)")) << h.lastDetail();
}

TEST(MissionExecutorFlightTest, CancelResultSaysMissionCancelled)
{
  ExecutorHarness h(sequence({kBegin, kSleep}));
  auto handle = h.sendGoal();
  ASSERT_TRUE(eventually([&] { return h.adapter->begun().size() == 1; }));
  h.action_client->async_cancel_goal(handle);
  const auto result = h.finish(handle);
  ASSERT_TRUE(result);
  EXPECT_EQ(result->code, ResultCode::CANCELED);
  EXPECT_TRUE(has(result->result->return_message, "mission cancelled"))
    << result->result->return_message;
  EXPECT_TRUE(has(result->result->return_message, "landed and disarmed confirmed"))
    << result->result->return_message;
}

TEST(MissionExecutorFlightTest, CompletedMissionPublishesRecoveringBeforeEndMissionReply)
{
  ExecutorHarness h(sequence({kBegin, "<AlwaysSuccess/>"}), {{"finish_rpc_timeout_s", 1.5}});
  h.adapter->ignoreEnds(1);
  auto handle = h.sendGoal();
  EXPECT_TRUE(h.waitForState("recovering", 1s));
  const auto result = h.finish(handle, 10s);
  ASSERT_TRUE(result);
  EXPECT_EQ(result->code, ResultCode::SUCCEEDED);
  EXPECT_TRUE(h.endedAs("succeeded"));
}

TEST(MissionExecutorFlightTest, MissingServerFromMissionParameterIsRefusedBeforeBegin)
{
  ExecutorHarness h(
    sequence(
      {kBegin, kTakeoff, R"(<GoTo action_name="{srv}" frame="mission" x="1" y="0" z="2"/>)"}),
    {{"mission_string_keys", std::vector<std::string>{"srv"}},
     {"mission_string_values", std::vector<std::string>{"flight/typo"}},
     {"ros_plugins_timeout", 300}});
  StandInServer<Takeoff> takeoff("flight/takeoff", true, true);
  const auto result = h.finish(h.sendGoal(), 5s);
  ASSERT_TRUE(result);
  EXPECT_EQ(result->code, ResultCode::ABORTED);
  EXPECT_TRUE(has(result->result->return_message, "missing server before takeoff"))
    << result->result->return_message;
  EXPECT_TRUE(has(result->result->return_message, "flight/typo")) << result->result->return_message;
  EXPECT_TRUE(has(result->result->return_message, "the mission had not begun"))
    << result->result->return_message;
  EXPECT_TRUE(h.adapter->begun().empty());
  EXPECT_EQ(takeoff.goals(), 0u);
}

TEST(MissionExecutorFlightTest, ServerNameNotKnownBeforeTakeoffIsRefusedBeforeBegin)
{
  // A misspelled entry, and one that a step of the tree fills in only during the flight.
  // Last, a node whose port is empty because it knows a name that the tree does not show.
  const std::string go_to = R"(<GoTo action_name="{srv}" frame="mission" x="1" y="0" z="2"/>)";
  const std::vector<std::pair<std::string, std::string>> trees = {
    {sequence({kBegin, kTakeoff, go_to}), "action_name=\"{srv}\""},
    {sequence({kBegin, kTakeoff, R"(<Script code="srv := 'flight/go_to'"/>)", go_to}),
     "action_name=\"{srv}\""},
    {sequence({kBegin, kTakeoff, "<PrivateServerName/>"}), "PrivateServerName (action_name=\"\")"}};
  for (const auto & [tree, shown] : trees) {
    ExecutorHarness h(tree, {{"ros_plugins_timeout", 300}});
    StandInServer<Takeoff> takeoff("flight/takeoff", true, true);
    const auto result = h.finish(h.sendGoal(), 5s);
    ASSERT_TRUE(result);
    EXPECT_EQ(result->code, ResultCode::ABORTED);
    EXPECT_TRUE(has(result->result->return_message, "server name not known before takeoff"))
      << result->result->return_message;
    EXPECT_TRUE(has(result->result->return_message, shown)) << result->result->return_message;
    EXPECT_TRUE(has(result->result->return_message, "the mission had not begun"))
      << result->result->return_message;
    EXPECT_TRUE(h.adapter->begun().empty());
    EXPECT_EQ(takeoff.goals(), 0u);
  }
}

TEST(MissionExecutorFlightTest, CancelWhileWaitingForMissingServerEndsImmediately)
{
  ExecutorHarness h(
    sequence({kBegin, R"(<GoTo action_name="flight/missing" frame="mission" x="1" y="0" z="2"/>)"}),
    {{"ros_plugins_timeout", 5000}});
  auto handle = h.sendGoal();
  ASSERT_NE(handle, nullptr);
  std::this_thread::sleep_for(150ms);
  const auto cancelled_at = std::chrono::steady_clock::now();
  h.action_client->async_cancel_goal(handle);
  const auto result = h.finish(handle, 6s);
  const auto elapsed = std::chrono::steady_clock::now() - cancelled_at;
  ASSERT_TRUE(result);
  EXPECT_EQ(result->code, ResultCode::CANCELED);
  EXPECT_LT(elapsed, 1500ms);
  EXPECT_TRUE(has(result->result->return_message, "mission cancelled; the mission had not begun"))
    << result->result->return_message;
}

TEST(MissionExecutorFlightTest, FallbackAfterTimeLimitReportsFinalRefusal)
{
  ExecutorHarness h(sequence(
    {kBegin, "<Fallback><TimeLimit seconds=\"0.2\"><Wait seconds=\"60\"/></TimeLimit>" + goTo(60) +
               "</Fallback>"}));
  StandInServer<GoTo> go_to("flight/go_to", true, true);
  auto handle = h.sendGoal();
  ASSERT_TRUE(go_to.waitForGoals(1));
  go_to.finish(0, go_to.kAborted, ending<GoTo>(Code::OUTSIDE_LIMITS, "60 m, max_radius is 50 m"));
  const auto result = h.finish(handle);
  ASSERT_TRUE(result);
  EXPECT_EQ(result->code, ResultCode::ABORTED);
  EXPECT_TRUE(has(result->result->return_message, "60 m, max_radius is 50 m (code 105)"))
    << result->result->return_message;
  EXPECT_FALSE(has(result->result->return_message, "TimeLimit")) << result->result->return_message;
}

TEST(MissionExecutorFlightTest, TimeLimitAroundRetryReportsTimeoutWithLastInnerCause)
{
  ExecutorHarness h(sequence(
    {kBegin, "<TimeLimit seconds=\"0.6\"><RetryUntilSuccessful num_attempts=\"-1\">" + goTo(1) +
               "</RetryUntilSuccessful></TimeLimit>"}));
  StandInServer<GoTo> go_to("flight/go_to", true, true);
  auto handle = h.sendGoal();
  ASSERT_TRUE(go_to.waitForGoals(1));
  go_to.finish(0, go_to.kAborted, ending<GoTo>(Code::OUTSIDE_LIMITS, "an early, retried refusal"));
  const auto result = h.finish(handle);
  ASSERT_TRUE(result);
  EXPECT_EQ(result->code, ResultCode::ABORTED);
  EXPECT_TRUE(has(result->result->return_message, "TimeLimit timed out after 0.6 s ("))
    << result->result->return_message;
  EXPECT_TRUE(has(result->result->return_message, "an early, retried refusal (code 105)"))
    << result->result->return_message;
}

TEST(MissionExecutorFlightTest, ConditionUsedToChooseBranchIsNotBlamedForLaterFailure)
{
  {
    ExecutorHarness h(sequence(
      {kBegin,
       "<IfThenElse><TargetVisible topic_name=\"/probe/a\"/><AlwaysSuccess/>"
       "<Sequence><Wait seconds=\"0.1\"/><AlwaysFailure/></Sequence></IfThenElse>"}));
    const auto result = h.finish(h.sendGoal());
    ASSERT_TRUE(result);
    EXPECT_EQ(result->code, ResultCode::ABORTED);
    EXPECT_FALSE(has(result->result->return_message, "TargetVisible"))
      << result->result->return_message;
    EXPECT_TRUE(has(result->result->return_message, "the tree failed"))
      << result->result->return_message;
  }
  {
    ExecutorHarness h(sequence(
      {kBegin,
       "<IfThenElse><TargetVisible topic_name=\"/probe/a\"/><AlwaysSuccess/>"
       "<Sequence><Wait seconds=\"0.1\"/><ScriptCondition name=\"battery_ok\" code=\"1 == 2\"/>"
       "</Sequence></IfThenElse>"}));
    const auto result = h.finish(h.sendGoal());
    ASSERT_TRUE(result);
    EXPECT_EQ(result->code, ResultCode::ABORTED);
    EXPECT_FALSE(has(result->result->return_message, "/probe/a")) << result->result->return_message;
    EXPECT_TRUE(
      has(result->result->return_message, "the tree failed; last condition not met: battery_ok"))
      << result->result->return_message;
  }
  {
    ExecutorHarness h(sequence(
      {kBegin,
       "<IfThenElse><TargetVisible topic_name=\"/probe/a\"/><AlwaysSuccess/>"
       "<TargetVisible topic_name=\"/probe/b\"/></IfThenElse>"}));
    const auto result = h.finish(h.sendGoal());
    ASSERT_TRUE(result);
    EXPECT_EQ(result->code, ResultCode::ABORTED);
    EXPECT_FALSE(has(result->result->return_message, "/probe/a")) << result->result->return_message;
    EXPECT_TRUE(has(
      result->result->return_message,
      "the tree failed; last condition not met: TargetVisible: no detections arrived on /probe/b"))
      << result->result->return_message;
  }
}

TEST(MissionExecutorFlightTest, RefusalStaysTheCauseWhateverTheTreeDoesAfterIt)
{
  const std::string code_example =
    R"(<Fallback><GoTo frame="mission" x="60" y="0" z="2" code="{code}"/><Sequence>)"
    R"(<ScriptCondition code="code == 999"/>)" +
    goTo(40) + "</Sequence></Fallback>";
  for (const auto & body : {
         "<Fallback>" + goTo(60) +
           R"(<Sequence><Wait seconds="0.1"/><AlwaysFailure/></Sequence></Fallback>)",
         code_example,
         R"(<TimeLimit seconds="0.6"><ReactiveFallback><TargetDetected topic_name="/probe/a"/>)"
         R"(<RetryUntilSuccessful num_attempts="-1">)" +
           goTo(60) + "</RetryUntilSuccessful></ReactiveFallback></TimeLimit>",
       }) {
    ExecutorHarness h(sequence({kBegin, body}));
    StandInServer<GoTo> go_to("flight/go_to", true, true);
    auto handle = h.sendGoal();
    ASSERT_TRUE(go_to.waitForGoals(1));
    go_to.finish(0, go_to.kAborted, ending<GoTo>(Code::OUTSIDE_LIMITS, "max_radius is 50 m"));
    const auto result = h.finish(handle);
    ASSERT_TRUE(result);
    EXPECT_EQ(result->code, ResultCode::ABORTED);
    EXPECT_TRUE(has(result->result->return_message, "max_radius is 50 m (code 105)"))
      << body << "\n"
      << result->result->return_message;
  }
}

TEST(MissionExecutorFlightTest, RemappedServerCountsAsThere)
{
  std::vector<std::string> remap = {"--ros-args"};
  for (const char * part : {"send_goal", "cancel_goal", "get_result", "feedback", "status"}) {
    remap.insert(
      remap.end(),
      {"-r", std::string("flight/go_to/_action/") + part + ":=other/go_to/_action/" + part});
  }
  ExecutorHarness h(
    sequence({kBegin, goTo(1)}), {{"ros_plugins_timeout", 1000}}, true, "TestMission", remap);
  StandInServer<GoTo> go_to("other/go_to", true, true);
  auto handle = h.sendGoal();
  ASSERT_TRUE(go_to.waitForGoals(1));
  go_to.finish(0, go_to.kSucceeded, ending<GoTo>(Code::OK, "done"));
  const auto result = h.finish(handle);
  ASSERT_TRUE(result);
  EXPECT_EQ(result->code, ResultCode::SUCCEEDED) << result->result->return_message;
}

TEST(MissionExecutorFlightTest, TheClimbBeforeAGoalFollowsTheVehiclesLowHeight)
{
  ExecutorHarness h(sequence({kBegin, goTo(3)}), {{"low_height", 1.5}});
  h.adapter->flyWhenBegun();
  StandInServer<GoTo> go_to("flight/go_to", true, true);
  auto handle = h.sendGoal();
  ASSERT_TRUE(go_to.waitForGoals(1));
  auto refused = ending<GoTo>(Code::OUTSIDE_LIMITS);
  refused.final_pose.header.frame_id = "mission";
  refused.final_pose.pose.position.z = 1.2;  // low for this vehicle, not for the x500
  go_to.finish(0, go_to.kAborted, refused);
  ASSERT_TRUE(go_to.waitForGoals(2));
  EXPECT_DOUBLE_EQ(go_to.goal(1).target.point.z, 1.9);
  go_to.finish(1, go_to.kAborted, ending<GoTo>(Code::TIMEOUT));
  EXPECT_TRUE(h.finish(handle));
}

TEST(MissionExecutorFlightTest, ConditionFailureTextUpdatesWhenDetectionsArriveLater)
{
  ExecutorHarness h(sequence(
    {kBegin,
     "<TimeLimit seconds=\"0.6\"><ReactiveFallback>"
     "<TargetDetected topic_name=\"/mock/late\"/><Wait seconds=\"60\"/>"
     "</ReactiveFallback></TimeLimit>"}));
  auto pub = h.harness_node->create_publisher<vision_msgs::msg::Detection3DArray>("/mock/late", 10);
  auto handle = h.sendGoal();
  std::this_thread::sleep_for(150ms);
  for (int i = 0; i < 5; ++i) {
    pub->publish(vision_msgs::msg::Detection3DArray());
    std::this_thread::sleep_for(20ms);
  }
  const auto result = h.finish(handle);
  ASSERT_TRUE(result);
  EXPECT_EQ(result->code, ResultCode::ABORTED);
  EXPECT_TRUE(has(
    result->result->return_message,
    "TimeLimit timed out after 0.6 s (TargetDetected: no target found on /mock/late)"))
    << result->result->return_message;
}

TEST(MissionExecutorFlightTest, MissionEndingCodeAlwaysWinsOverLaterFailure)
{
  ExecutorHarness h(sequence({kBegin, "<Fallback>" + goTo(1) + goTo(0) + "</Fallback>"}));
  StandInServer<GoTo> go_to("flight/go_to", true, true);
  auto handle = h.sendGoal();
  ASSERT_TRUE(go_to.waitForGoals(1));
  go_to.finish(0, go_to.kAborted, ending<GoTo>(Code::LAND_NOW, "emergency land"));
  ASSERT_TRUE(go_to.waitForGoals(2));
  go_to.finish(1, go_to.kAborted, ending<GoTo>(Code::WRONG_PHASE, "wrong phase"));
  const auto result = h.finish(handle);
  ASSERT_TRUE(result);
  EXPECT_TRUE(has(result->result->return_message, "emergency land (code 306)"))
    << result->result->return_message;
}

// ---- An adapter that disappears, and one that starts again ----

TEST(MissionExecutorFlightTest, AdapterThatDisappearsEndsTheMission)
{
  ExecutorHarness h(sequence({kBegin, goTo(1)}), {{"recovery_timeout_s", 1.0}});
  h.adapter->flyWhenBegun();
  StandInServer<GoTo> go_to("flight/go_to", true, true);
  auto handle = h.sendGoal();
  ASSERT_TRUE(go_to.waitForGoals(1));
  h.adapter.reset();
  EXPECT_FALSE(h.waitForState("recovering", 2s));  // a short gap is no reason
  const auto result = h.finish(handle, 5s);
  ASSERT_TRUE(result);
  EXPECT_EQ(result->code, ResultCode::ABORTED);
  EXPECT_TRUE(has(result->result->return_message, "the flight adapter has gone silent"))
    << result->result->return_message;
  EXPECT_TRUE(h.endedAs("recovery_unconfirmed"));
}

TEST(MissionExecutorFlightTest, TheVehicleSaysHowLongTheAdapterMayBeSilent)
{
  ExecutorHarness h(
    sequence({kBegin, goTo(1)}), {{"recovery_timeout_s", 0.5}, {"adapter_silence_s", 0.8}});
  h.adapter->flyWhenBegun();
  StandInServer<GoTo> go_to("flight/go_to", true, true);
  auto handle = h.sendGoal();
  ASSERT_TRUE(go_to.waitForGoals(1));
  h.adapter.reset();
  EXPECT_TRUE(h.waitForState("recovering", 2s));  // with the default 3 s it would still fly
  const auto result = h.finish(handle, 3s);
  ASSERT_TRUE(result);
  EXPECT_TRUE(has(result->result->return_message, "the flight adapter has gone silent"))
    << result->result->return_message;
}

TEST(MissionExecutorFlightTest, AFrozenProgramDoesNotTakeTheAdapterForSilent)
{
  // It hears nothing for 2.2 s, and for 2 s of that it was frozen itself. Without that, 1.3 s would be too long.
  ExecutorHarness h(
    sequence(
      {kBegin, R"(<Wait seconds="0.5"/>)", "<Freeze/>", "<Freeze/>", R"(<Wait seconds="0.5"/>)"}),
    {{"adapter_silence_s", 0.8}});
  auto handle = h.sendGoal();
  ASSERT_TRUE(eventually([&] { return !h.adapter->progress().empty(); }));
  std::this_thread::sleep_for(400ms);
  h.adapter->fallSilent();
  std::this_thread::sleep_for(2200ms);
  h.adapter->talk();
  const auto result = h.finish(handle, 5s);
  ASSERT_TRUE(result);
  EXPECT_EQ(result->code, ResultCode::SUCCEEDED) << result->result->return_message;
}

TEST(MissionExecutorFlightTest, ADeadAdapterIsNamedAlsoWhenTheTreeHasFinished)
{
  ExecutorHarness h(
    sequence({kBegin, R"(<Wait seconds="0.3"/>)", "<Freeze/>"}),
    {{"adapter_silence_s", 0.8}, {"recovery_timeout_s", 0.5}});
  h.adapter->flyWhenBegun();
  auto handle = h.sendGoal();
  ASSERT_TRUE(eventually([&] { return !h.adapter->progress().empty(); }));
  h.adapter.reset();
  const auto result = h.finish(handle, 5s);
  ASSERT_TRUE(result);
  EXPECT_TRUE(has(result->result->return_message, "the flight adapter has gone silent"))
    << result->result->return_message;
}

TEST(MissionExecutorFlightTest, ATreeWithSlowTicksNoticesADeadAdapter)
{
  ExecutorHarness h(
    sequence(
      {kBegin, R"(<Repeat num_cycles="5"><Sequence><Freeze/>)"
               R"(<Wait seconds="0.05"/></Sequence></Repeat>)"}),
    {{"adapter_silence_s", 0.8}, {"recovery_timeout_s", 0.5}});
  h.adapter->flyWhenBegun();
  auto handle = h.sendGoal();
  ASSERT_TRUE(eventually([&] { return !h.adapter->progress().empty(); }));
  h.adapter.reset();
  EXPECT_TRUE(h.waitForState("recovering", 4s));  // the tree itself takes more than 5 s
  const auto result = h.finish(handle, 5s);
  ASSERT_TRUE(result);
  EXPECT_TRUE(has(result->result->return_message, "the flight adapter has gone silent"))
    << result->result->return_message;
}

TEST(MissionExecutorFlightTest, AdapterThatStartsAgainDoesNotKnowTheMission)
{
  ExecutorHarness h(sequence({kBegin, goTo(1)}));
  h.adapter->flyWhenBegun();
  StandInServer<GoTo> go_to("flight/go_to", true, true);
  auto handle = h.sendGoal();
  ASSERT_TRUE(go_to.waitForGoals(1));
  h.adapter.reset();
  h.adapter = std::make_unique<StandInAdapter>(false);
  h.adapter->change([](VehicleState & s) {
    s.phase = s.PHASE_HANDED_OVER;
    s.ground = s.GROUND_UNKNOWN;
  });
  h.adapter->talk();
  ASSERT_TRUE(eventually([&] { return h.adapter->ends().size() == 1; }));
  EXPECT_FALSE(h.waitForState("failed", 300ms));  // still in the air
  h.adapter->change([](VehicleState & s) { s.ground = s.GROUND_SAFE; });
  const auto result = h.finish(handle);
  ASSERT_TRUE(result);
  EXPECT_EQ(result->code, ResultCode::ABORTED);
  EXPECT_TRUE(
    has(result->result->return_message, "the flight adapter no longer knows this mission"))
    << result->result->return_message;
  EXPECT_TRUE(h.endedAs("failed"));
}

// ---- The sign of life ----

TEST(MissionProgressTest, CountsTicksAndStopsWhenTheTreeFreezes)
{
  ExecutorHarness h(
    sequence({kBegin, R"(<Wait seconds="0.5"/>)", "<Freeze/>", R"(<Wait seconds="0.5"/>)"}));
  const auto result = h.finish(h.sendGoal());
  ASSERT_TRUE(result);
  EXPECT_EQ(result->code, ResultCode::SUCCEEDED);
  const auto progress = h.adapter->progress();
  ASSERT_GE(progress.size(), 15u);
  auto longest = 0ns;
  for (size_t i = 1; i < progress.size(); ++i) {
    EXPECT_EQ(progress[i].second.mission_id, h.adapter->begun().at(0));
    EXPECT_EQ(progress[i].second.completed_ticks, progress[i - 1].second.completed_ticks + 1);
    EXPECT_GT(rclcpp::Time(progress[i].second.header.stamp).nanoseconds(), 0);
    longest =
      std::max<std::chrono::nanoseconds>(longest, progress[i].first - progress[i - 1].first);
  }
  EXPECT_GE(longest, 900ms);
}

TEST(MissionProgressTest, CarriesTheGoalThatTheTreeGaveUp)
{
  // The time limit stops goal 1 while nobody has accepted it. Goal 2 runs.
  ExecutorHarness h(sequence(
    {kBegin,
     "<Fallback><TimeLimit seconds=\"0.5\">" + goTo(1) + "</TimeLimit>" + goTo(2) + "</Fallback>",
     kSleep}));
  StandInServer<GoTo> go_to("flight/go_to", false, true);
  auto handle = h.sendGoal();
  ASSERT_TRUE(go_to.waitForGoals(1));
  ASSERT_FALSE(h.adapter->progress().empty());
  EXPECT_EQ(h.adapter->progress().back().second.cancelled_through, 0u);
  ASSERT_TRUE(go_to.waitForGoals(2));
  EXPECT_EQ(go_to.goal(0).sequence, 1u);
  EXPECT_EQ(go_to.goal(1).sequence, 2u);
  const auto newest = [&] { return h.adapter->progress().back().second; };
  ASSERT_TRUE(eventually([&] { return newest().cancelled_through == 1; }));
  go_to.answer(1, true);
  go_to.finish(1, go_to.kSucceeded);
  // Repeated with every tick, and an answered goal does not count as cancelled.
  const auto before = newest().completed_ticks;
  ASSERT_TRUE(eventually([&] { return newest().completed_ticks > before + 5; }));
  EXPECT_EQ(newest().cancelled_through, 1u);
}

// ---- The mission after this one, and mission time ----

TEST(MissionExecutorLifecycleTest, SecondMissionFliesAfterCancelDuringTakeoff)
{
  ExecutorHarness h(sequence({kBegin, kTakeoff}));
  StandInServer<Takeoff> takeoff("flight/takeoff", true, true);
  auto first = h.sendGoal();
  ASSERT_NE(first, nullptr);
  ASSERT_TRUE(eventually([&] { return takeoff.goals() == 1 && takeoff.resultRequested(0); }));
  h.action_client->async_cancel_goal(first);
  const auto cancelled = h.finish(first);
  ASSERT_TRUE(cancelled);
  EXPECT_EQ(cancelled->code, ResultCode::CANCELED);
  EXPECT_TRUE(eventually([&] { return takeoff.cancelRequested(0); }));

  auto second = h.sendGoal();
  ASSERT_NE(second, nullptr);
  ASSERT_TRUE(takeoff.waitForGoals(2));
  // A new mission has its own ID and counts its goals from 1 again.
  EXPECT_NE(takeoff.goal(1).mission_id, takeoff.goal(0).mission_id);
  EXPECT_EQ(takeoff.goal(1).sequence, 1u);
  ASSERT_FALSE(h.adapter->progress().empty());
  EXPECT_EQ(h.adapter->progress().back().second.cancelled_through, 0u);
  // The first takeoff ends only now, when the tree that sent it no longer exists.
  takeoff.finish(0, takeoff.kCanceled, ending<Takeoff>(Code::CANCELLED));
  std::this_thread::sleep_for(300ms);
  takeoff.finish(1, takeoff.kSucceeded);
  const auto result = h.finish(second);
  ASSERT_TRUE(result);
  EXPECT_EQ(result->code, ResultCode::SUCCEEDED);
}

TEST(MissionExecutorLifecycleTest, NoMissionBeforeTheSimulatorClockIsHeard)
{
  ExecutorHarness h(sequence({kBegin, kSleep}), {{"use_sim_time", true}, {"ready_wait_s", 1.0}});
  ASSERT_TRUE(h.waitForStateUpdates(2, 1s));
  EXPECT_FALSE(h.waitForState("ready", 100ms));
  EXPECT_EQ(h.sendGoal(), nullptr);
  EXPECT_TRUE(h.adapter->begun().empty());
  SimClock clock;
  clock.set(100.0);
  EXPECT_TRUE(h.waitForState("ready", 2s));
  ASSERT_NE(h.sendGoal(), nullptr);
  EXPECT_TRUE(eventually([&] { return !h.adapter->begun().empty(); }));
}

TEST(MissionExecutorLifecycleTest, OnlySimulatorTicksGiveProgress)
{
  ExecutorHarness h(kSleep, {{"use_sim_time", true}});
  SimClock clock;
  clock.set(100.0);
  ASSERT_NE(h.sendGoal(), nullptr);
  ASSERT_TRUE(eventually([&] { return !h.adapter->progress().empty(); }));
  clock.set(100.04);
  EXPECT_EQ(h.adapter->progress().size(), 1u);
  clock.set(100.06);
  EXPECT_EQ(h.adapter->progress().size(), 2u);
}

TEST(MissionExecutorLifecycleTest, AdapterSilenceAndLandingUseSimulatorSeconds)
{
  ExecutorHarness h(
    sequence({kBegin, kSleep}),
    {{"use_sim_time", true}, {"adapter_silence_s", 3.0}, {"recovery_timeout_s", 4.0}});
  SimClock clock;
  clock.set(100.0);
  h.adapter->flyWhenBegun();
  auto handle = h.sendGoal();
  ASSERT_TRUE(eventually([&] { return !h.adapter->begun().empty(); }));
  clock.set(100.1);
  ASSERT_TRUE(h.waitForStateUpdates(1, 1s));
  h.adapter->fallSilent();
  clock.set(103.2);
  ASSERT_TRUE(h.waitForState("recovering", 1s));
  clock.set(107.3);
  ASSERT_TRUE(h.finish(handle, 1s));
  EXPECT_TRUE(h.endedAs("recovery_unconfirmed"));
}

TEST(MissionExecutorLifecycleTest, MissionEndsWhileTheSimulatorStandsStill)
{
  for (const bool silent : {false, true}) {
    SCOPED_TRACE(silent ? "the adapter died" : "the adapter gave up control");
    ExecutorHarness h(
      sequence({kBegin, kSleep}),
      {{"use_sim_time", true}, {"adapter_silence_s", 0.8}, {"recovery_timeout_s", 1.0}});
    SimClock clock;
    clock.set(100.0);
    h.adapter->flyWhenBegun();
    auto handle = h.sendGoal();
    ASSERT_TRUE(eventually([&] { return !h.adapter->begun().empty(); }));
    clock.set(100.1);  // from here on it stands
    ASSERT_TRUE(h.waitForStateUpdates(1, 1s));
    EXPECT_FALSE(h.waitForState("recovering", 300ms));
    if (silent) {
      h.adapter->fallSilent();
    } else {
      h.adapter->endWith(Code::PX4_DATA_LOST, "the flight clock has stopped");
      h.adapter->change([](VehicleState & s) {
        s.phase = s.PHASE_HANDED_OVER;
        s.mission_ending = true;
        s.detail = "the flight clock has stopped";
      });
    }
    EXPECT_TRUE(h.waitForState("recovering", 2s));
    // Nobody can confirm a landing now. It must say so, and not wait for ever.
    const auto result = h.finish(handle, 4s);
    ASSERT_TRUE(result);
    EXPECT_EQ(result->code, ResultCode::ABORTED);
    EXPECT_TRUE(h.endedAs("recovery_unconfirmed"));
  }
}

TEST(MissionExecutorLifecycleTest, NoTickAfterAStopWhileTheSimulatorStandsStill)
{
  ExecutorHarness h(sequence({kBegin, kSleep}), {{"use_sim_time", true}});
  SimClock clock;
  clock.set(100.0);
  h.adapter->flyWhenBegun();
  auto handle = h.sendGoal();
  ASSERT_TRUE(eventually([&] { return !h.adapter->begun().empty(); }));
  h.server->shutdown();
  EXPECT_TRUE(h.server->stopped_after_tick);
  const auto result = h.finish(handle);
  ASSERT_TRUE(result);
  EXPECT_EQ(result->code, ResultCode::ABORTED);
  EXPECT_TRUE(has(h.lastDetail(), "the mission program was stopped")) << h.lastDetail();
}

TEST(MissionExecutorLifecycleTest, MissionTimeoutFollowsTheSimulatorClock)
{
  ExecutorHarness h(kSleep, {{"mission_timeout_s", 0.5}, {"use_sim_time", true}});
  SimClock clock;
  clock.set(100.0);
  auto handle = h.sendGoal();
  ASSERT_NE(handle, nullptr);
  EXPECT_FALSE(h.finish(handle, 1s));
  clock.set(100.6);
  const auto result = h.finish(handle, 3s);
  ASSERT_TRUE(result);
  EXPECT_EQ(result->code, ResultCode::ABORTED);
  EXPECT_TRUE(h.endedAs("failed"));
}

TEST(MissionExecutorLifecycleTest, MissionTimeoutKeepsItsTimeWhenTheClockGoesBack)
{
  ExecutorHarness h(
    R"(<Wait seconds="60"/>)", {{"mission_timeout_s", 1.0}, {"use_sim_time", true}});
  SimClock clock;
  clock.set(100.0);
  auto handle = h.sendGoal();
  ASSERT_NE(handle, nullptr);
  clock.set(100.6);
  clock.set(1.0);
  EXPECT_FALSE(h.finish(handle, 200ms));
  clock.set(1.6);
  const auto result = h.finish(handle, 3s);
  ASSERT_TRUE(result);
  EXPECT_EQ(result->code, ResultCode::ABORTED);
}

TEST(MissionExecutorLifecycleTest, MissionTimeoutThatIsNotANumberIsOver)
{
  ExecutorHarness h(
    sequence({kBegin, kSleep}), {{"mission_timeout_s", std::numeric_limits<double>::quiet_NaN()}});
  const auto result = h.finish(h.sendGoal(), 3s);
  ASSERT_TRUE(result);
  EXPECT_EQ(result->code, ResultCode::ABORTED);
  EXPECT_TRUE(has(result->result->return_message, "mission timeout"));
}

TEST(MissionExecutorLifecycleTest, MissionTimeoutStartsNoFurtherMotion)
{
  ExecutorHarness h(
    sequence({R"(<Wait seconds="2"/>)", kTakeoff}),
    {{"mission_timeout_s", 1.0}, {"use_sim_time", true}});
  StandInServer<Takeoff> takeoff("flight/takeoff", true, true);
  SimClock clock;
  clock.set(100.0);
  auto handle = h.sendGoal();
  ASSERT_NE(handle, nullptr);
  EXPECT_FALSE(h.finish(handle, 300ms));
  // One step past the end of the wait and of the mission.
  clock.set(103.0);
  const auto result = h.finish(handle, 3s);
  ASSERT_TRUE(result);
  EXPECT_EQ(result->code, ResultCode::ABORTED);
  EXPECT_FALSE(takeoff.waitForGoals(1, 500ms));
}

// The mission Patrol, loaded from the package "team".
const std::vector<rclcpp::Parameter> kPatrol = {
  {"mission", "Patrol"}, {"mission_packages", std::vector<std::string>{"team"}}};

TEST(MissionPackagesTest, MissionRunsASubtreeAndANodeOfAnotherPackage)
{
  Workspace workspace;
  workspace.plugin("places", PLACE_PLUGIN);
  workspace.tree("places", "search.xml", R"(
    <root BTCPP_format="4">
      <BehaviorTree ID="Search"><FindPlace height="{height}" place="{found}"/></BehaviorTree>
    </root>)");
  workspace.tree("team", "patrol.xml", R"(
    <root BTCPP_format="4">
      <BehaviorTree ID="Patrol">
        <Sequence>
          <SubTree ID="Search" height="{search_m}" found="{place}"/>
          <IsPlace place="{place}" expected="103"/>
        </Sequence>
      </BehaviorTree>
    </root>)");
  ExecutorHarness harness(
    "", {{"mission", "Patrol"},
         {"mission_packages", std::vector<std::string>{"team", "places"}},
         {"mission_double_keys", std::vector<std::string>{"search_m"}},
         {"mission_double_values", std::vector<double>{3.0}}});
  // The changed parameter makes the server drop and register its trees again.
  for (const int timeout_ms : {1000, 2000}) {
    harness.executor_node->set_parameter({"ros_plugins_timeout", timeout_ms});
    const auto result = harness.finish(harness.sendGoal("Patrol"));
    ASSERT_TRUE(result);
    EXPECT_EQ(result->code, ResultCode::SUCCEEDED);
  }
}

TEST(MissionPackagesTest, FileThatChangesAfterTheCheckIsNotRead)
{
  const auto patrol = [](const std::string & node) {
    return R"(<root BTCPP_format="4"><BehaviorTree ID="Patrol"><)" + node +
           "/></BehaviorTree></root>";
  };
  Workspace workspace;
  workspace.tree("team", "patrol.xml", patrol("AlwaysSuccess"));
  ExecutorHarness harness("", kPatrol);
  workspace.tree("team", "patrol.xml", patrol("AlwaysFailure"));
  // The changed parameter makes the server drop and register its trees again.
  harness.executor_node->set_parameter({"ros_plugins_timeout", 1000});
  const auto result = harness.finish(harness.sendGoal("Patrol"));
  ASSERT_TRUE(result);
  EXPECT_EQ(result->code, ResultCode::SUCCEEDED);
}

TEST(MissionPackagesTest, UncheckedDirectoriesAreRefused)
{
  for (const std::string name : {"plugins", "behavior_trees"}) {
    rclcpp::NodeOptions options;
    options.parameter_overrides({{name, std::vector<std::string>{"team/trees"}}});
    MissionExecutor server(std::make_shared<rclcpp::Node>("mission_executor", options));
    try {
      server.loadMission();
      ADD_FAILURE() << name << " was accepted";
    } catch (const mission_executor::MissionError & error) {
      EXPECT_EQ(
        std::string(error.what()),
        "parameter " + name + " is not used: list packages in mission_packages");
    }
  }
}

TEST(MissionPackagesTest, UncheckedDirectoriesAreRefusedLater)
{
  Workspace workspace;
  workspace.tree(
    "team", "patrol.xml",
    R"(<root BTCPP_format="4"><BehaviorTree ID="Patrol"><AlwaysSuccess/></BehaviorTree></root>)");
  ExecutorHarness harness("", kPatrol);
  for (const std::string name : {"plugins", "behavior_trees"}) {
    const std::vector<std::string> directories{"team/trees"};
    EXPECT_FALSE(harness.executor_node->set_parameter({name, directories}).successful);
  }
}

TEST(FlightPluginTest, HaltWhileGoalRejectionIsPending)
{
  auto server_node = std::make_shared<rclcpp::Node>("rejecting_flight");
  bool rejected = false;
  auto server = rclcpp_action::create_server<Land>(
    server_node, "/mock/rejected_land",
    [&](const auto &, auto) {
      rejected = true;
      return rclcpp_action::GoalResponse::REJECT;
    },
    [](auto) { return rclcpp_action::CancelResponse::REJECT; },
    [](auto) { ADD_FAILURE() << "rejected goal was accepted"; });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(server_node);
  auto client = std::make_shared<rclcpp::Node>("rejected_land_client");
  BT::RosNodeParams params(client);
  params.wait_for_server_timeout = 5s;
  params.server_timeout = 2s;
  BT::BehaviorTreeFactory factory;
  RegisterRosNode(factory, FLIGHT_PLUGIN, params);
  auto board = BT::Blackboard::create();
  mission_executor::FlightMission::share(
    std::make_shared<mission_executor::FlightMission>("test"), *board);
  auto tree = factory.createTreeFromText(
    R"(
    <root BTCPP_format="4">
      <BehaviorTree ID="TestRejection">
        <Land action_name="/mock/rejected_land"/>
      </BehaviorTree>
    </root>)",
    board);
  ASSERT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  const auto deadline = std::chrono::steady_clock::now() + 3s;
  while (!rejected && std::chrono::steady_clock::now() < deadline) {
    executor.spin_once(10ms);
  }
  ASSERT_TRUE(rejected);
  // No second tick. halt() itself must take the pending null goal response.
  tree.haltTree();
  EXPECT_EQ(tree.rootNode()->status(), BT::NodeStatus::IDLE);
}

TEST(FlightPluginTest, ReusedLandNodeIgnoresLateCancelledResult)
{
  using Handle = rclcpp_action::ServerGoalHandle<Land>;
  auto server_node = std::make_shared<rclcpp::Node>("mock_flight");
  std::vector<std::shared_ptr<Handle>> goals;
  auto server = rclcpp_action::create_server<Land>(
    server_node, "/mock/land",
    [](const auto &, auto) { return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE; },
    [](auto) { return rclcpp_action::CancelResponse::ACCEPT; },
    [&](std::shared_ptr<Handle> goal) { goals.push_back(goal); });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(server_node);
  auto spin_until = [&](auto ready) {
    const auto deadline = std::chrono::steady_clock::now() + 3s;
    while (!ready()) {
      if (std::chrono::steady_clock::now() >= deadline) {
        return false;
      }
      executor.spin_once(10ms);
    }
    return true;
  };

  auto client = std::make_shared<rclcpp::Node>("land_client");
  executor.add_node(client);  // The node gets its answers in callbacks, not in its tick.
  BT::RosNodeParams params(client);
  params.wait_for_server_timeout = 5s;
  params.server_timeout = 500ms;
  BT::BehaviorTreeFactory factory;
  RegisterRosNode(factory, FLIGHT_PLUGIN, params);
  auto board = BT::Blackboard::create();
  mission_executor::FlightMission::share(
    std::make_shared<mission_executor::FlightMission>("test"), *board);
  auto tree = factory.createTreeFromText(
    R"(
    <root BTCPP_format="4">
      <BehaviorTree ID="TestLand">
        <Sequence>
          <Land action_name="/mock/land"/>
        </Sequence>
      </BehaviorTree>
    </root>)",
    board);
  ASSERT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  ASSERT_TRUE(spin_until([&] { return goals.size() == 1; }));

  // Acknowledge the cancel, but deliberately outlast the wrapper's result wait.
  auto halt = std::async(std::launch::async, [&] { tree.haltTree(); });
  ASSERT_TRUE(spin_until([&] { return goals.front()->is_canceling(); }));
  halt.get();
  ASSERT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  ASSERT_TRUE(spin_until([&] { return goals.size() == 2; }));
  ASSERT_NE(goals[0]->get_goal_id(), goals[1]->get_goal_id());
  goals[0]->canceled(std::make_shared<Land::Result>(ending<Land>(Code::CANCELLED)));
  // Service both result requests while the new goal is still pending.
  for (int i = 0; i < 10; ++i) {
    executor.spin_once(10ms);
    ASSERT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  }
  auto result = std::make_shared<Land::Result>();
  goals[1]->succeed(result);
  BT::NodeStatus status;
  ASSERT_TRUE(spin_until([&] {
    status = tree.tickExactlyOnce();
    return status != BT::NodeStatus::RUNNING;
  }));
  EXPECT_EQ(status, BT::NodeStatus::SUCCESS);
}

// Source files of the log statements that ran, to tell which library's code was executed.
static std::vector<std::string> logged_files;

static void recordLogFile(
  const rcutils_log_location_t * location, int, const char *, rcutils_time_point_value_t,
  const char *, va_list *)
{
  if (location) {
    logged_files.emplace_back(location->file_name);
  }
}

TEST(FlightPluginTest, PluginsWithTheSameClassNameRunTheirOwnCode)
{
  auto node = std::make_shared<rclcpp::Node>("plugin_copies");
  BT::RosNodeParams params(node);
  const auto previous_handler = rcutils_logging_get_output_handler();
  for (const std::string copy : {"a", "b"}) {
    BT::BehaviorTreeFactory factory;
    RegisterRosNode(factory, copy == "a" ? EXAMPLE_COPY_a : EXAMPLE_COPY_b, params);
    auto tree = factory.createTreeFromText(R"(
      <root BTCPP_format="4">
        <BehaviorTree ID="TestCopy">
          <ReportExecution label="copy"/>
        </BehaviorTree>
      </root>)");
    logged_files.clear();
    rcutils_logging_set_output_handler(recordLogFile);
    const auto status = tree.tickExactlyOnce();
    rcutils_logging_set_output_handler(previous_handler);
    EXPECT_EQ(status, BT::NodeStatus::SUCCESS);
    ASSERT_EQ(logged_files.size(), 1u);
    EXPECT_NE(logged_files.front().find("example_copy_" + copy + ".cpp"), std::string::npos)
      << "copy " << copy << " ran the code in " << logged_files.front();
  }
}

int main(int argc, char ** argv)
{
  setenv("ROS_DOMAIN_ID", "173", 1);
  rclcpp::init(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  const int rc = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return rc;
}
