#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdarg>
#include <cstdlib>
#include <functional>
#include <future>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <behaviortree_cpp/action_node.h>
#include <behaviortree_ros2/plugins.hpp>
#include <boost/uuid/string_generator.hpp>
#include <flight_interfaces/action/land.hpp>
#include <flight_interfaces/action/takeoff.hpp>
#include <btcpp_ros2_interfaces/action/execute_tree.hpp>
#include <btcpp_ros2_interfaces/srv/get_trees.hpp>
#include <flight_interfaces/msg/flight_state.hpp>
#include <flight_interfaces/msg/mission_state.hpp>
#include <flight_interfaces/srv/begin_execution.hpp>
#include <flight_interfaces/srv/finish_execution.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/wait_for_message.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rcutils/logging.h>

#include "mission_executor/mission_executor.hpp"
#include "mission_executor/ros_nodes.hpp"
#include "test_support.hpp"

using namespace std::chrono_literals;
using ExecuteTree = btcpp_ros2_interfaces::action::ExecuteTree;
using FlightState = flight_interfaces::msg::FlightState;
using MissionState = flight_interfaces::msg::MissionState;
using FinishExecution = flight_interfaces::srv::FinishExecution;

struct CapturedBoard
{
  std::string execution_id;
  double custom_gain{0.0};
  std::string custom_label;
  bool use_filter{false};
  bool captured{false};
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
      BT::InputPort<std::string>("execution_id"),
      BT::InputPort<double>("custom_gain"),
      BT::InputPort<std::string>("custom_label"),
      BT::InputPort<bool>("use_filter"),
    };
  }

  BT::NodeStatus tick() override
  {
    auto id = getInput<std::string>("execution_id");
    auto gain = getInput<double>("custom_gain");
    auto label = getInput<std::string>("custom_label");
    auto flag = getInput<bool>("use_filter");
    if (!id || !gain || !label || !flag) {
      return BT::NodeStatus::FAILURE;
    }
    capture_->execution_id = *id;
    capture_->custom_gain = *gain;
    capture_->custom_label = *label;
    capture_->use_filter = *flag;
    capture_->captured = true;
    return BT::NodeStatus::SUCCESS;
  }

private:
  std::shared_ptr<CapturedBoard> capture_;
};

// A plugin with a mistake: onResult() must decide between SUCCESS and FAILURE.
class UndecidedTakeoff : public mission_executor::ActionNode<flight_interfaces::action::Takeoff>
{
public:
  using ActionNode::ActionNode;
  bool setGoal(Goal &) override { return true; }
  BT::NodeStatus onResult(const Result &) override { return BT::NodeStatus::RUNNING; }
};

class TestableMissionExecutor : public MissionExecutor
{
public:
  TestableMissionExecutor(
    const rclcpp::Node::SharedPtr & node, std::string tree_xml,
    std::shared_ptr<CapturedBoard> capture = nullptr)
  : MissionExecutor(node), tree_xml_(std::move(tree_xml)), capture_(std::move(capture))
  {
  }

  void setOnGoalEntered(std::function<void()> cb)
  {
    std::lock_guard<std::mutex> lock(cb_mu_);
    on_goal_entered_ = std::move(cb);
  }

  using MissionExecutor::stateUpdateCount;

protected:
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
    if (capture_) {
      auto cap = capture_;
      factory.registerBuilder<InspectBoardNode>(
        "InspectBoard", [cap](const std::string & name, const BT::NodeConfig & cfg) {
          return std::make_unique<InspectBoardNode>(name, cfg, cap);
        });
    }
    BT::RosNodeParams params(node());
    params.wait_for_server_timeout = 5s;
    const auto uses = [this](const std::string & text) {
      return tree_xml_.find(text) != std::string::npos;
    };
    if (uses("<BeginExecution") || uses("<Takeoff")) {
      RegisterRosNode(factory, FLIGHT_PLUGIN, params);
    }
    if (uses("<Wait")) {
      RegisterRosNode(factory, MISSION_PLUGIN, params);
    }
    if (uses("<UndecidedTakeoff")) {
      factory.registerNodeType<UndecidedTakeoff>("UndecidedTakeoff", params);
    }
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
  rclcpp::Node::SharedPtr executor_node;
  std::shared_ptr<TestableMissionExecutor> server;
  rclcpp::Node::SharedPtr harness_node;
  rclcpp::Publisher<FlightState>::SharedPtr state_pub;
  rclcpp::Service<FinishExecution>::SharedPtr finish_srv;
  rclcpp::Subscription<MissionState>::SharedPtr mission_sub;
  rclcpp_action::Client<ExecuteTree>::SharedPtr action_client;
  rclcpp::Client<btcpp_ros2_interfaces::srv::GetTrees>::SharedPtr get_trees_client;
  std::unique_ptr<rclcpp::executors::MultiThreadedExecutor> ros_exec;
  std::thread spin_thread;

  std::mutex state_mu;
  FlightState mock_state;
  std::mutex obs_mu;
  std::vector<MissionState> observed_states;
  std::atomic<int> finish_calls{0};
  std::string last_finish_id;
  bool last_finish_success{false};

  using FinishHandler = std::function<void(
    int call_index, const std::shared_ptr<FinishExecution::Request> & req,
    const std::shared_ptr<FinishExecution::Response> & res, FlightState & state_ref,
    std::mutex & state_mu_ref)>;

  // Without a tree it loads the mission from the packages in the parameters.
  ExecutorHarness(
    const std::vector<rclcpp::Parameter> & executor_params, const std::string & tree_xml,
    FinishHandler handler, std::shared_ptr<CapturedBoard> capture = nullptr,
    bool publish_initial_ready = true)
  {
    rclcpp::NodeOptions exec_opts;
    exec_opts.parameter_overrides(executor_params);
    executor_node = std::make_shared<rclcpp::Node>("mission_executor", exec_opts);
    server = std::make_shared<TestableMissionExecutor>(executor_node, tree_xml, std::move(capture));
    if (tree_xml.empty()) {
      server->loadMission();
    }

    harness_node = std::make_shared<rclcpp::Node>("test_harness");
    mock_state.ready = true;
    mock_state.safe = true;
    mock_state.landed = true;
    mock_state.armed = false;
    mock_state.recovering = false;
    mock_state.fault = false;

    state_pub = harness_node->create_publisher<FlightState>("/flight/state", 10);
    mission_sub = harness_node->create_subscription<MissionState>(
      "/mission/state", rclcpp::QoS(20).transient_local(), [this](MissionState::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(obs_mu);
        observed_states.push_back(*msg);
      });
    finish_srv = harness_node->create_service<FinishExecution>(
      "/flight/finish_execution", [this, handler = std::move(handler)](
                                    const std::shared_ptr<FinishExecution::Request> req,
                                    std::shared_ptr<FinishExecution::Response> res) {
        const int idx = ++finish_calls;
        last_finish_id = req->execution_id;
        last_finish_success = req->success;
        handler(idx, req, res, mock_state, state_mu);
      });
    action_client = rclcpp_action::create_client<ExecuteTree>(harness_node, "/mission/execute");
    get_trees_client =
      harness_node->create_client<btcpp_ros2_interfaces::srv::GetTrees>("get_loaded_trees");

    ros_exec =
      std::make_unique<rclcpp::executors::MultiThreadedExecutor>(rclcpp::ExecutorOptions(), 4);
    ros_exec->add_node(executor_node);
    ros_exec->add_node(harness_node);
    spin_thread = std::thread([this] { ros_exec->spin(); });

    waitForReady(publish_initial_ready);
  }

  ~ExecutorHarness()
  {
    if (server) {
      server->shutdown();
    }
    if (ros_exec) {
      ros_exec->cancel();
    }
    if (spin_thread.joinable()) {
      spin_thread.join();
    }
    server.reset();
  }

  void publishCurrentState()
  {
    FlightState msg;
    {
      std::lock_guard<std::mutex> lock(state_mu);
      msg = mock_state;
    }
    msg.header.stamp = harness_node->now();
    state_pub->publish(msg);
  }

  bool waitForStateSubscriber(std::chrono::milliseconds timeout)
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      if (state_pub->get_subscription_count() >= 1) {
        return true;
      }
      std::this_thread::sleep_for(5ms);
    }
    return false;
  }

  bool waitForStateUpdates(uint64_t expected, std::chrono::milliseconds timeout)
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      if (server->stateUpdateCount() >= expected) {
        return true;
      }
      std::this_thread::sleep_for(5ms);
    }
    return false;
  }

  void waitForReady(bool publish_initial_ready = true)
  {
    ASSERT_TRUE(action_client->wait_for_action_server(5s));
    ASSERT_TRUE(get_trees_client->wait_for_service(5s));
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    bool loaded = false;
    while (std::chrono::steady_clock::now() < deadline && !loaded) {
      auto fut = get_trees_client->async_send_request(
        std::make_shared<btcpp_ros2_interfaces::srv::GetTrees::Request>());
      if (fut.wait_for(500ms) == std::future_status::ready) {
        if (!fut.get()->tree_ids.empty()) {
          loaded = true;
          break;
        }
      }
      std::this_thread::sleep_for(20ms);
    }
    ASSERT_TRUE(loaded);
    if (publish_initial_ready) {
      publishCurrentState();
      std::this_thread::sleep_for(50ms);
    }
  }

  std::shared_ptr<rclcpp_action::ClientGoalHandle<ExecuteTree>> sendGoal(const std::string & tree)
  {
    ExecuteTree::Goal goal;
    goal.target_tree = tree;
    auto goal_future = action_client->async_send_goal(goal);
    if (goal_future.wait_for(5s) != std::future_status::ready) {
      return nullptr;
    }
    return goal_future.get();
  }

  std::vector<std::string> stateNames()
  {
    std::lock_guard<std::mutex> lock(obs_mu);
    std::vector<std::string> names;
    names.reserve(observed_states.size());
    for (const auto & s : observed_states) {
      names.push_back(s.state);
    }
    return names;
  }

  bool waitForState(const std::string & expected, std::chrono::milliseconds timeout)
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      {
        std::lock_guard<std::mutex> lock(obs_mu);
        for (const auto & s : observed_states) {
          if (s.state == expected) {
            return true;
          }
        }
      }
      std::this_thread::sleep_for(20ms);
    }
    return false;
  }
};

static std::vector<rclcpp::Parameter> baseParams(
  const std::string & mission, double timeout_s = 10.0, double recovery_s = 5.0)
{
  return {
    rclcpp::Parameter("action_name", "/mission/execute"),
    rclcpp::Parameter("tick_frequency", 20),
    rclcpp::Parameter("mission", mission),
    rclcpp::Parameter("mission_timeout_s", timeout_s),
    rclcpp::Parameter("recovery_timeout_s", recovery_s),
  };
}

TEST(MissionExecutorLifecycleTest, DefaultReadyWaitExceedsFastDdsDiscoveryInterval)
{
  auto node = std::make_shared<rclcpp::Node>("default_ready_wait");
  MissionExecutor server(node);
  const double ready_wait_s = node->get_parameter("ready_wait_s").as_double();
  EXPECT_DOUBLE_EQ(ready_wait_s, 4.5);
  EXPECT_GE(ready_wait_s, 4.0);
  EXPECT_LE(ready_wait_s, MissionExecutor::kMaxReadyWaitS);
}

TEST(
  MissionExecutorLifecycleTest,
  PublishesReadyMissionStateOnceTreesLoadedAndFlightReadyAndPreservesTerminalState)
{
  ExecutorHarness h(
    baseParams("TestMission"),
    R"(<root BTCPP_format="4"><BehaviorTree ID="TestMission"><AlwaysSuccess/></BehaviorTree></root>)",
    [](int, const auto &, auto & res, FlightState &, std::mutex &) {
      res->accepted = true;
      res->safe = true;
      res->status = FinishExecution::Response::STATUS_RELEASED;
    },
    nullptr, false);

  ASSERT_TRUE(h.waitForStateSubscriber(5s));
  EXPECT_FALSE(h.waitForState("ready", 100ms));
  h.state_pub->publish(FlightState{});
  ASSERT_TRUE(h.waitForStateUpdates(1, 3s));
  EXPECT_FALSE(h.waitForState("ready", 100ms));

  h.publishCurrentState();
  ASSERT_TRUE(h.waitForState("ready", 5s));
  auto observer = std::make_shared<rclcpp::Node>("late_observer");
  MissionState retained;
  const auto qos = rclcpp::QoS(1).transient_local();
  ASSERT_TRUE(rclcpp::wait_for_message(retained, observer, "/mission/state", 5s, qos));
  EXPECT_EQ(retained.state, "ready");
  EXPECT_EQ(retained.mission, "TestMission");
  EXPECT_TRUE(retained.execution_id.empty());

  for (int run = 0; run < 2; ++run) {
    const auto updates = h.server->stateUpdateCount();
    h.publishCurrentState();
    h.publishCurrentState();
    ASSERT_TRUE(h.waitForStateUpdates(updates + 2, 3s));
    const auto names = h.stateNames();
    ASSERT_FALSE(names.empty());
    EXPECT_EQ(std::count(names.begin(), names.end(), "ready"), 1);
    if (run == 1) {
      EXPECT_EQ(names.back(), "succeeded");
      ASSERT_TRUE(rclcpp::wait_for_message(retained, observer, "/mission/state", 5s, qos));
      EXPECT_EQ(retained.state, "succeeded");
    }

    auto handle = h.sendGoal("TestMission");
    ASSERT_NE(handle, nullptr);
    auto result = h.action_client->async_get_result(handle);
    ASSERT_EQ(result.wait_for(5s), std::future_status::ready);
    EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::SUCCEEDED);
    ASSERT_TRUE(h.waitForState("succeeded", 3s));
  }
  EXPECT_EQ(h.finish_calls.load(), 2);
}

TEST(MissionExecutorLifecycleTest, RejectsUnregisteredMissionWithoutWaitingForFlight)
{
  ExecutorHarness h(
    baseParams("TestMission"),
    R"(<root BTCPP_format="4"><BehaviorTree ID="Other"><AlwaysSuccess/></BehaviorTree></root>)",
    [](int, const auto &, auto &, FlightState &, std::mutex &) {}, nullptr, false);

  const auto start = std::chrono::steady_clock::now();
  EXPECT_EQ(h.sendGoal("TestMission"), nullptr);
  EXPECT_LT(std::chrono::steady_clock::now() - start, 1s);
  ASSERT_TRUE(h.waitForStateSubscriber(5s));
  h.publishCurrentState();
  ASSERT_TRUE(h.waitForStateUpdates(1, 3s));
  EXPECT_FALSE(h.waitForState("ready", 100ms));
  EXPECT_EQ(h.sendGoal("TestMission"), nullptr);
}

TEST(MissionExecutorLifecycleTest, SuccessReleasesOwnershipOnce)
{
  const std::string xml = R"(
    <root BTCPP_format="4">
      <BehaviorTree ID="TestMission"><AlwaysSuccess/></BehaviorTree>
    </root>)";
  ExecutorHarness h(
    baseParams("TestMission"), xml,
    [](int, const auto & req, auto & res, FlightState & st, std::mutex & mu) {
      res->accepted = true;
      res->safe = true;
      res->status = FinishExecution::Response::STATUS_RELEASED;
      res->message = "landed and disarmed; execution released";
      std::lock_guard<std::mutex> lock(mu);
      st.last_released_execution_id = req->execution_id;
      st.execution_id.clear();
    });

  auto handle = h.sendGoal("TestMission");
  ASSERT_NE(handle, nullptr);
  auto res_fut = h.action_client->async_get_result(handle);
  ASSERT_EQ(res_fut.wait_for(5s), std::future_status::ready);
  auto wrapped = res_fut.get();
  EXPECT_EQ(wrapped.code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_EQ(h.finish_calls.load(), 1);
  EXPECT_EQ(wrapped.result->return_message, h.last_finish_id + " landed and disarmed confirmed");
  EXPECT_TRUE(h.waitForState("succeeded", 1s));
  const auto names = h.stateNames();
  EXPECT_EQ(names.back(), "succeeded");
}

TEST(MissionExecutorLifecycleTest, InvalidatedSuccessReleasesSafelyButFailsMission)
{
  ExecutorHarness h(
    baseParams("TestMission"),
    R"(<root BTCPP_format="4"><BehaviorTree ID="TestMission"><AlwaysSuccess/></BehaviorTree></root>)",
    [](int, const auto &, auto & res, FlightState &, std::mutex &) {
      res->accepted = false;
      res->safe = true;
      res->status = FinishExecution::Response::STATUS_RELEASED;
      res->message = "execution invalidated";
    });
  auto handle = h.sendGoal("TestMission");
  ASSERT_NE(handle, nullptr);
  auto result = h.action_client->async_get_result(handle);
  ASSERT_EQ(result.wait_for(5s), std::future_status::ready);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_TRUE(h.waitForState("failed", 1s));
  EXPECT_EQ(h.finish_calls.load(), 1);
}

TEST(MissionExecutorLifecycleTest, SuccessWithUnsafeFinishAbortsAndRecoversAsFailed)
{
  const std::string xml = R"(
    <root BTCPP_format="4">
      <BehaviorTree ID="TestMission"><AlwaysSuccess/></BehaviorTree>
    </root>)";
  ExecutorHarness h(
    baseParams("TestMission", 10.0, 4.0), xml,
    [](int, const auto & req, auto & res, FlightState & st, std::mutex & mu) {
      std::lock_guard<std::mutex> lock(mu);
      st.safe = false;
      st.ready = false;
      st.landed = false;
      st.armed = true;
      st.recovering = true;
      st.execution_id = req->execution_id;
      res->accepted = true;
      res->safe = false;
      res->status = FinishExecution::Response::STATUS_RECOVERING;
      res->message = "mission finished before safe landing";
    });

  ScopedThread recovery_publisher(std::thread([&h] {
    if (!h.waitForState("recovering", 3s)) {
      return;
    }
    std::this_thread::sleep_for(120ms);
    {
      std::lock_guard<std::mutex> lock(h.state_mu);
      h.mock_state.safe = true;
      h.mock_state.landed = true;
      h.mock_state.armed = false;
      h.mock_state.recovering = false;
      h.mock_state.fault = false;
      h.mock_state.last_released_execution_id = h.mock_state.execution_id;
      h.mock_state.execution_id.clear();
    }
    h.publishCurrentState();
  }));

  auto handle = h.sendGoal("TestMission");
  ASSERT_NE(handle, nullptr);
  auto res_fut = h.action_client->async_get_result(handle);
  ASSERT_EQ(res_fut.wait_for(5s), std::future_status::ready);
  auto wrapped = res_fut.get();
  recovery_publisher.t.join();

  EXPECT_EQ(wrapped.code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_TRUE(h.waitForState("failed", 1s));
  const auto names = h.stateNames();
  EXPECT_EQ(names.back(), "failed");
  EXPECT_EQ(std::count(names.begin(), names.end(), "cancelled"), 0);
  EXPECT_EQ(std::count(names.begin(), names.end(), "succeeded"), 0);
}

TEST(MissionExecutorLifecycleTest, RejectedFinishIsNeverTreatedAsConfirmed)
{
  const std::string xml = R"(
    <root BTCPP_format="4">
      <BehaviorTree ID="TestMission"><AlwaysFailure/></BehaviorTree>
    </root>)";
  ExecutorHarness h(
    baseParams("TestMission", 10.0, 5.0), xml,
    [](int, const auto &, auto & res, FlightState &, std::mutex &) {
      res->accepted = false;
      res->safe = false;
      res->status = FinishExecution::Response::STATUS_REJECTED;
      res->message = "execution ownership mismatch";
    });

  const auto start = std::chrono::steady_clock::now();
  auto handle = h.sendGoal("TestMission");
  ASSERT_NE(handle, nullptr);
  auto res_fut = h.action_client->async_get_result(handle);
  ASSERT_EQ(res_fut.wait_for(3s), std::future_status::ready);
  auto wrapped = res_fut.get();
  const auto elapsed = std::chrono::steady_clock::now() - start;

  EXPECT_LT(elapsed, 2500ms);
  EXPECT_EQ(wrapped.code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_TRUE(h.waitForState("recovery_unconfirmed", 1s));
  EXPECT_EQ(h.stateNames().back(), "recovery_unconfirmed");
}

TEST(MissionExecutorLifecycleTest, TimeoutForcedAbortPublishesFailedNotCancelled)
{
  const std::string xml = R"(
    <root BTCPP_format="4">
      <BehaviorTree ID="TestMission"><Sleep msec="5000"/></BehaviorTree>
    </root>)";
  ExecutorHarness h(
    baseParams("TestMission", 0.25, 4.0), xml,
    [](int, const auto & req, auto & res, FlightState & st, std::mutex & mu) {
      res->accepted = true;
      res->safe = true;
      res->status = FinishExecution::Response::STATUS_RELEASED;
      res->message = "landed and disarmed; execution released";
      std::lock_guard<std::mutex> lock(mu);
      st.last_released_execution_id = req->execution_id;
      st.execution_id.clear();
    });

  auto handle = h.sendGoal("TestMission");
  ASSERT_NE(handle, nullptr);
  auto res_fut = h.action_client->async_get_result(handle);
  ASSERT_EQ(res_fut.wait_for(3s), std::future_status::ready);
  auto wrapped = res_fut.get();

  EXPECT_EQ(wrapped.code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_TRUE(h.waitForState("failed", 1s));
  const auto names = h.stateNames();
  EXPECT_EQ(names.back(), "failed");
  EXPECT_EQ(std::count(names.begin(), names.end(), "cancelled"), 0);
}

TEST(MissionExecutorLifecycleTest, ClientCancelPublishesCancelled)
{
  const std::string xml = R"(
    <root BTCPP_format="4">
      <BehaviorTree ID="TestMission"><Sleep msec="5000"/></BehaviorTree>
    </root>)";
  ExecutorHarness h(
    baseParams("TestMission", 10.0, 4.0), xml,
    [](int, const auto & req, auto & res, FlightState & st, std::mutex & mu) {
      res->accepted = true;
      res->safe = true;
      res->status = FinishExecution::Response::STATUS_RELEASED;
      res->message = "landed and disarmed; execution released";
      std::lock_guard<std::mutex> lock(mu);
      st.last_released_execution_id = req->execution_id;
      st.execution_id.clear();
    });

  auto handle = h.sendGoal("TestMission");
  ASSERT_NE(handle, nullptr);
  ASSERT_TRUE(h.waitForState("running", 2s));
  auto cancel_fut = h.action_client->async_cancel_goal(handle);
  ASSERT_EQ(cancel_fut.wait_for(2s), std::future_status::ready);
  auto res_fut = h.action_client->async_get_result(handle);
  ASSERT_EQ(res_fut.wait_for(3s), std::future_status::ready);
  auto wrapped = res_fut.get();

  EXPECT_EQ(wrapped.code, rclcpp_action::ResultCode::CANCELED);
  EXPECT_EQ(h.finish_calls.load(), 0);
  EXPECT_NE(
    wrapped.result->return_message.find("cancelled before BeginExecution; no reservation"),
    std::string::npos);
  EXPECT_TRUE(h.waitForState("cancelled", 1s));
  EXPECT_EQ(h.stateNames().back(), "cancelled");
}

TEST(
  MissionExecutorLifecycleTest,
  CustomDynamicParametersPopulateBlackboardWithoutClobberingExecutionId)
{
  const std::string xml = R"(
    <root BTCPP_format="4">
      <BehaviorTree ID="CustomMission">
        <InspectBoard execution_id="{execution_id}"
                      custom_gain="{custom_gain}"
                      custom_label="{custom_label}"
                      use_filter="{use_filter}"/>
      </BehaviorTree>
    </root>)";

  auto capture = std::make_shared<CapturedBoard>();
  auto params = baseParams("CustomMission");
  params.emplace_back("mission_double_keys", std::vector<std::string>{"custom_gain"});
  params.emplace_back("mission_double_values", std::vector<double>{2.5});
  params.emplace_back("mission_string_keys", std::vector<std::string>{"custom_label"});
  params.emplace_back("mission_string_values", std::vector<std::string>{"pad-check"});
  params.emplace_back("mission_bool_keys", std::vector<std::string>{"use_filter"});
  params.emplace_back("mission_bool_values", std::vector<bool>{true});

  ExecutorHarness h(
    params, xml,
    [](int, const auto & req, auto & res, FlightState & st, std::mutex & mu) {
      res->accepted = true;
      res->safe = true;
      res->status = FinishExecution::Response::STATUS_RELEASED;
      std::lock_guard<std::mutex> lock(mu);
      st.last_released_execution_id = req->execution_id;
      st.execution_id.clear();
    },
    capture);

  auto handle = h.sendGoal("CustomMission");
  ASSERT_NE(handle, nullptr);
  auto res_fut = h.action_client->async_get_result(handle);
  ASSERT_EQ(res_fut.wait_for(5s), std::future_status::ready);
  ASSERT_EQ(res_fut.get().code, rclcpp_action::ResultCode::SUCCEEDED);

  EXPECT_TRUE(capture->captured);
  ASSERT_EQ(capture->execution_id.rfind("run-", 0), 0u);
  const auto uuid = boost::uuids::string_generator()(capture->execution_id.substr(4));
  EXPECT_EQ(uuid.version(), boost::uuids::uuid::version_random_number_based);
  EXPECT_DOUBLE_EQ(capture->custom_gain, 2.5);
  EXPECT_EQ(capture->custom_label, "pad-check");
  EXPECT_TRUE(capture->use_filter);
}

TEST(MissionExecutorLifecycleTest, RejectsReservedExecutionIdAndMismatchedParameterLengths)
{
  rclcpp::NodeOptions reserved_opts;
  reserved_opts.parameter_overrides({
    rclcpp::Parameter("mission_string_keys", std::vector<std::string>{"execution_id"}),
    rclcpp::Parameter("mission_string_values", std::vector<std::string>{"forged"}),
  });
  auto reserved_node = std::make_shared<rclcpp::Node>("reserved_param_node", reserved_opts);
  EXPECT_THROW({ MissionExecutor exec(reserved_node); }, std::invalid_argument);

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

TEST(MissionExecutorLifecycleTest, AcceptsGoalWhenReadyStateArrivesShortlyAfterGoalRequest)
{
  const std::string xml = R"(
    <root BTCPP_format="4">
      <BehaviorTree ID="TestMission"><AlwaysSuccess/></BehaviorTree>
    </root>)";
  auto params = baseParams("TestMission");
  params.emplace_back("ready_wait_s", 2.0);
  ExecutorHarness h(
    params, xml,
    [](int, const auto & req, auto & res, FlightState & st, std::mutex & mu) {
      res->accepted = true;
      res->safe = true;
      res->status = FinishExecution::Response::STATUS_RELEASED;
      res->message = "landed and disarmed; execution released";
      std::lock_guard<std::mutex> lock(mu);
      st.last_released_execution_id = req->execution_id;
      st.execution_id.clear();
    },
    nullptr, false);

  ASSERT_TRUE(h.waitForStateSubscriber(3s));
  std::promise<void> entered;
  std::atomic<bool> signaled{false};
  h.server->setOnGoalEntered([&] {
    if (!signaled.exchange(true)) {
      entered.set_value();
    }
  });
  auto entered_fut = entered.get_future();
  ScopedThread delayed_ready(std::thread([&] {
    ASSERT_EQ(entered_fut.wait_for(3s), std::future_status::ready);
    std::this_thread::sleep_for(20ms);
    h.publishCurrentState();
  }));

  auto handle = h.sendGoal("TestMission");
  delayed_ready.t.join();
  ASSERT_NE(handle, nullptr);
  auto res_fut = h.action_client->async_get_result(handle);
  ASSERT_EQ(res_fut.wait_for(5s), std::future_status::ready);
  EXPECT_EQ(res_fut.get().code, rclcpp_action::ResultCode::SUCCEEDED);
  EXPECT_EQ(h.finish_calls.load(), 1);
}

TEST(MissionExecutorLifecycleTest, RejectsGoalImmediatelyWhenFlightStateIsBlocked)
{
  const std::string xml = R"(
    <root BTCPP_format="4">
      <BehaviorTree ID="TestMission"><AlwaysSuccess/></BehaviorTree>
    </root>)";
  auto params = baseParams("TestMission");
  params.emplace_back("ready_wait_s", 3.0);
  ExecutorHarness h(
    params, xml, [](int, const auto &, auto &, FlightState &, std::mutex &) {}, nullptr, false);

  ASSERT_TRUE(h.waitForStateSubscriber(3s));
  {
    std::lock_guard<std::mutex> lock(h.state_mu);
    h.mock_state.ready = false;
    h.mock_state.fault = true;
  }
  h.publishCurrentState();
  ASSERT_TRUE(h.waitForStateUpdates(1, 3s));

  const auto start = std::chrono::steady_clock::now();
  auto handle = h.sendGoal("TestMission");
  const auto elapsed = std::chrono::steady_clock::now() - start;
  EXPECT_EQ(handle, nullptr);
  EXPECT_LT(elapsed, 500ms);
}

TEST(MissionExecutorLifecycleTest, RejectsGoalWhenReadyStateNeverArrives)
{
  const std::string xml = R"(
    <root BTCPP_format="4">
      <BehaviorTree ID="TestMission"><AlwaysSuccess/></BehaviorTree>
    </root>)";
  {
    auto zero_params = baseParams("TestMission");
    zero_params.emplace_back("ready_wait_s", 0.0);
    ExecutorHarness h_zero(
      zero_params, xml, [](int, const auto &, auto &, FlightState &, std::mutex &) {}, nullptr,
      false);
    const auto start = std::chrono::steady_clock::now();
    auto handle = h_zero.sendGoal("TestMission");
    const auto elapsed = std::chrono::steady_clock::now() - start;
    EXPECT_EQ(handle, nullptr);
    EXPECT_LT(elapsed, 250ms);
  }
  auto params = baseParams("TestMission");
  params.emplace_back("ready_wait_s", 0.25);
  ExecutorHarness h(
    params, xml, [](int, const auto &, auto &, FlightState &, std::mutex &) {}, nullptr, false);

  const auto start = std::chrono::steady_clock::now();
  auto handle = h.sendGoal("TestMission");
  const auto elapsed = std::chrono::steady_clock::now() - start;
  EXPECT_EQ(handle, nullptr);
  EXPECT_GE(elapsed, 200ms);
  EXPECT_LT(elapsed, 1500ms);
}

TEST(MissionExecutorLifecycleTest, MaxReadyWaitAcceptsDelayedStateAndSupportsCancel)
{
  const std::string xml = R"(
    <root BTCPP_format="4">
      <BehaviorTree ID="TestMission"><Sleep msec="5000"/></BehaviorTree>
    </root>)";
  auto params = baseParams("TestMission", 10.0, 4.0);
  params.emplace_back("ready_wait_s", MissionExecutor::kMaxReadyWaitS);
  ExecutorHarness h(
    params, xml,
    [](int, const auto & req, auto & res, FlightState & st, std::mutex & mu) {
      res->accepted = true;
      res->safe = true;
      res->status = FinishExecution::Response::STATUS_RELEASED;
      res->message = "landed and disarmed; execution released";
      std::lock_guard<std::mutex> lock(mu);
      st.last_released_execution_id = req->execution_id;
      st.execution_id.clear();
    },
    nullptr, false);

  ASSERT_TRUE(h.waitForStateSubscriber(3s));
  std::promise<void> entered;
  std::atomic<bool> signaled{false};
  h.server->setOnGoalEntered([&] {
    if (!signaled.exchange(true)) {
      entered.set_value();
    }
  });
  auto entered_fut = entered.get_future();
  ScopedThread delayed_ready(std::thread([&] {
    ASSERT_EQ(entered_fut.wait_for(3s), std::future_status::ready);
    std::this_thread::sleep_for(20ms);
    h.publishCurrentState();
  }));

  auto handle = h.sendGoal("TestMission");
  delayed_ready.t.join();
  ASSERT_NE(handle, nullptr);
  ASSERT_TRUE(h.waitForState("running", 2s));
  auto cancel_fut = h.action_client->async_cancel_goal(handle);
  ASSERT_EQ(cancel_fut.wait_for(2s), std::future_status::ready);
  auto res_fut = h.action_client->async_get_result(handle);
  ASSERT_EQ(res_fut.wait_for(3s), std::future_status::ready);
  EXPECT_EQ(res_fut.get().code, rclcpp_action::ResultCode::CANCELED);
  EXPECT_TRUE(h.waitForState("cancelled", 1s));
}

TEST(MissionExecutorLifecycleTest, RecoveringExitsEarlyOnAdapterFault)
{
  const std::string xml = R"(
    <root BTCPP_format="4">
      <BehaviorTree ID="TestMission"><AlwaysSuccess/></BehaviorTree>
    </root>)";
  ExecutorHarness h(
    baseParams("TestMission", 10.0, 10.0), xml,
    [](int, const auto & req, auto & res, FlightState & st, std::mutex & mu) {
      std::lock_guard<std::mutex> lock(mu);
      st.safe = false;
      st.ready = false;
      st.landed = false;
      st.armed = true;
      st.recovering = true;
      st.execution_id = req->execution_id;
      res->accepted = true;
      res->safe = false;
      res->status = FinishExecution::Response::STATUS_RECOVERING;
      res->message = "mission finished before safe landing";
    });

  ScopedThread fault_publisher(std::thread([&h] {
    if (!h.waitForState("recovering", 3s)) {
      return;
    }
    std::this_thread::sleep_for(120ms);
    {
      std::lock_guard<std::mutex> lock(h.state_mu);
      h.mock_state.recovering = false;
      h.mock_state.fault = true;
      h.mock_state.detail = "recovery unconfirmed; reset or explicit readiness recovery required";
    }
    h.publishCurrentState();
  }));

  const auto start = std::chrono::steady_clock::now();
  auto handle = h.sendGoal("TestMission");
  ASSERT_NE(handle, nullptr);
  auto res_fut = h.action_client->async_get_result(handle);
  ASSERT_EQ(res_fut.wait_for(4s), std::future_status::ready);
  auto wrapped = res_fut.get();
  const auto elapsed = std::chrono::steady_clock::now() - start;
  fault_publisher.t.join();

  EXPECT_LT(elapsed, 2000ms);
  EXPECT_EQ(wrapped.code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_TRUE(h.waitForState("recovery_unconfirmed", 1s));
  EXPECT_EQ(h.finish_calls.load(), 1);
  EXPECT_EQ(h.stateNames().back(), "recovery_unconfirmed");
}

TEST(MissionExecutorLifecycleTest, ContradictorySafeFalseOnReleasedFailsClosed)
{
  const std::string xml = R"(
    <root BTCPP_format="4">
      <BehaviorTree ID="TestMission"><AlwaysSuccess/></BehaviorTree>
    </root>)";
  ExecutorHarness h(
    baseParams("TestMission", 10.0, 5.0), xml,
    [](int, const auto &, auto & res, FlightState &, std::mutex &) {
      res->accepted = true;
      res->safe = false;
      res->status = FinishExecution::Response::STATUS_RELEASED;
      res->message = "inconsistent safe=false";
    });

  auto handle = h.sendGoal("TestMission");
  ASSERT_NE(handle, nullptr);
  auto res_fut = h.action_client->async_get_result(handle);
  ASSERT_EQ(res_fut.wait_for(3s), std::future_status::ready);
  auto wrapped = res_fut.get();

  EXPECT_EQ(wrapped.code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_TRUE(h.waitForState("recovery_unconfirmed", 1s));
  EXPECT_EQ(h.stateNames().back(), "recovery_unconfirmed");
}

TEST(MissionExecutorLifecycleTest, ShutdownDuringRecoveryWakesWaitAndJoinsBeforeDestruction)
{
  const std::string xml = R"(
    <root BTCPP_format="4">
      <BehaviorTree ID="TestMission"><AlwaysSuccess/></BehaviorTree>
    </root>)";
  ExecutorHarness h(
    baseParams("TestMission", 10.0, 30.0), xml,
    [](int, const auto & req, auto & res, FlightState & st, std::mutex & mu) {
      std::lock_guard<std::mutex> lock(mu);
      st.safe = false;
      st.ready = false;
      st.landed = false;
      st.armed = true;
      st.recovering = true;
      st.execution_id = req->execution_id;
      res->accepted = true;
      res->safe = false;
      res->status = FinishExecution::Response::STATUS_RECOVERING;
      res->message = "mission finished before safe landing";
    });

  auto handle = h.sendGoal("TestMission");
  ASSERT_NE(handle, nullptr);
  ASSERT_TRUE(h.waitForState("recovering", 3s));
  const auto shutdown_start = std::chrono::steady_clock::now();
  h.server->shutdown();
  const auto shutdown_elapsed = std::chrono::steady_clock::now() - shutdown_start;
  auto res_fut = h.action_client->async_get_result(handle);
  ASSERT_EQ(res_fut.wait_for(3s), std::future_status::ready);
  EXPECT_EQ(res_fut.get().code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_LT(shutdown_elapsed, 2000ms);
  EXPECT_TRUE(h.waitForState("recovery_unconfirmed", 1s));
}

static void checkSurvivingAdapter(bool shutdown)
{
  using Begin = flight_interfaces::srv::BeginExecution;
  const std::string xml = R"(
    <root BTCPP_format="4">
      <BehaviorTree ID="TestMission">
        <Sequence>
          <BeginExecution service_name="/flight/begin_execution" execution_id="{execution_id}"/>
          <Sleep msec="5000"/>
        </Sequence>
      </BehaviorTree>
    </root>)";
  ExecutorHarness h(
    baseParams("TestMission"), xml,
    [](int, const auto & req, auto & res, FlightState & st, std::mutex & mu) {
      std::lock_guard<std::mutex> lock(mu);
      if (req->execution_id != st.execution_id || req->success) {
        return;
      }
      res->accepted = true;
      res->safe = true;
      res->status = FinishExecution::Response::STATUS_RELEASED;
      st.last_released_execution_id = req->execution_id;
      st.execution_id.clear();
      st.active = false;
    });
  std::promise<std::string> reserved;
  auto reservation = reserved.get_future();
  auto begin = h.harness_node->create_service<Begin>(
    "/flight/begin_execution",
    [&](std::shared_ptr<Begin::Request> req, std::shared_ptr<Begin::Response> res) {
      std::lock_guard<std::mutex> lock(h.state_mu);
      h.mock_state.execution_id = req->execution_id;
      h.mock_state.active = true;
      res->accepted = true;
      reserved.set_value(req->execution_id);
    });
  auto handle = h.sendGoal("TestMission");
  ASSERT_NE(handle, nullptr);
  ASSERT_EQ(reservation.wait_for(3s), std::future_status::ready);
  const auto owner = reservation.get();
  ASSERT_FALSE(owner.empty());
  if (shutdown) {
    const auto shutdown_start = std::chrono::steady_clock::now();
    h.server->shutdown();
    EXPECT_LT(std::chrono::steady_clock::now() - shutdown_start, 2000ms);
  } else {
    auto cancel = h.action_client->async_cancel_goal(handle);
    ASSERT_EQ(cancel.wait_for(2s), std::future_status::ready);
  }
  auto result = h.action_client->async_get_result(handle);
  ASSERT_EQ(result.wait_for(3s), std::future_status::ready);
  auto wrapped = result.get();
  EXPECT_EQ(
    wrapped.code,
    shutdown ? rclcpp_action::ResultCode::ABORTED : rclcpp_action::ResultCode::CANCELED);
  EXPECT_EQ(wrapped.result->return_message, owner + " landed and disarmed confirmed");
  EXPECT_EQ(h.finish_calls.load(), 1);
  {
    std::lock_guard<std::mutex> lock(h.state_mu);
    EXPECT_EQ(h.mock_state.last_released_execution_id, owner);
    EXPECT_TRUE(h.mock_state.execution_id.empty());
    EXPECT_FALSE(h.mock_state.active);
  }
  if (shutdown) {
    EXPECT_EQ(h.sendGoal("TestMission"), nullptr);
  }
}

TEST(MissionExecutorLifecycleTest, LiveShutdownReleasesSurvivingAdapterAndStopsAdmissions)
{
  checkSurvivingAdapter(true);
}

TEST(MissionExecutorLifecycleTest, CancelAfterBeginReturnsReleasedExecutionId)
{
  checkSurvivingAdapter(false);
}

TEST(MissionExecutorLifecycleTest, TimedOutFinishReconcilesWhenRetrySeesRejectionAfterRelease)
{
  const std::string xml = R"(
    <root BTCPP_format="4">
      <BehaviorTree ID="TestMission"><AlwaysSuccess/></BehaviorTree>
    </root>)";
  auto params = baseParams("TestMission", 10.0, 5.0);
  params.emplace_back("finish_rpc_timeout_s", 0.2);

  ExecutorHarness h(
    params, xml, [](int call_idx, const auto & req, auto & res, FlightState & st, std::mutex & mu) {
      {
        std::lock_guard<std::mutex> lock(mu);
        st.execution_id = req->execution_id;
      }
      if (call_idx == 1) {
        std::this_thread::sleep_for(280ms);
        res->accepted = true;
        res->safe = true;
        res->status = FinishExecution::Response::STATUS_RELEASED;
        return;
      }
      res->accepted = false;
      res->safe = false;
      res->status = FinishExecution::Response::STATUS_REJECTED;
      res->message = "already released by timed-out call";
    });

  ScopedThread release_pub(std::thread([&h] {
    if (!h.waitForState("recovering", 3s)) {
      return;
    }
    std::this_thread::sleep_for(80ms);
    {
      std::lock_guard<std::mutex> lock(h.state_mu);
      h.mock_state.safe = true;
      h.mock_state.landed = true;
      h.mock_state.armed = false;
      h.mock_state.recovering = false;
      h.mock_state.fault = false;
      h.mock_state.last_released_execution_id = h.mock_state.execution_id;
      h.mock_state.execution_id.clear();
    }
    h.publishCurrentState();
  }));

  auto handle = h.sendGoal("TestMission");
  ASSERT_NE(handle, nullptr);
  auto res_fut = h.action_client->async_get_result(handle);
  ASSERT_EQ(res_fut.wait_for(5s), std::future_status::ready);
  auto wrapped = res_fut.get();
  release_pub.t.join();

  EXPECT_EQ(wrapped.code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(h.finish_calls.load(), 2);
  EXPECT_TRUE(h.waitForState("failed", 1s));
  EXPECT_EQ(h.stateNames().back(), "failed");
}

TEST(MissionExecutorLifecycleTest, SecondMissionFliesAfterCancelDuringTakeoff)
{
  using Begin = flight_interfaces::srv::BeginExecution;
  using Takeoff = flight_interfaces::action::Takeoff;
  const std::string xml = R"(
    <root BTCPP_format="4">
      <BehaviorTree ID="TestMission">
        <Sequence>
          <BeginExecution service_name="/flight/begin_execution" execution_id="{execution_id}"/>
          <Takeoff action_name="/mock/takeoff" execution_id="{execution_id}" altitude_m="2"
                   timeout_s="30"/>
        </Sequence>
      </BehaviorTree>
    </root>)";
  ExecutorHarness h(
    baseParams("TestMission", 30.0), xml,
    [](int, const auto &, auto & res, FlightState &, std::mutex &) {
      res->accepted = true;
      res->safe = true;
      res->status = FinishExecution::Response::STATUS_RELEASED;
    });
  auto begin = h.harness_node->create_service<Begin>(
    "/flight/begin_execution",
    [](std::shared_ptr<Begin::Request>, std::shared_ptr<Begin::Response> res) {
      res->accepted = true;
    });
  StandInServer<Takeoff> takeoff("/mock/takeoff", true, true);

  auto first = h.sendGoal("TestMission");
  ASSERT_NE(first, nullptr);
  ASSERT_TRUE(eventually([&] { return takeoff.goals() == 1 && takeoff.resultRequested(0); }));
  h.action_client->async_cancel_goal(first);
  auto cancelled = h.action_client->async_get_result(first);
  ASSERT_EQ(cancelled.wait_for(10s), std::future_status::ready);
  EXPECT_EQ(cancelled.get().code, rclcpp_action::ResultCode::CANCELED);
  EXPECT_TRUE(eventually([&] { return takeoff.cancelRequested(0); }));

  h.publishCurrentState();
  auto second = h.sendGoal("TestMission");
  ASSERT_NE(second, nullptr);
  ASSERT_TRUE(takeoff.waitForGoals(2));
  // The first takeoff ends only now, when the tree that sent it no longer exists.
  takeoff.finish(0, takeoff.kCanceled);
  std::this_thread::sleep_for(300ms);
  Takeoff::Result up;
  up.success = true;
  takeoff.finish(1, takeoff.kSucceeded, up);
  auto result = h.action_client->async_get_result(second);
  ASSERT_EQ(result.wait_for(5s), std::future_status::ready);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::SUCCEEDED);
}

TEST(MissionExecutorLifecycleTest, MissionTimeoutFollowsTheSimulatorClock)
{
  auto params = baseParams("TestMission", 0.5);
  params.emplace_back("use_sim_time", true);
  ExecutorHarness h(
    params,
    R"(<root BTCPP_format="4"><BehaviorTree ID="TestMission"><Sleep msec="60000"/></BehaviorTree></root>)",
    [](int, const auto &, auto & res, FlightState &, std::mutex &) {
      res->accepted = true;
      res->safe = true;
      res->status = FinishExecution::Response::STATUS_RELEASED;
    });
  SimClock clock;
  clock.set(100.0);
  h.publishCurrentState();
  auto handle = h.sendGoal("TestMission");
  ASSERT_NE(handle, nullptr);
  auto result = h.action_client->async_get_result(handle);
  EXPECT_EQ(result.wait_for(1s), std::future_status::timeout);
  clock.set(100.6);
  ASSERT_EQ(result.wait_for(3s), std::future_status::ready);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_TRUE(h.waitForState("failed", 1s));
}

TEST(MissionExecutorLifecycleTest, MissionTimeoutKeepsItsTimeWhenTheClockGoesBack)
{
  auto params = baseParams("TestMission", 1.0);
  params.emplace_back("use_sim_time", true);
  ExecutorHarness h(
    params,
    R"(<root BTCPP_format="4"><BehaviorTree ID="TestMission"><Wait seconds="60"/></BehaviorTree></root>)",
    [](int, const auto &, auto & res, FlightState &, std::mutex &) {
      res->accepted = true;
      res->safe = true;
      res->status = FinishExecution::Response::STATUS_RELEASED;
    });
  SimClock clock;
  clock.set(100.0);
  h.publishCurrentState();
  auto handle = h.sendGoal("TestMission");
  ASSERT_NE(handle, nullptr);
  auto result = h.action_client->async_get_result(handle);
  clock.set(100.6);
  clock.set(1.0);
  EXPECT_EQ(result.wait_for(200ms), std::future_status::timeout);
  clock.set(1.6);
  ASSERT_EQ(result.wait_for(3s), std::future_status::ready);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::ABORTED);
}

TEST(MissionExecutorLifecycleTest, MissionTimeoutThatIsNotANumberIsOver)
{
  std::string reason;
  ExecutorHarness h(
    baseParams("TestMission", std::numeric_limits<double>::quiet_NaN()),
    R"(<root BTCPP_format="4"><BehaviorTree ID="TestMission"><Wait seconds="60"/></BehaviorTree></root>)",
    [&reason](int, const auto & req, auto & res, FlightState &, std::mutex &) {
      reason = req->reason;
      res->accepted = true;
      res->safe = true;
      res->status = FinishExecution::Response::STATUS_RELEASED;
    });
  auto handle = h.sendGoal("TestMission");
  ASSERT_NE(handle, nullptr);
  auto result = h.action_client->async_get_result(handle);
  ASSERT_EQ(result.wait_for(3s), std::future_status::ready);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_EQ(reason, "mission timeout");
}

TEST(MissionExecutorLifecycleTest, MissionTimeoutStartsNoFurtherMotion)
{
  using Takeoff = flight_interfaces::action::Takeoff;
  auto params = baseParams("TestMission", 1.0);
  params.emplace_back("use_sim_time", true);
  ExecutorHarness h(
    params,
    R"(<root BTCPP_format="4"><BehaviorTree ID="TestMission"><Sequence><Wait seconds="2"/>
       <Takeoff action_name="/mock/takeoff" execution_id="test" altitude_m="2" timeout_s="30"/>
       </Sequence></BehaviorTree></root>)",
    [](int, const auto &, auto & res, FlightState &, std::mutex &) {
      res->accepted = true;
      res->safe = true;
      res->status = FinishExecution::Response::STATUS_RELEASED;
    });
  StandInServer<Takeoff> takeoff("/mock/takeoff", true, true);
  SimClock clock;
  clock.set(100.0);
  h.publishCurrentState();
  auto handle = h.sendGoal("TestMission");
  ASSERT_NE(handle, nullptr);
  auto result = h.action_client->async_get_result(handle);
  ASSERT_EQ(result.wait_for(300ms), std::future_status::timeout);
  // One step past the end of the wait and of the mission.
  clock.set(103.0);
  ASSERT_EQ(result.wait_for(3s), std::future_status::ready);
  const auto wrapped = result.get();
  EXPECT_EQ(wrapped.code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_FALSE(takeoff.waitForGoals(1, 500ms));
}

TEST(MissionExecutorLifecycleTest, MistakeInAPluginEndsTheMissionAndReleasesTheDrone)
{
  using Takeoff = flight_interfaces::action::Takeoff;
  ExecutorHarness h(
    baseParams("TestMission"),
    R"(<root BTCPP_format="4"><BehaviorTree ID="TestMission">
       <UndecidedTakeoff name="MyTakeoff" action_name="/mock/takeoff"/></BehaviorTree></root>)",
    [](int, const auto &, auto & res, FlightState &, std::mutex &) {
      res->accepted = true;
      res->safe = true;
      res->status = FinishExecution::Response::STATUS_RELEASED;
    });
  StandInServer<Takeoff> takeoff("/mock/takeoff", true, true);
  auto handle = h.sendGoal("TestMission");
  ASSERT_NE(handle, nullptr);
  ASSERT_TRUE(takeoff.waitForGoals(1));
  takeoff.finish(0, takeoff.kSucceeded);
  auto result = h.action_client->async_get_result(handle);
  ASSERT_EQ(result.wait_for(5s), std::future_status::ready);
  const auto wrapped = result.get();
  EXPECT_EQ(wrapped.code, rclcpp_action::ResultCode::ABORTED);
  EXPECT_NE(
    wrapped.result->return_message.find("MyTakeoff: onResult() must return SUCCESS or FAILURE"),
    std::string::npos)
    << wrapped.result->return_message;
  EXPECT_EQ(h.finish_calls, 1);
  EXPECT_FALSE(h.last_finish_success);
}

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
  auto params = baseParams("Patrol");
  params.emplace_back("mission_packages", std::vector<std::string>{"team", "places"});
  params.emplace_back("mission_double_keys", std::vector<std::string>{"search_m"});
  params.emplace_back("mission_double_values", std::vector<double>{3.0});
  ExecutorHarness harness(
    params, "", [](int, const auto &, const auto & res, FlightState &, std::mutex &) {
      res->accepted = res->safe = true;
      res->status = FinishExecution::Response::STATUS_RELEASED;
    });
  // The changed parameter makes the server drop and register its trees again.
  for (const int timeout_ms : {1000, 2000}) {
    harness.executor_node->set_parameter({"ros_plugins_timeout", timeout_ms});
    harness.publishCurrentState();
    auto goal = harness.sendGoal("Patrol");
    ASSERT_NE(goal, nullptr);
    auto result = harness.action_client->async_get_result(goal);
    ASSERT_EQ(result.wait_for(5s), std::future_status::ready);
    EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::SUCCEEDED);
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
  auto params = baseParams("Patrol");
  params.emplace_back("mission_packages", std::vector<std::string>{"team"});
  ExecutorHarness harness(
    params, "", [](int, const auto &, const auto & res, FlightState &, std::mutex &) {
      res->accepted = res->safe = true;
      res->status = FinishExecution::Response::STATUS_RELEASED;
    });
  workspace.tree("team", "patrol.xml", patrol("AlwaysFailure"));
  // The changed parameter makes the server drop and register its trees again.
  harness.executor_node->set_parameter({"ros_plugins_timeout", 1000});
  harness.publishCurrentState();
  auto goal = harness.sendGoal("Patrol");
  ASSERT_NE(goal, nullptr);
  auto result = harness.action_client->async_get_result(goal);
  ASSERT_EQ(result.wait_for(5s), std::future_status::ready);
  EXPECT_EQ(result.get().code, rclcpp_action::ResultCode::SUCCEEDED);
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
  auto params = baseParams("Patrol");
  params.emplace_back("mission_packages", std::vector<std::string>{"team"});
  ExecutorHarness harness(
    params, "", [](int, const auto &, const auto &, FlightState &, std::mutex &) {});
  for (const std::string name : {"plugins", "behavior_trees"}) {
    const std::vector<std::string> directories{"team/trees"};
    EXPECT_FALSE(harness.executor_node->set_parameter({name, directories}).successful);
  }
}

TEST(FlightPluginTest, HaltWhileGoalRejectionIsPending)
{
  using Land = flight_interfaces::action::Land;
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
  auto tree = factory.createTreeFromText(R"(
    <root BTCPP_format="4">
      <BehaviorTree ID="TestRejection">
        <Land action_name="/mock/rejected_land" execution_id="test" timeout_s="10"/>
      </BehaviorTree>
    </root>)");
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
  using Land = flight_interfaces::action::Land;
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
  auto tree = factory.createTreeFromText(R"(
    <root BTCPP_format="4">
      <BehaviorTree ID="TestLand">
        <Sequence>
          <Land action_name="/mock/land" execution_id="test" timeout_s="10"/>
        </Sequence>
      </BehaviorTree>
    </root>)");
  ASSERT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  ASSERT_TRUE(spin_until([&] { return goals.size() == 1; }));

  // Acknowledge the cancel, but deliberately outlast the wrapper's result wait.
  auto halt = std::async(std::launch::async, [&] { tree.haltTree(); });
  ASSERT_TRUE(spin_until([&] { return goals.front()->is_canceling(); }));
  halt.get();
  ASSERT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  ASSERT_TRUE(spin_until([&] { return goals.size() == 2; }));
  ASSERT_NE(goals[0]->get_goal_id(), goals[1]->get_goal_id());
  goals[0]->canceled(std::make_shared<Land::Result>());
  // Service both result requests while the new goal is still pending.
  for (int i = 0; i < 10; ++i) {
    executor.spin_once(10ms);
    ASSERT_EQ(tree.tickExactlyOnce(), BT::NodeStatus::RUNNING);
  }
  auto result = std::make_shared<Land::Result>();
  result->success = true;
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
          <ReportExecution execution_id="test" label="copy"/>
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
