#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <behaviortree_ros2/plugins.hpp>
#include <flight_interfaces/action/go_to.hpp>
#include <flight_interfaces/action/hold.hpp>
#include <flight_interfaces/msg/vehicle_state.hpp>
#include <flight_interfaces/srv/begin_mission.hpp>
#include <geometry_msgs/msg/polygon_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <rclcpp/rclcpp.hpp>
#include <target_interfaces/msg/target_list.hpp>
#include <target_interfaces/srv/mark_target.hpp>

#include "mission_executor/flight_node.hpp"
#include "mission_executor/mission_loader.hpp"
#include "test_support.hpp"

using namespace std::chrono_literals;
using flight_interfaces::msg::VehicleState;
using flight_interfaces::srv::BeginMission;
using mission_executor::FlightMission;
using target_interfaces::msg::Target;
using target_interfaces::msg::TargetList;
using target_interfaces::srv::MarkTarget;

namespace
{

Target pad(uint32_t id, double x)
{
  Target target;
  target.id = id;
  target.place.x = x;
  target.place.y = 2;
  target.place.z = 0.5;
  target.may_land = true;
  return target;
}

/// A target map and a drone in the air, sent 20 times a second. A test changes what they say.
class World
{
public:
  struct Say
  {
    TargetList list;
    VehicleState drone;
    double x{0}, y{0}, z{2.5}, speed{0}, odometry_ago{0};
    double vertical{0}, qy{0}, qw{1};
    bool map_sends{true};
    bool drone_sends{true};
    bool pose_sends{true};             // mission to base_link on /tf
    double pose_ago{0};                // s, how far the stamp of that pose lies back
    double seen_ago{0};                // s, since each target was last seen
    double believed_ago{0};            // s, how much older the last sighting is that was believed
    double allowed{1};                 // s after that, the map's yes ends
    double list_ago{0}, state_ago{0};  // s, how far the stamps of the list and the drone lie back
    int images{-1};  // so many new images are still to come. -1: one with each list
    flight_interfaces::msg::FlightLimits limits;  // of each mission that begins
  };

  World() : node_(std::make_shared<rclcpp::Node>("world"))
  {
    say_.list.mission_id = say_.drone.mission_id = "test";
    say_.list.usable = true;
    say_.list.estimate_epoch = say_.drone.estimate_epoch = 1;
    say_.list.targets = {pad(1, 3), pad(2, 7)};
    say_.drone.phase = VehicleState::PHASE_HOLDING;
    say_.drone.position_valid = true;
    odometry_ = node_->create_publisher<nav_msgs::msg::Odometry>("flight/odometry", 10);
    tf_ = node_->create_publisher<tf2_msgs::msg::TFMessage>("/tf", 10);
    lists_ = node_->create_publisher<TargetList>("targets", 10);
    states_ = node_->create_publisher<VehicleState>("flight/state", 10);
    marks_ = node_->create_service<MarkTarget>(
      "targets/mark",
      [this](MarkTarget::Request::SharedPtr request, MarkTarget::Response::SharedPtr reply) {
        std::lock_guard<std::mutex> lock(mutex_);
        requests.push_back(*request);
        reply->accepted = refusal.empty();
        reply->message = refusal;
        reply->revision = reply->accepted ? static_cast<uint32_t>(requests.size()) : 0;
      });
    begin_ = node_->create_service<BeginMission>(
      "flight/begin_mission",
      [this](BeginMission::Request::SharedPtr, BeginMission::Response::SharedPtr reply) {
        std::lock_guard<std::mutex> lock(mutex_);
        reply->accepted = true;
        reply->limits = say_.limits;
      });
    timer_ = node_->create_wall_timer(50ms, [this] { send(); });
    executor_.add_node(node_);
    thread_ = std::thread([this] { executor_.spin(); });
    eventually([this] { return executor_.is_spinning(); });
  }
  ~World()
  {
    executor_.cancel();
    thread_.join();
  }

  void change(const std::function<void(Say &)> & how)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    how(say_);
  }

  std::vector<MarkTarget::Request> requests;  // read them only while no mark is on its way
  std::string refusal;

private:
  void send()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (say_.map_sends) {
      auto list = say_.list;
      const auto now = rclcpp::Clock().now();
      if (say_.images != 0) {
        seen_ = now - rclcpp::Duration::from_seconds(say_.seen_ago);
        say_.images = std::max(-1, say_.images - 1);
      }
      list.header.stamp = now - rclcpp::Duration::from_seconds(say_.list_ago);
      for (auto & target : list.targets) {
        target.camera_above_time = seen_;
        target.last_seen = seen_ - rclcpp::Duration::from_seconds(say_.believed_ago);
        target.may_land_until = seen_ + rclcpp::Duration::from_seconds(say_.allowed);
      }
      lists_->publish(list);
    }
    if (say_.drone_sends) {
      auto state = say_.drone;
      state.header.stamp = rclcpp::Clock().now() - rclcpp::Duration::from_seconds(say_.state_ago);
      states_->publish(state);
      tf2_msgs::msg::TFMessage tf;
      auto & pose = tf.transforms.emplace_back();
      pose.header.stamp =
        rclcpp::Time(state.header.stamp) - rclcpp::Duration::from_seconds(say_.pose_ago);
      pose.header.frame_id = "mission";
      pose.child_frame_id = "base_link";
      pose.transform.translation.x = say_.x;
      pose.transform.translation.y = say_.y;
      pose.transform.translation.z = say_.z;
      nav_msgs::msg::Odometry odometry;
      odometry.header.stamp =
        rclcpp::Clock().now() - rclcpp::Duration::from_seconds(say_.odometry_ago);
      odometry.twist.twist.linear.x = say_.speed;
      odometry.twist.twist.linear.z = say_.vertical;
      odometry.pose.pose.orientation.y = say_.qy;
      odometry.pose.pose.orientation.w = say_.qw;
      odometry_->publish(odometry);
      pose.transform.rotation.w = 1;
      if (say_.pose_sends) {
        tf_->publish(tf);
      }
    }
  }

  std::mutex mutex_;
  Say say_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_;
  rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr tf_;
  rclcpp::Publisher<TargetList>::SharedPtr lists_;
  rclcpp::Publisher<VehicleState>::SharedPtr states_;
  rclcpp::Service<MarkTarget>::SharedPtr marks_;
  rclcpp::Service<BeginMission>::SharedPtr begin_;
  rclcpp::Time seen_{0, 0, RCL_SYSTEM_TIME};
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::thread thread_;
};

/// A tree of one mission with the shipped nodes, ticked by the test.
class Tree
{
public:
  explicit Tree(const std::string & body, mission_executor::LowFlight low = {})
  {
    static int count = 0;
    node_ = std::make_shared<rclcpp::Node>("targets_mission_" + std::to_string(count++));
    BT::RosNodeParams params(node_);
    params.server_timeout = params.wait_for_server_timeout = 2s;
    RegisterRosNode(factory_, TARGET_PLUGIN, params);
    RegisterRosNode(factory_, FLIGHT_PLUGIN, params);
    factory_.registerBehaviorTreeFromText(
      R"(<root BTCPP_format="4"><BehaviorTree ID="Test">)" + body + "</BehaviorTree></root>");
    board = BT::Blackboard::create();
    mission = std::make_shared<FlightMission>("test", low);
    FlightMission::share(mission, *board);
    tree_ = factory_.createTree("Test", BT::Blackboard::create(board));
    executor_.add_node(node_);
    thread_ = std::thread([this] { executor_.spin(); });
    eventually([this] { return executor_.is_spinning(); });
  }
  ~Tree()
  {
    tree_ = {};
    executor_.cancel();
    thread_.join();
  }

  void halt() { tree_.haltTree(); }
  BT::NodeStatus tick() { return tree_.tickExactlyOnce(); }
  BT::NodeStatus run()
  {
    auto status = BT::NodeStatus::RUNNING;
    eventually([&] { return (status = tick()) != BT::NodeStatus::RUNNING; });
    return status;
  }
  std::string why() const { return mission->cause ? mission->cause->text : ""; }

  BT::Blackboard::Ptr board;
  std::shared_ptr<FlightMission> mission;

private:
  rclcpp::Node::SharedPtr node_;
  BT::BehaviorTreeFactory factory_;
  BT::Tree tree_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  std::thread thread_;
};

// Both subscriptions have their first message by now.
void settle() { std::this_thread::sleep_for(500ms); }

const std::string kPlace =
  R"(<TargetPlace target="1" place="{@place}" x="{@x}" y="{@y}" z="{@z}" age="{@age}"/>)";

TEST(TargetPlaceTest, GivesThePlaceWhileALandingMayBegin)
{
  World world;
  Tree tree(kPlace);
  settle();
  ASSERT_EQ(tree.run(), BT::NodeStatus::SUCCESS) << tree.why();
  EXPECT_EQ(tree.board->get<double>("x"), 3);
  EXPECT_EQ(tree.board->get<double>("y"), 2);
  EXPECT_EQ(tree.board->get<double>("z"), 0.5);
  EXPECT_LT(tree.board->get<double>("age"), 0.5);
}

TEST(TargetPlaceTest, OnlyTheSameWatchCanContinueBelowMinimumRange)
{
  World world;
  world.change([](auto & s) { s.list.targets[0].landing_watch = 7; });
  Tree start(R"(<TargetPlace target="1" watch="{@watch}"/>)");
  Tree descent(R"(<TargetPlace target="1" continue_watch="7"/>)");
  settle();
  ASSERT_EQ(start.run(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(start.board->get<uint64_t>("watch"), 7u);
  world.change([](auto & s) {
    auto & pad = s.list.targets[0];
    pad.may_land = false;
    pad.code = Target::CODE_OUT_OF_RANGE;
  });
  settle();
  EXPECT_EQ(start.run(), BT::NodeStatus::FAILURE);
  EXPECT_EQ(descent.run(), BT::NodeStatus::SUCCESS);
  world.change([](auto & s) { s.drone.estimate_epoch++; });
  settle();
  EXPECT_EQ(descent.run(), BT::NodeStatus::FAILURE);
  world.change([](auto & s) {
    s.list.estimate_epoch = s.drone.estimate_epoch;
    s.list.targets[0].may_land = true;
    s.list.targets[0].landing_watch = 8;
  });
  settle();
  EXPECT_EQ(descent.run(), BT::NodeStatus::FAILURE);
}

TEST(TargetPlaceTest, WaitsBrieflyForTheSameWatchButNeverAcceptsAPause)
{
  World world;
  world.change([](auto & s) {
    auto & pad = s.list.targets[0];
    pad.landing_watch = 7;
    pad.may_land = false;
    pad.code = Target::CODE_NOT_WATCHED;
  });
  Tree start(R"(<TargetPlace target="1" watch="{@watch}"/>)");
  Tree descent(R"(<TargetPlace target="1" continue_watch="7"/>)");
  Tree plain(kPlace);
  Tree other(R"(<TargetPlace target="1" continue_watch="6"/>)");
  settle();
  EXPECT_EQ(plain.tick(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(other.tick(), BT::NodeStatus::FAILURE);
  EXPECT_EQ(start.tick(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(descent.tick(), BT::NodeStatus::RUNNING);
  world.change([](auto & s) {
    auto & pad = s.list.targets[0];
    pad.may_land = true;
    pad.code = Target::CODE_OK;
  });
  EXPECT_EQ(descent.run(), BT::NodeStatus::SUCCESS);
  EXPECT_EQ(start.run(), BT::NodeStatus::SUCCESS);
  world.change([](auto & s) {
    auto & pad = s.list.targets[0];
    pad.may_land = false;
    pad.code = Target::CODE_NOT_WATCHED;
  });
  settle();
  EXPECT_EQ(descent.run(), BT::NodeStatus::FAILURE);
}

TEST(TargetPlaceTest, APositionJumpEndsEvenAPausedWatchImmediately)
{
  World world;
  world.change([](auto & s) {
    auto & pad = s.list.targets[0];
    pad.landing_watch = 7;
    pad.may_land = false;
    pad.code = Target::CODE_NOT_WATCHED;
    ++s.drone.estimate_epoch;
  });
  Tree descent(R"(<TargetPlace target="1" continue_watch="7"/>)");
  settle();
  EXPECT_EQ(descent.tick(), BT::NodeStatus::FAILURE);
  EXPECT_NE(descent.why().find("jumped"), std::string::npos);
}

TEST(TargetPlaceTest, RefusesForEachReasonAndSaysWhich)
{
  World world;
  Tree tree(kPlace);
  settle();
  const std::vector<std::pair<std::string, std::function<void(World::Say &)>>> cases = {
    {"not usable: the map says so",
     [](auto & s) { s.list.usable = false, s.list.reason = "the map says so"; }},
    {"the map's own words",
     [](auto & s) {
       s.list.targets[0].may_land = false, s.list.targets[0].reason = "the map's own words";
     }},
    {"does not allow it", [](auto & s) { s.list.targets[0].may_land = false; }},
    {"sent nothing", [](auto & s) { s.list_ago = 2; }},
    {"stamped after this moment", [](auto & s) { s.list_ago = -5; }},
    {"flight/state is stamped after", [](auto & s) { s.state_ago = -5; }},
    {"last seen", [](auto & s) { s.seen_ago = 1.2; }},
    {"yes has run out", [](auto & s) { s.seen_ago = 0.28, s.allowed = 0.22; }},
    {"flight/state", [](auto & s) { s.state_ago = 2; }},
    {"two clocks differ", [](auto & s) { s.seen_ago = -5; }},
    {"the mission is over", [](auto & s) { s.drone.mission_ending = true; }},
    {"the mission is over", [](auto & s) { s.drone.mission_id = "another"; }},
    {"not heard of this mission", [](auto & s) { s.list.mission_id = "another"; }},
    {"not flying", [](auto & s) { s.drone.phase = VehicleState::PHASE_LANDING; }},
    {"not flying", [](auto & s) { s.drone.phase = VehicleState::PHASE_IDLE; }},
    {"position well enough", [](auto & s) { s.drone.position_valid = false; }},
    {"position well enough", [](auto & s) { s.drone.dead_reckoning = true; }},
    {"the position has jumped", [](auto & s) { s.drone.estimate_epoch = 2; }},
    {"flight/state", [](auto & s) { s.drone_sends = false; }},
    {"sent nothing", [](auto & s) { s.map_sends = false; }},
    {"no target 1", [](auto & s) { s.list.targets.erase(s.list.targets.begin()); }},
  };
  World::Say good;
  world.change([&](auto & s) { good = s; });
  for (const auto & [words, spoil] : cases) {
    world.change(spoil);
    // Long enough for silence to count.
    std::this_thread::sleep_for(1200ms);
    tree.mission->cause.reset();
    EXPECT_EQ(tree.run(), BT::NodeStatus::FAILURE) << words;
    EXPECT_NE(tree.why().find(words), std::string::npos) << words << " is not in: " << tree.why();
    world.change([&](auto & s) { s = good; });
    settle();
    ASSERT_EQ(tree.run(), BT::NodeStatus::SUCCESS) << words << ": " << tree.why();
  }
}

TEST(TargetPlaceTest, NothingFromBeforeALostPositionOrAClockStepCounts)
{
  World world;
  Tree tree(kPlace);
  settle();
  // While no list arrives: the position is guessed for a moment, or a clock goes back a little.
  const std::vector<std::pair<std::function<void(World::Say &)>, std::function<void(World::Say &)>>>
    moments = {
      {[](auto & s) { s.drone.dead_reckoning = true; },
       [](auto & s) { s.drone.dead_reckoning = false; }},
      {[](auto & s) { s.drone.position_valid = false; },
       [](auto & s) { s.drone.position_valid = true; }},
      {[](auto & s) { s.state_ago = 0.1; }, [](auto &) {}},
    };
  for (const auto & [begin, end] : moments) {
    ASSERT_EQ(tree.run(), BT::NodeStatus::SUCCESS) << tree.why();
    world.change([&](auto & s) { s.map_sends = false, begin(s); });
    std::this_thread::sleep_for(150ms);
    world.change(end);
    std::this_thread::sleep_for(150ms);
    tree.mission->cause.reset();
    EXPECT_EQ(tree.run(), BT::NodeStatus::FAILURE);
    EXPECT_NE(tree.why().find("a moment ago"), std::string::npos) << tree.why();
    world.change([](auto & s) { s.map_sends = true; });
    settle();
  }
  ASSERT_EQ(tree.run(), BT::NodeStatus::SUCCESS) << tree.why();
}

TEST(TargetPlaceTest, AListFromBeforeTheLossThatArrivesAfterwardsDoesNotCount)
{
  World world;
  Tree tree(kPlace);
  settle();
  ASSERT_EQ(tree.run(), BT::NodeStatus::SUCCESS) << tree.why();
  world.change([](auto & s) { s.map_sends = false, s.drone.position_valid = false; });
  std::this_thread::sleep_for(110ms);
  world.change([](auto & s) { s.drone.position_valid = true; });
  std::this_thread::sleep_for(400ms);
  // Longer ago than the list before it, so that its own stamps do not go back.
  world.change([](auto & s) { s.map_sends = true, s.list_ago = 0.45; });
  std::this_thread::sleep_for(70ms);
  EXPECT_EQ(tree.run(), BT::NodeStatus::FAILURE);
  EXPECT_NE(tree.why().find("a moment ago"), std::string::npos) << tree.why();
}

TEST(TargetPlaceTest, AStampOfTheListThatGoesBackCountsToo)
{
  World world;
  Tree tree(kPlace);
  settle();
  ASSERT_EQ(tree.run(), BT::NodeStatus::SUCCESS) << tree.why();
  world.change([](auto & s) { s.list_ago = 0.1; });
  std::this_thread::sleep_for(100ms);
  EXPECT_EQ(tree.run(), BT::NodeStatus::FAILURE);
  EXPECT_NE(tree.why().find("a moment ago"), std::string::npos) << tree.why();
}

TEST(TargetPlaceTest, TwoClocksMayDifferByLessThanAQuarterOfASecond)
{
  World world;
  world.change([](auto & s) { s.seen_ago = -0.2; });
  Tree tree(kPlace);
  settle();
  EXPECT_EQ(tree.run(), BT::NodeStatus::SUCCESS) << tree.why();
}

TEST(TargetPlaceTest, RemembersAPlaceThatIsNoPermission)
{
  World world;
  world.change([](auto & s) {
    s.seen_ago = 20;
    s.list.usable = false;
    s.list.targets[0].may_land = false;
    s.drone.phase = VehicleState::PHASE_LANDING;
  });
  Tree tree(R"(<TargetPlace target="1" remembered="true" x="{@x}" age="{@age}"/>)");
  settle();
  ASSERT_EQ(tree.run(), BT::NodeStatus::SUCCESS) << tree.why();
  EXPECT_EQ(tree.board->get<double>("x"), 3);
  EXPECT_NEAR(tree.board->get<double>("age"), 20, 1);
}

TEST(TargetPlaceTest, ARememberedPlaceCannotContinueADescent)
{
  World world;
  world.change([](auto & s) { s.list.targets[0].landing_watch = 7; });
  Tree tree(R"(<TargetPlace target="1" remembered="true" continue_watch="7"/>)");
  settle();
  EXPECT_EQ(tree.run(), BT::NodeStatus::FAILURE);
  EXPECT_NE(tree.why().find("cannot continue a descent"), std::string::npos) << tree.why();
}

TEST(TargetPlaceTest, AMapThatSendsNothingNamesTheScenarioBlock)
{
  Tree tree(kPlace);
  EXPECT_EQ(tree.run(), BT::NodeStatus::FAILURE);
  EXPECT_NE(tree.why().find("`target_map:`"), std::string::npos) << tree.why();
}

TEST(NextTargetTest, TakesTheNearestWithoutAMarkThatIsNotLeftOut)
{
  World world;
  world.change([](auto & s) {
    s.list.targets = {pad(4, 1), pad(2, 3), pad(3, 5), pad(5, 7)};
    s.list.targets[0].mark = Target::MARK_VISITED;
    s.list.targets[1].earlier_ids = {1};  // the same as target 1
  });
  Tree tree(R"(<NextTarget target="{@next}" leave_out="1;3"/>)");
  settle();
  ASSERT_EQ(tree.run(), BT::NodeStatus::SUCCESS) << tree.why();
  EXPECT_EQ(tree.board->get<int>("next"), 5);

  world.change([](auto & s) { s.list.targets[3].mark = Target::MARK_SKIPPED; });
  settle();
  EXPECT_EQ(tree.run(), BT::NodeStatus::FAILURE);
  EXPECT_NE(tree.why().find("no target is left"), std::string::npos) << tree.why();
}

TEST(MarkTargetTest, TheMarkGoesOutAndTheNextQuestionWaitsForIt)
{
  World world;
  Tree tree(
    R"(<Sequence><MarkTarget target="1" mark="visited"/><NextTarget target="{@next}"/></Sequence>)");
  settle();
  // The list does not have the mark yet, so the answer of NextTarget has to wait.
  EXPECT_FALSE(eventually([&] { return tree.tick() != BT::NodeStatus::RUNNING; }, 500ms));
  ASSERT_EQ(world.requests.size(), 1u);
  EXPECT_EQ(world.requests[0].mission_id, "test");
  EXPECT_EQ(world.requests[0].id, 1u);
  EXPECT_EQ(world.requests[0].mark, Target::MARK_VISITED);
  world.change([](auto & s) {
    s.list.revision = 1;
    s.list.targets[0].mark = Target::MARK_VISITED;
  });
  ASSERT_EQ(tree.run(), BT::NodeStatus::SUCCESS) << tree.why();
  EXPECT_EQ(tree.board->get<int>("next"), 2);
}

TEST(MarkTargetTest, AMapThatStartedAgainSaysSoAndNotThatTheMarkIsMissing)
{
  World world;
  world.change([](auto & s) { s.list.usable = false, s.list.reason = "it started again"; });
  Tree tree(
    R"(<Sequence><MarkTarget target="1" mark="visited"/><NextTarget target="{@next}"/></Sequence>)");
  settle();
  EXPECT_EQ(tree.run(), BT::NodeStatus::FAILURE);
  EXPECT_NE(tree.why().find("it started again"), std::string::npos) << tree.why();
}

TEST(MarkTargetTest, ARefusalFailsWithTheMapsWords)
{
  World world;
  world.refusal = "a visit cannot be taken back";
  Tree tree(R"(<MarkTarget target="1" mark="none"/>)");
  settle();
  EXPECT_EQ(tree.run(), BT::NodeStatus::FAILURE);
  EXPECT_NE(tree.why().find("a visit cannot be taken back"), std::string::npos) << tree.why();
  EXPECT_EQ(tree.mission->mark_revision, 0u);
  ASSERT_EQ(world.requests.size(), 1u);
  EXPECT_EQ(world.requests[0].mark, Target::MARK_NONE);
}

TEST(MarkTargetTest, AMapThatStoppedIsNamedAsThat)
{
  World world;
  Tree tree(
    R"(<Sequence><MarkTarget target="1" mark="visited"/><NextTarget target="{@next}"/></Sequence>)");
  settle();
  world.change([](auto & s) { s.map_sends = false; });
  std::this_thread::sleep_for(1200ms);
  EXPECT_EQ(tree.run(), BT::NodeStatus::FAILURE);
  EXPECT_NE(tree.why().find("sent nothing"), std::string::npos) << tree.why();
}

TEST(TargetMapUsableTest, SaysWhyTheMapIsNotUsable)
{
  World world;
  Tree tree("<TargetMapUsable/>");
  settle();
  EXPECT_EQ(tree.run(), BT::NodeStatus::SUCCESS) << tree.why();
  world.change([](auto & s) { s.list.usable = false, s.list.reason = "started too late"; });
  settle();
  EXPECT_EQ(tree.run(), BT::NodeStatus::FAILURE);
  EXPECT_NE(tree.why().find("started too late"), std::string::npos) << tree.why();
  world.change([](auto & s) { s.list.usable = true, s.list_ago = 2; });
  settle();
  tree.mission->cause.reset();
  EXPECT_EQ(tree.run(), BT::NodeStatus::FAILURE);
  EXPECT_NE(tree.why().find("sent nothing"), std::string::npos) << tree.why();
}

using flight_interfaces::action::GoTo;
using flight_interfaces::action::Hold;

class KeepAboveTest : public ::testing::Test
{
protected:
  void SetUp() override { camera(2.0); }
  /// How far above the pad the camera is, in this many new images. -1: in all that follow.
  void camera(float above, int images = -1)
  {
    world.change([=](auto & s) {
      s.list.targets.front().camera_above_m = above;
      s.images = images;
    });
  }
  BT::NodeStatus tickFor(std::chrono::milliseconds time)
  {
    auto status = BT::NodeStatus::RUNNING;
    const auto end = std::chrono::steady_clock::now() + time;
    while (status == BT::NodeStatus::RUNNING && std::chrono::steady_clock::now() < end) {
      status = tree.tick();
      std::this_thread::sleep_for(10ms);
    }
    return status;
  }
  /// Ticks until so many goals have been sent.
  bool goals(size_t count)
  {
    return eventually([&] {
      tree.tick();
      return go.goals() >= count;
    });
  }
  /// PX4 says that the newest goal is reached.
  void arrive()
  {
    go.finish(go.goals() - 1, go.kSucceeded, ending<GoTo>(mission_executor::FlightCode::OK));
  }

  World world;
  StandInServer<GoTo> go{"flight/go_to", true, true};
  const std::string body{
    R"(<KeepAboveTarget target="1" min_m="1.2" back_to_m="2" x="{@bx}" y="{@by}" z="{@bz}">
                 <GoTo frame="mission" x="3" y="2" z="2.5"/>
                 <GoTo frame="mission" x="{@bx}" y="{@by}" z="{@bz}"/></KeepAboveTarget>)"};
  Tree tree{body};
};

TEST_F(KeepAboveTest, TwoImagesFromTooCloseClimbBackAndTheAttemptFails)
{
  world.change([](auto & s) { s.x = 2, s.y = 1; });
  ASSERT_EQ(tickFor(500ms), BT::NodeStatus::RUNNING) << tree.why();
  ASSERT_TRUE(go.waitForGoals(1));
  camera(1.1);
  ASSERT_TRUE(goals(2));
  EXPECT_EQ(tree.mission->cancelled_through, go.goal(0).sequence);
  EXPECT_EQ(go.goal(1).target.header.frame_id, "mission");
  EXPECT_EQ(go.goal(1).target.point.x, 2);
  EXPECT_EQ(go.goal(1).target.point.y, 1);
  EXPECT_NEAR(go.goal(1).target.point.z, 2.5 + 0.9, 1e-5);
  camera(2.0);
  EXPECT_EQ(tickFor(300ms), BT::NodeStatus::RUNNING);  // the climb goes on to its end
  arrive();
  EXPECT_EQ(tickFor(1s), BT::NodeStatus::FAILURE);
  EXPECT_NE(tree.why().find("1.1 m above target 1"), std::string::npos) << tree.why();
  EXPECT_EQ(tree.why().find("No image"), std::string::npos) << tree.why();
  ASSERT_TRUE(goals(3));  // the next attempt begins afresh, with its flight
  EXPECT_EQ(go.goal(2).target.point.z, 2.5);
}

TEST_F(KeepAboveTest, OneOddImageIsNotEnoughHoweverOftenTheListRepeatsIt)
{
  ASSERT_EQ(tickFor(500ms), BT::NodeStatus::RUNNING);
  camera(0.8, 1);
  EXPECT_EQ(tickFor(400ms), BT::NodeStatus::RUNNING) << tree.why();
  camera(2.0);
  EXPECT_EQ(tickFor(300ms), BT::NodeStatus::RUNNING);
  camera(0.8, 1);
  EXPECT_EQ(tickFor(1200ms), BT::NodeStatus::RUNNING) << tree.why();
  camera(0.8, 1);  // not in a row: more than a second lies between
  EXPECT_EQ(tickFor(400ms), BT::NodeStatus::RUNNING) << tree.why();
  EXPECT_EQ(go.goals(), 1u);
}

TEST_F(KeepAboveTest, ImagesThatTheMapDoesNotBelieveCountToo)
{
  ASSERT_EQ(tickFor(500ms), BT::NodeStatus::RUNNING);
  world.change([](auto & s) { s.believed_ago = 3; });
  camera(0.8, 1);
  EXPECT_EQ(tickFor(400ms), BT::NodeStatus::RUNNING) << tree.why();
  EXPECT_EQ(go.goals(), 1u);
  camera(1.1);
  EXPECT_TRUE(goals(2));
}

TEST_F(KeepAboveTest, AnApproachThatBeginsLowClimbsFirstAndThenFlies)
{
  camera(0.7);
  settle();
  ASSERT_TRUE(goals(1));
  EXPECT_NEAR(go.goal(0).target.point.z, 2.5 + 1.3, 1e-5);
  camera(2.0);
  arrive();
  ASSERT_TRUE(goals(2)) << tree.why();
  EXPECT_EQ(go.goal(1).target.point.z, 2.5);
}

TEST_F(KeepAboveTest, WhenTheClimbGainsLessThanPx4SaysItAimsHigher)
{
  ASSERT_EQ(tickFor(300ms), BT::NodeStatus::RUNNING);
  camera(1.1);
  ASSERT_TRUE(goals(2));
  world.change([](auto & s) { s.z = 3.2; });  // PX4 sees 0.7 m gained, the camera nothing
  ASSERT_TRUE(goals(3));
  EXPECT_NEAR(go.goal(2).target.point.z, 3.2 + 0.9, 1e-5);
  arrive();  // PX4 is content, the camera is not
  ASSERT_TRUE(goals(4));
  world.change([](auto & s) { s.z = 2.5; });  // PX4's height drops, and nothing holds the goal down
  settle();
  arrive();
  ASSERT_TRUE(goals(5)) << tree.why();
  EXPECT_NEAR(go.goal(4).target.point.z, 2.5 + 0.9, 1e-5);
  settle();
  arrive();  // the third climb that did not help is the last
  EXPECT_EQ(tickFor(1s), BT::NodeStatus::FAILURE);
  EXPECT_NE(tree.why().find("it climbed 3 times"), std::string::npos) << tree.why();
}

TEST_F(KeepAboveTest, NoFlightBeginsUntilAnImageShowsThatTheDroneIsHighEnough)
{
  ASSERT_EQ(tickFor(300ms), BT::NodeStatus::RUNNING);
  camera(1.0);
  ASSERT_TRUE(goals(2));
  camera(1.0, 0);  // from here on no image shows the target
  arrive();
  EXPECT_EQ(tickFor(2s), BT::NodeStatus::FAILURE);
  EXPECT_NE(tree.why().find("1.0 m above target 1"), std::string::npos) << tree.why();
  EXPECT_NE(tree.why().find("No image shows that the climb helped"), std::string::npos)
    << tree.why();
  ASSERT_TRUE(goals(3));
  EXPECT_NEAR(go.goal(2).target.point.z, 2.5 + 1.0, 1e-5);  // the next attempt climbs, too
  camera(2.0);
  arrive();
  ASSERT_TRUE(goals(4)) << tree.why();
  EXPECT_EQ(go.goal(3).target.point.z, 2.5);
}

// GoTo settles for a second at its end. The target may be out of view by then.
TEST_F(KeepAboveTest, AClimbThatAnImageProvedCountsWhenTheTargetThenLeavesTheView)
{
  ASSERT_EQ(tickFor(300ms), BT::NodeStatus::RUNNING);
  camera(1.1);
  ASSERT_TRUE(goals(2));
  camera(2.0);
  EXPECT_EQ(tickFor(300ms), BT::NodeStatus::RUNNING);
  camera(2.0, 0);
  EXPECT_EQ(tickFor(1200ms), BT::NodeStatus::RUNNING);
  arrive();
  EXPECT_EQ(tickFor(2s), BT::NodeStatus::FAILURE);
  EXPECT_EQ(tree.why().find("No image"), std::string::npos) << tree.why();
  ASSERT_TRUE(goals(3)) << tree.why();
  EXPECT_EQ(go.goal(2).target.point.z, 2.5);  // the next attempt flies
}

TEST_F(KeepAboveTest, TheClimbStaysInsideTheLimits)
{
  tree.mission->max_height = 3.0;
  ASSERT_EQ(tickFor(300ms), BT::NodeStatus::RUNNING);
  camera(1.1);
  ASSERT_TRUE(goals(2));
  EXPECT_EQ(go.goal(1).target.point.z, 3.0);
  world.change([](auto & s) { s.z = 2.7; });  // near enough for GoTo, but not for the camera
  settle();
  arrive();
  EXPECT_EQ(tickFor(1s), BT::NodeStatus::FAILURE);
  EXPECT_NE(tree.why().find("max_height leaves no room"), std::string::npos) << tree.why();
  EXPECT_EQ(go.goals(), 2u);
  // Below low_height the adapter refuses a goal while the drone brakes.
  world.change([](auto & s) { s.z = 0.1; });
  settle();
  ASSERT_TRUE(goals(3));
  EXPECT_NEAR(go.goal(2).target.point.z, 1.4, 1e-6);
  tree.halt();
  world.change([](auto & s) { s.z = 2.95; });
  settle();
  EXPECT_EQ(tickFor(1s), BT::NodeStatus::FAILURE);
  EXPECT_NE(tree.why().find("max_height leaves no room"), std::string::npos) << tree.why();
  EXPECT_NE(tree.why().find("1.1 m above target 1"), std::string::npos) << tree.why();
  EXPECT_EQ(go.goals(), 3u);
}

TEST_F(KeepAboveTest, TheClimbEndsAboveTheVehiclesLowHeight)
{
  world.change([](auto & s) { s.z = 0.1; });
  camera(1.1);
  Tree other{body, {1.5, 0.5}};
  settle();
  ASSERT_TRUE(eventually([&] {
    other.tick();
    return go.goals() >= 1;
  }));
  EXPECT_NEAR(go.goal(0).target.point.z, 1.9, 1e-6);
  other.halt();
}

TEST_F(KeepAboveTest, AfterAClimbThatFailedBothReasonsStayVisibleAndTheNextAttemptClimbs)
{
  ASSERT_EQ(tickFor(300ms), BT::NodeStatus::RUNNING);
  camera(1.1);
  ASSERT_TRUE(goals(2));
  go.finish(1, go.kAborted, ending<GoTo>(mission_executor::FlightCode::TIMEOUT));
  EXPECT_EQ(tickFor(1s), BT::NodeStatus::FAILURE);
  EXPECT_NE(tree.why().find("1.1 m above target 1"), std::string::npos) << tree.why();
  EXPECT_NE(tree.why().find("climb helped: "), std::string::npos) << tree.why();
  ASSERT_TRUE(goals(3));
  EXPECT_NEAR(go.goal(2).target.point.z, 2.5 + 0.9, 1e-5);
}

TEST_F(KeepAboveTest, APilotWhoTakesOverDuringTheClimbEndsIt)
{
  ASSERT_EQ(tickFor(300ms), BT::NodeStatus::RUNNING);
  camera(1.1);
  ASSERT_TRUE(goals(2));
  go.finish(1, go.kAborted, ending<GoTo>(mission_executor::FlightCode::PILOT_TOOK_OVER));
  EXPECT_EQ(tickFor(1s), BT::NodeStatus::FAILURE);
  EXPECT_EQ(go.goals(), 2u);
  EXPECT_EQ(tree.mission->cause->code, mission_executor::FlightCode::PILOT_TOOK_OVER);
}

TEST_F(KeepAboveTest, WithoutAFreshDistanceItStopsNothing)
{
  ASSERT_EQ(tickFor(500ms), BT::NodeStatus::RUNNING);
  camera(0);  // a map that does not say it
  EXPECT_EQ(tickFor(300ms), BT::NodeStatus::RUNNING) << tree.why();
  world.change([](auto & s) {
    s.list.targets.front().camera_above_m = 0.8;
    s.seen_ago = 1.2;
  });
  EXPECT_EQ(tickFor(300ms), BT::NodeStatus::RUNNING) << tree.why();
  world.change([](auto & s) {
    s.seen_ago = 0;
    s.list.mission_id = "another";
  });
  EXPECT_EQ(tickFor(300ms), BT::NodeStatus::RUNNING) << tree.why();
  EXPECT_EQ(go.goals(), 1u);
}

TEST_F(KeepAboveTest, TheAnswerOfTheFlightIsPassedOn)
{
  ASSERT_EQ(tickFor(300ms), BT::NodeStatus::RUNNING);
  ASSERT_TRUE(go.waitForGoals(1));
  go.finish(0, go.kSucceeded, ending<GoTo>(mission_executor::FlightCode::OK));
  EXPECT_EQ(tickFor(1s), BT::NodeStatus::SUCCESS) << tree.why();
}

// A v0.2.0 mission calls ApproachPad with the settings of that release. It must pass the check
// before flight and send the same first goal.
TEST(ApproachPadTest, OldCallersFlyTwoMetresAboveTheSurface)
{
  Workspace workspace;
  workspace.plugin("mission_executor", TARGET_PLUGIN);
  workspace.tree(
    "team", "old.xml",
    R"(<root BTCPP_format="4"><BehaviorTree ID="Old"><SubTree ID="ApproachPad" _autoremap="true"/></BehaviorTree></root>)");
  World world;
  StandInServer<GoTo> go{"flight/go_to", true, true};
  auto node = std::make_shared<rclcpp::Node>("legacy_approach");
  BT::BehaviorTreeFactory factory;
  mission_executor::MissionLoader loader(
    {"team", "reference_missions"}, "Old", factory, BT::RosNodeParams(node));
  loader.registerTrees(factory);
  auto parameters = [](BT::Blackboard & board) {
    board.set("pad", 1);
    board.set("takeoff_m", 3.0);
    board.set("watch_s", 7.0);
    board.set("last_look_m", 1.0);
    board.set("max_sighting_age_s", 1.0);
    board.set("max_shift_m", 0.15);
  };
  ASSERT_NO_THROW(loader.check(factory, parameters));
  auto global = BT::Blackboard::create();
  FlightMission::share(std::make_shared<FlightMission>("test"), *global);
  auto tree = factory.createTree("Old", BT::Blackboard::create(global));
  parameters(*tree.rootBlackboard());
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  const auto count = go.goals();
  ASSERT_TRUE(eventually([&] {
    executor.spin_some();
    tree.tickExactlyOnce();
    return go.goals() > count;
  }));
  EXPECT_DOUBLE_EQ(go.goal(count).target.point.z, 2.5);  // World puts the pad at z = 0.5.
  tree.haltTree();
}

// A small drone in a closed loop. PX4 flies its own height to each goal at up to 1 m/s, and the true
// height falls behind it by the error that was recorded in a flight that sank onto a pad.
TEST(ApproachPadTest, WithARecordedErrorOfTheVerticalSpeedItNeverSinksOntoThePad)
{
  constexpr double kError[] = {0.43, 0.49, 0.64, 0.71, 0.95, 0.93, 0.79,
                               0.82, 0.68, 0.45, 0.30, 0.16, 0.0};  // m/s, second by second
  Workspace workspace;
  workspace.plugin("mission_executor", TARGET_PLUGIN);
  World world;
  StandInServer<GoTo> go{"flight/go_to", true, true};
  StandInServer<Hold> hold{"flight/hold", true, true};
  double believed = 2.5, camera = 2.0;  // the pad is at 0.5 m
  const auto show = [&] {
    world.change([&](auto & s) {
      s.x = 3, s.y = 2, s.z = believed;
      s.list.targets.front().camera_above_m = std::max(0.01, camera);
      s.images = camera > 0.5 ? -1 : 0;  // from lower down the pad is not in view
    });
  };
  show();
  auto node = std::make_shared<rclcpp::Node>("wrong_height");
  BT::BehaviorTreeFactory factory;
  mission_executor::MissionLoader loader(
    {"reference_missions"}, "ApproachTarget", factory, BT::RosNodeParams(node));
  loader.registerTrees(factory);
  auto global = BT::Blackboard::create();
  const auto mission = std::make_shared<FlightMission>("test");
  FlightMission::share(mission, *global);
  auto board = BT::Blackboard::create(global);
  board->set("target", 1);
  board->set("watch_s", 7.0);
  board->set("land_height_m", 0.65);
  board->set("operating_m", 0.0);
  auto tree = factory.createTree("ApproachTarget", board);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  settle();

  using Clock = std::chrono::steady_clock;
  const auto begin = Clock::now();
  auto before = begin;
  size_t goals = 0, holds = 0;
  double there = -1, held = 0, lowest = camera, down_while_low = 0;
  int attempts = 1;
  for (double t = 0; t < 12;) {
    const auto now = Clock::now();
    const double dt = std::chrono::duration<double>(now - before).count();
    before = now;
    t = std::chrono::duration<double>(now - begin).count();
    if (go.goals() > goals) {
      goals = go.goals();
      there = -1;
    }
    double step = 0;
    if (goals && mission->cancelled_through < go.goal(goals - 1).sequence && there < 0.5) {
      const double wanted = go.goal(goals - 1).target.point.z;
      step = std::clamp(wanted - believed, -dt, dt);
      down_while_low += camera < 1.15 && step < 0 ? -step : 0;
      there = std::abs(wanted - believed) < 0.05 ? std::max(0.0, there) + dt : -1;
      if (there >= 0.5) {
        go.finish(goals - 1, go.kSucceeded, ending<GoTo>(mission_executor::FlightCode::OK));
      }
    }
    if (hold.goals() > holds) {
      holds = hold.goals();
      held = t + hold.goal(holds - 1).duration;
    } else if (holds && t >= held) {
      hold.finish(holds - 1, hold.kSucceeded, ending<Hold>(mission_executor::FlightCode::OK));
      held = 1e9;
    }
    const auto second = std::min(static_cast<size_t>(t), std::size(kError) - 1);
    believed += step;
    camera += step - kError[second] * dt;
    lowest = std::min(lowest, camera);
    if (camera <= 0.2) {
      break;  // on the pad
    }
    show();
    executor.spin_some();
    if (tree.tickExactlyOnce() == BT::NodeStatus::FAILURE) {
      ++attempts;
    }
    std::this_thread::sleep_for(10ms);
  }
  // PX4's height never recovers here, so each attempt sinks until two images stop it.
  EXPECT_GT(lowest, 0.9);
  EXPECT_LT(down_while_low, 0.2);
  EXPECT_GT(attempts, 1);
  tree.haltTree();
}

class DescentTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    tree.mission->min_height = 0.5;
    world.change([](auto & s) {
      s.x = 3;
      s.y = 2;
      s.list.targets.front().landing_watch = 17;
    });
    settle();
  }
  World world;
  StandInServer<GoTo> go{"flight/go_to", true, true};
  Tree tree{R"(<DescendToTarget target="1" continue_watch="17" land_height_m="0.65"/>)"};
};

TEST_F(DescentTest, ReplacesWithoutCancellingAndChecksTheFinalSpeedAndSighting)
{
  ASSERT_EQ(tree.tick(), BT::NodeStatus::RUNNING) << tree.why();
  ASSERT_TRUE(go.waitForGoals(1));
  EXPECT_EQ(go.goal(0).mission_id, "test");
  EXPECT_DOUBLE_EQ(go.goal(0).target.point.z, 2.15);
  world.change([](auto & s) {
    s.list.targets.front().place.x = 3.05;
    s.z = 1.3;
    s.list.targets.front().may_land = false;
    s.list.targets.front().code = Target::CODE_OUT_OF_RANGE;
  });
  settle();
  ASSERT_EQ(tree.tick(), BT::NodeStatus::RUNNING);
  ASSERT_TRUE(go.waitForGoals(2));
  EXPECT_EQ(go.goal(1).sequence, go.goal(0).sequence + 1);
  EXPECT_DOUBLE_EQ(go.goal(1).target.point.x, 3.05);
  EXPECT_DOUBLE_EQ(go.goal(1).target.point.z, 1.15);
  go.finish(0, go.kAborted, ending<GoTo>(mission_executor::FlightCode::REPLACED));
  world.change([](auto & s) {
    s.z = 1.2;
    s.speed = 0.3;
  });
  settle();
  EXPECT_EQ(tree.tick(), BT::NodeStatus::RUNNING) << tree.why();
  world.change([](auto & s) {
    s.speed = 0;
    s.odometry_ago = 1;
  });
  settle();
  EXPECT_EQ(tree.tick(), BT::NodeStatus::RUNNING);
  world.change([](auto & s) {
    s.odometry_ago = 0;
    s.seen_ago = 0.6;
  });
  std::this_thread::sleep_for(150ms);
  EXPECT_EQ(tree.tick(), BT::NodeStatus::RUNNING);
  world.change([](auto & s) { s.seen_ago = 0; });
  EXPECT_EQ(tree.run(), BT::NodeStatus::SUCCESS) << tree.why();
  EXPECT_EQ(tree.mission->cancelled_through, 0u);
  EXPECT_FALSE(go.cancelRequested(0));
}

TEST_F(DescentTest, NeverAsksForMoreSpeedThanTheMissionMayFly)
{
  struct Row
  {
    float sideways, climb, descent, asks_sideways, asks_vertical;
  };
  for (const auto & row :
       {Row{5, 2, 1.5, 1.5, 0.45}, Row{1, 2, 0.3, 1, 0.3}, Row{1, 0.2, 1.5, 1, 0.2}}) {
    SCOPED_TRACE(row.asks_vertical);
    world.change([&row](auto & s) {
      s.limits.min_height = 0.5;
      s.limits.max_horizontal_speed = row.sideways;
      s.limits.max_climb_speed = row.climb;
      s.limits.max_descent_speed = row.descent;
    });
    Tree begun{
      R"(<Sequence><BeginMission/><DescendToTarget target="1" continue_watch="17" land_height_m="0.65"/></Sequence>)"};
    const auto sent = go.goals();
    ASSERT_TRUE(eventually([&] {
      begun.tick();
      return go.goals() > sent;
    }))
      << begun.why();
    EXPECT_FLOAT_EQ(go.goal(sent).max_horizontal_speed, row.asks_sideways);
    EXPECT_FLOAT_EQ(go.goal(sent).max_vertical_speed, row.asks_vertical);
    begun.halt();
  }
}

TEST_F(DescentTest, FollowsTheVehiclesRulesNearTheGround)
{
  struct Case
  {
    double height, speed;
    float asks;
  };
  for (const auto & [low, speed, asks] :
       {Case{1.0, 0.3, 1.5f}, Case{2.5, 0.3, 0.3f}, Case{2.5, 3.0, 1.5f}}) {
    Tree tree{
      R"(<DescendToTarget target="1" continue_watch="17" land_height_m="0.65"/>)", {low, speed}};
    tree.mission->min_height = 0.5;
    const auto sent = go.goals();
    ASSERT_TRUE(eventually([&] {
      tree.tick();
      return go.goals() > sent;
    }))
      << tree.why();
    EXPECT_DOUBLE_EQ(go.goal(sent).target.point.z, 2.15);
    EXPECT_FLOAT_EQ(go.goal(sent).max_horizontal_speed, asks);
    tree.halt();
  }
}

TEST_F(DescentTest, FollowsThePadDownToTheMissionMinimumAndSettlesThere)
{
  world.change([](auto & s) {
    s.z = 0.8;
    s.list.targets.front().place.z = -0.05;
  });
  settle();
  ASSERT_EQ(tree.tick(), BT::NodeStatus::RUNNING);
  ASSERT_TRUE(go.waitForGoals(1));
  EXPECT_DOUBLE_EQ(go.goal(0).target.point.z, 0.60);
  world.change([](auto & s) {
    s.z = 0.55;
    s.speed = 0.3;
    s.list.targets.front().place.z = -0.75;
  });
  settle();
  ASSERT_EQ(tree.tick(), BT::NodeStatus::RUNNING);
  ASSERT_TRUE(go.waitForGoals(2));
  EXPECT_DOUBLE_EQ(go.goal(1).target.point.z, 0.5);
  // A height estimate that drifts up takes the pad with it. The stop must not stay behind, nearer the pad.
  world.change([](auto & s) { s.list.targets.front().place.z = 0; });
  settle();
  ASSERT_EQ(tree.tick(), BT::NodeStatus::RUNNING);
  ASSERT_TRUE(go.waitForGoals(3));
  EXPECT_DOUBLE_EQ(go.goal(2).target.point.z, 0.65);
  world.change([](auto & s) {
    s.speed = 0.25;
    s.list.targets.front().place.z = -0.5;
  });
  EXPECT_EQ(tree.run(), BT::NodeStatus::SUCCESS) << tree.why();
}

TEST_F(DescentTest, HandsOverFromALittleAboveTheStopWhenItComesNoLower)
{
  const auto run_at = [&](double z) {
    world.change([z](auto & s) { s.z = z; });
    settle();
    const auto start = std::chrono::steady_clock::now();
    auto status = tree.tick();
    while (status == BT::NodeStatus::RUNNING && std::chrono::steady_clock::now() - start < 3s) {
      std::this_thread::sleep_for(50ms);
      status = tree.tick();
    }
    return std::pair{status, std::chrono::steady_clock::now() - start};
  };
  ASSERT_EQ(run_at(1.45).first, BT::NodeStatus::RUNNING);  // 30 cm above the stop
  world.change([](auto & s) { s.z = 1.35; });
  settle();
  ASSERT_EQ(tree.tick(), BT::NodeStatus::RUNNING);
  std::this_thread::sleep_for(1200ms);
  ASSERT_EQ(tree.tick(), BT::NodeStatus::RUNNING);
  world.change([](auto & s) { s.seen_ago = 0.6; });
  settle();
  ASSERT_EQ(tree.tick(), BT::NodeStatus::RUNNING);  // a pause starts the wait again
  world.change([](auto & s) { s.seen_ago = 0; });
  const auto [status, took] = run_at(1.35);
  EXPECT_EQ(status, BT::NodeStatus::SUCCESS) << tree.why();
  EXPECT_GT(took, 1400ms);
}

TEST_F(DescentTest, NeverHandsOverFromMoreThanTheHighestStop)
{
  world.change([](auto & s) {
    s.z = 0.57;
    s.list.targets.front().place.z = -0.7;
  });
  settle();
  EXPECT_EQ(tree.tick(), BT::NodeStatus::RUNNING) << tree.why();  // 1.27 m above the pad
  world.change([](auto & s) { s.z = 0.53; });
  settle();
  EXPECT_EQ(tree.tick(), BT::NodeStatus::SUCCESS) << tree.why();
}

TEST_F(DescentTest, NeedsTheMissionMinimumBeforeSendingAnyGoal)
{
  tree.mission->min_height.reset();
  EXPECT_EQ(tree.tick(), BT::NodeStatus::FAILURE);
  EXPECT_NE(tree.why().find("BeginMission"), std::string::npos) << tree.why();
  EXPECT_EQ(go.goals(), 0u);
}

TEST_F(DescentTest, RefusesAsSoonAsTheStopIsTooHighAboveThePad)
{
  ASSERT_EQ(tree.tick(), BT::NodeStatus::RUNNING);
  ASSERT_TRUE(go.waitForGoals(1));
  world.change([](auto & s) { s.list.targets.front().place.z = -0.76; });
  settle();
  EXPECT_EQ(tree.tick(), BT::NodeStatus::FAILURE);
  EXPECT_NE(tree.why().find("1.25 m above the pad"), std::string::npos) << tree.why();
  EXPECT_EQ(go.goals(), 1u);
  EXPECT_EQ(tree.mission->cancelled_through, go.goal(0).sequence);
}

TEST_F(DescentTest, ABriefPauseSendsNothingAndAChangedWatchStopsTheLastGoal)
{
  ASSERT_EQ(tree.tick(), BT::NodeStatus::RUNNING);
  ASSERT_TRUE(go.waitForGoals(1));
  world.change([](auto & s) {
    auto & pad = s.list.targets.front();
    pad.may_land = false;
    pad.code = Target::CODE_NOT_WATCHED;
  });
  settle();
  EXPECT_EQ(tree.tick(), BT::NodeStatus::RUNNING);
  EXPECT_EQ(go.goals(), 1u);
  world.change([](auto & s) {
    auto & pad = s.list.targets.front();
    pad.may_land = true;
    pad.code = Target::CODE_OK;
    pad.landing_watch++;
    s.z = 1.2;
  });
  settle();
  EXPECT_EQ(tree.tick(), BT::NodeStatus::FAILURE);
  EXPECT_EQ(tree.mission->cancelled_through, go.goal(0).sequence);
}

TEST_F(DescentTest, ARefusedReplacementStopsTheDescent)
{
  ASSERT_EQ(tree.tick(), BT::NodeStatus::RUNNING);
  ASSERT_TRUE(go.waitForGoals(1));
  go.finish(
    0, go.kAborted, ending<GoTo>(mission_executor::FlightCode::PILOT_TOOK_OVER, "manual control"));
  settle();
  EXPECT_EQ(tree.tick(), BT::NodeStatus::FAILURE);
  EXPECT_EQ(tree.why(), "DescendToTarget failed: GoTo failed: manual control");
  tree.mission->failed(0, mission_executor::FlightCode::NOT_IN_CONTROL, "Hold failed");
  ASSERT_TRUE(tree.mission->cause);
  EXPECT_EQ(tree.mission->cause->code, mission_executor::FlightCode::PILOT_TOOK_OVER);
  EXPECT_EQ(tree.mission->cancelled_through, go.goal(0).sequence);
}

TEST_F(DescentTest, TiltedDescentCannotHideDriftOrUseAMissingAttitude)
{
  world.change([](auto & s) {
    s.z = 1.2;
    // At -20 degrees pitch, these body velocities mean 0.35 m/s sideways in map.
    s.qy = -0.173648;
    s.qw = 0.984808;
    s.speed = 0.175;
    s.vertical = -0.543;
  });
  settle();
  ASSERT_EQ(tree.tick(), BT::NodeStatus::RUNNING);
  ASSERT_TRUE(go.waitForGoals(1));
  for (double w : {0.0, std::numeric_limits<double>::quiet_NaN()}) {
    world.change([w](auto & s) {
      s.qy = s.speed = s.vertical = 0;
      s.qw = w;
    });
    std::this_thread::sleep_for(200ms);
    EXPECT_EQ(tree.tick(), BT::NodeStatus::RUNNING);
  }
  world.change([](auto & s) { s.qw = 1; });
  EXPECT_EQ(tree.run(), BT::NodeStatus::SUCCESS) << tree.why();
}

TEST_F(DescentTest, CorrectsAtTheStopAndRefusesIfStillTooFar)
{
  world.change([](auto & s) {
    s.z = 0.7;
    s.x = 3.26;
    s.list.targets.front().place.z = 0;
  });
  settle();
  ASSERT_EQ(tree.tick(), BT::NodeStatus::RUNNING);
  ASSERT_TRUE(go.waitForGoals(1));
  EXPECT_DOUBLE_EQ(go.goal(0).target.point.z, 0.65);
  EXPECT_LE(go.goal(0).max_horizontal_speed, 0.5);
  world.change([](auto & s) { s.list.targets.front().place.x = 3.04; });
  settle();
  ASSERT_EQ(tree.tick(), BT::NodeStatus::RUNNING);
  ASSERT_TRUE(go.waitForGoals(2));
  EXPECT_DOUBLE_EQ(go.goal(1).target.point.x, 3.04);
  EXPECT_DOUBLE_EQ(go.goal(1).target.point.z, 0.65);
  EXPECT_EQ(tree.run(), BT::NodeStatus::FAILURE);
  EXPECT_NE(tree.why().find("settle"), std::string::npos) << tree.why();
}

TEST_F(DescentTest, LeavingTheBandOrPausingRestartsTheWait)
{
  for (bool pause : {false, true}) {
    world.change([](auto & s) {
      s.z = 1.2;
      s.speed = 0.3;
    });
    settle();
    ASSERT_EQ(tree.tick(), BT::NodeStatus::RUNNING);
    world.change([pause](auto & s) {
      if (pause) {
        s.seen_ago = 0.6;
      } else {
        s.z = 1.5;
      }
    });
    settle();
    ASSERT_EQ(tree.tick(), BT::NodeStatus::RUNNING);
    std::this_thread::sleep_for(1600ms);
    world.change([](auto & s) {
      s.z = 1.2;
      s.seen_ago = 0;
    });
    settle();
    ASSERT_EQ(tree.tick(), BT::NodeStatus::RUNNING) << tree.why();
    world.change([](auto & s) { s.speed = 0; });
    ASSERT_EQ(tree.run(), BT::NodeStatus::SUCCESS) << tree.why();
  }
}

TEST_F(DescentTest, LosingTheListAfterSendingAGoalFailsImmediately)
{
  ASSERT_EQ(tree.tick(), BT::NodeStatus::RUNNING);
  ASSERT_TRUE(go.waitForGoals(1));
  world.change([](auto & s) { s.list.mission_id.clear(); });
  std::this_thread::sleep_for(200ms);
  EXPECT_EQ(tree.tick(), BT::NodeStatus::FAILURE);
  EXPECT_EQ(tree.mission->cancelled_through, go.goal(0).sequence);
}

TEST_F(DescentTest, HaltingAnActiveGoalAndRetryingIgnoresItsLateResult)
{
  ASSERT_EQ(tree.tick(), BT::NodeStatus::RUNNING);
  ASSERT_TRUE(go.waitForGoals(1));
  ASSERT_TRUE(eventually([&] { return go.resultRequested(0); }));
  tree.halt();
  EXPECT_EQ(tree.mission->cancelled_through, go.goal(0).sequence);
  ASSERT_EQ(tree.tick(), BT::NodeStatus::RUNNING);
  ASSERT_TRUE(go.waitForGoals(2));
  EXPECT_GT(go.goal(1).sequence, go.goal(0).sequence);
  go.finish(0, go.kAborted, ending<GoTo>(mission_executor::FlightCode::TIMEOUT));
  world.change([](auto & s) { s.z = 1.2; });
  settle();
  EXPECT_EQ(tree.tick(), BT::NodeStatus::SUCCESS) << tree.why();
}

TEST_F(DescentTest, HaltCoversAPendingGoalOnTheConfiguredServer)
{
  StandInServer<GoTo> other("other_go_to", false, true);
  Tree pending(
    R"(<DescendToTarget action_name="other_go_to" target="1" continue_watch="17" land_height_m="0.65"/>)");
  pending.mission->min_height = 0.5;
  settle();
  ASSERT_EQ(pending.tick(), BT::NodeStatus::RUNNING);
  ASSERT_TRUE(other.waitForGoals(1));
  pending.halt();
  EXPECT_EQ(pending.mission->cancelled_through, other.goal(0).sequence);
  other.answer(0, true);
  EXPECT_TRUE(eventually([&] { return other.resultRequested(0); }));
  EXPECT_EQ(go.goals(), 0u);
}

TEST_F(DescentTest, FailsAfter18SecondsOfDescent)
{
  const auto begin = std::chrono::steady_clock::now();
  auto status = tree.tick();
  while (status == BT::NodeStatus::RUNNING && std::chrono::steady_clock::now() - begin < 22s) {
    std::this_thread::sleep_for(50ms);
    status = tree.tick();
  }
  EXPECT_EQ(status, BT::NodeStatus::FAILURE);
  EXPECT_NE(tree.why().find("longer than 18 s"), std::string::npos) << tree.why();
  EXPECT_GT(std::chrono::steady_clock::now() - begin, 17500ms);
}

TEST_F(DescentTest, APauseThatLastsEndsTheDescent)
{
  ASSERT_EQ(tree.tick(), BT::NodeStatus::RUNNING);
  world.change([](auto & s) { s.seen_ago = 0.6; });
  settle();
  const auto begin = std::chrono::steady_clock::now();
  EXPECT_EQ(tree.run(), BT::NodeStatus::FAILURE);
  EXPECT_NE(tree.why().find("no fresh permitted sighting"), std::string::npos) << tree.why();
  EXPECT_GT(std::chrono::steady_clock::now() - begin, 1200ms);
}

TEST_F(DescentTest, AGoToThatNobodyAnswersEndsTheDescent)
{
  StandInServer<GoTo> mute("mute_go_to", false, true);
  Tree asking(
    R"(<DescendToTarget action_name="mute_go_to" target="1" continue_watch="17" land_height_m="0.65"/>)");
  asking.mission->min_height = 0.5;
  settle();
  ASSERT_EQ(asking.tick(), BT::NodeStatus::RUNNING) << asking.why();
  ASSERT_TRUE(mute.waitForGoals(1));
  EXPECT_EQ(asking.run(), BT::NodeStatus::FAILURE);
  EXPECT_NE(asking.why().find("did not answer"), std::string::npos) << asking.why();
  EXPECT_EQ(asking.mission->cancelled_through, mute.goal(0).sequence);
}

TEST_F(DescentTest, AGoToThatRosRefusesEndsTheDescent)
{
  StandInServer<GoTo> refusing("refusing_go_to", false, true);
  Tree asking(
    R"(<DescendToTarget action_name="refusing_go_to" target="1" continue_watch="17" land_height_m="0.65"/>)");
  asking.mission->min_height = 0.5;
  settle();
  ASSERT_EQ(asking.tick(), BT::NodeStatus::RUNNING) << asking.why();
  ASSERT_TRUE(refusing.waitForGoals(1));
  refusing.answer(0, false);
  EXPECT_EQ(asking.run(), BT::NodeStatus::FAILURE);
  EXPECT_EQ(asking.why(), "DescendToTarget failed: GoTo failed");
}

TEST_F(DescentTest, AGoToThatEndsNormallyIsNoFailure)
{
  ASSERT_EQ(tree.tick(), BT::NodeStatus::RUNNING);
  ASSERT_TRUE(go.waitForGoals(1));
  go.finish(0, go.kSucceeded, ending<GoTo>(mission_executor::FlightCode::OK));
  settle();
  EXPECT_EQ(tree.tick(), BT::NodeStatus::RUNNING) << tree.why();
  world.change([](auto & s) { s.z = 1.2; });
  EXPECT_EQ(tree.run(), BT::NodeStatus::SUCCESS) << tree.why();
}

TEST_F(DescentTest, NeedsARecentPositionOfTheDrone)
{
  world.change([](auto & s) { s.pose_ago = 0.6; });
  settle();
  EXPECT_EQ(tree.tick(), BT::NodeStatus::FAILURE);
  EXPECT_NE(tree.why().find("no recent position"), std::string::npos) << tree.why();
  EXPECT_EQ(go.goals(), 0u);

  world.change([](auto & s) { s.pose_sends = false; });
  Tree unplaced(R"(<DescendToTarget target="1" continue_watch="17" land_height_m="0.65"/>)");
  unplaced.mission->min_height = 0.5;
  settle();
  EXPECT_EQ(unplaced.tick(), BT::NodeStatus::FAILURE);
  EXPECT_NE(unplaced.why().find("no recent position"), std::string::npos) << unplaced.why();
  EXPECT_EQ(go.goals(), 0u);
}

TEST_F(DescentTest, ADroneBelowThePadDoesNotDescend)
{
  world.change([](auto & s) { s.z = 0.4; });  // the pad is at 0.5 m
  settle();
  EXPECT_EQ(tree.tick(), BT::NodeStatus::FAILURE);
  EXPECT_NE(tree.why().find("above the target"), std::string::npos) << tree.why();
  EXPECT_EQ(go.goals(), 0u);
}

TEST_F(DescentTest, RefusesSettingsOutsideTheirRange)
{
  for (const std::string settings :
       {R"(continue_watch="17" land_height_m="0.59")",
        R"(continue_watch="17" land_height_m="1.26")", R"(continue_watch="17" land_height_m="nan")",
        R"(continue_watch="0" land_height_m="0.65")", R"(land_height_m="0.65")",
        R"(continue_watch="17")"}) {
    Tree wrong(R"(<DescendToTarget target="1" )" + settings + "/>");
    wrong.mission->min_height = 0.5;
    settle();
    EXPECT_EQ(wrong.tick(), BT::NodeStatus::FAILURE) << settings;
    EXPECT_NE(wrong.why().find("between 0.6 and 1.25"), std::string::npos)
      << settings << ": " << wrong.why();
  }
  EXPECT_EQ(go.goals(), 0u);
  for (const std::string height : {"0.6", "1.25"}) {  // the limits themselves are inside
    Tree right(
      R"(<DescendToTarget target="1" continue_watch="17" land_height_m=")" + height + R"("/>)");
    right.mission->min_height = 0.5;
    settle();
    EXPECT_EQ(right.tick(), BT::NodeStatus::RUNNING) << height << ": " << right.why();
    right.halt();
  }
}

std::string search(const std::string & area, const std::string & options = "")
{
  return "<SearchArea " + area + " " + options +
         R"( x="{x}" y="{y}" count="{@count}" stopped_early="{@early}">
             <GoTo frame="mission" x="{x}" y="{y}" z="3"/>
             <Hold duration="1"/>
           </SearchArea>)";
}

const std::string kRough = R"(min_x="0" max_x="5" min_y="-2" max_y="4" spacing="3" along="x")";

class SearchAreaTest : public ::testing::Test
{
protected:
  void fly(Tree & tree, const std::vector<std::pair<double, double>> & ends)
  {
    settle();
    for (size_t i = 0; i < ends.size(); ++i) {
      ASSERT_TRUE(
        eventually([&] { return tree.tick() != BT::NodeStatus::RUNNING || go.goals() > i; }));
      ASSERT_EQ(go.goals(), i + 1) << tree.why();
      const auto target = go.goal(i).target;
      EXPECT_EQ(target.header.frame_id, "mission");
      EXPECT_DOUBLE_EQ(target.point.x, ends[i].first);
      EXPECT_DOUBLE_EQ(target.point.y, ends[i].second);
      EXPECT_DOUBLE_EQ(target.point.z, 3);
      go.finish(i, go.kSucceeded);
    }
    EXPECT_EQ(tree.run(), BT::NodeStatus::SUCCESS) << tree.why();
    EXPECT_EQ(go.goals(), ends.size());
    EXPECT_EQ(hold.goals(), 0u);
    EXPECT_FALSE(tree.board->get<bool>("early"));
  }

  World world;
  StandInServer<GoTo> go{"flight/go_to", true, true};
  StandInServer<Hold> hold{"flight/hold", true, true};
};

TEST_F(SearchAreaTest, DefaultFliesAllTheRoughLanesEvenWithTwoPads)
{
  Tree tree(search(kRough));
  fly(tree, {{0, -2}, {5, -2}, {5, 1}, {0, 1}, {0, 4}, {5, 4}});
  EXPECT_EQ(tree.board->get<int>("count"), 2);
}

TEST_F(SearchAreaTest, FromNorthEastAlongTheLongSideStaysInside)
{
  world.change([](auto & s) {
    s.x = 9;
    s.y = 10;
  });
  Tree tree(search(R"(min_x="-2" max_x="2" min_y="1" max_y="8" spacing="3")"));
  fly(tree, {{2, 8}, {2, 1}, {-1, 1}, {-1, 8}});
}

TEST_F(SearchAreaTest, ShowsTheAreaAndTheLanesItFliesAlsoToALateProgram)
{
  world.change([](auto & s) {
    s.x = 9;
    s.y = 10;
  });
  const std::vector<std::pair<double, double>> ends{{2, 8}, {2, 1}, {-1, 1}, {-1, 8}};
  Tree tree(search(R"(min_x="-2" max_x="2" min_y="1" max_y="8" spacing="3")"));
  fly(tree, ends);
  geometry_msgs::msg::PolygonStamped area;
  nav_msgs::msg::Path lanes;
  auto node = std::make_shared<rclcpp::Node>("viewer");
  const auto qos = rclcpp::QoS(1).transient_local();
  auto a = node->create_subscription<geometry_msgs::msg::PolygonStamped>(
    "search/area", qos, [&](const geometry_msgs::msg::PolygonStamped & msg) { area = msg; });
  auto l = node->create_subscription<nav_msgs::msg::Path>(
    "search/lanes", qos, [&](const nav_msgs::msg::Path & msg) { lanes = msg; });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  ASSERT_TRUE(eventually([&] {
    executor.spin_some();
    return !area.polygon.points.empty() && !lanes.poses.empty();
  }));
  EXPECT_EQ(area.header.frame_id, "mission");
  EXPECT_EQ(area.polygon.points.size(), 4u);
  EXPECT_FLOAT_EQ(area.polygon.points[2].x, 2);
  EXPECT_FLOAT_EQ(area.polygon.points[2].y, 8);
  EXPECT_EQ(lanes.header.frame_id, "mission");
  ASSERT_EQ(lanes.poses.size(), ends.size());
  for (size_t i = 0; i < ends.size(); ++i) {
    EXPECT_DOUBLE_EQ(lanes.poses[i].pose.position.x, ends[i].first);
    EXPECT_DOUBLE_EQ(lanes.poses[i].pose.position.y, ends[i].second);
  }
}

TEST_F(SearchAreaTest, AnAbsurdlySmallSpacingDoesNotFillTheMemory)
{
  Tree tree(search(R"(min_x="0" max_x="5" min_y="0" max_y="100" spacing="1e-9")"));
  settle();
  EXPECT_TRUE(eventually([&] { return tree.tick() != BT::NodeStatus::RUNNING || go.goals() > 0; }));
  EXPECT_EQ(go.goals(), 1u) << tree.why();
  tree.halt();
}

TEST_F(SearchAreaTest, NarrowAreaOneLaneAndNothingFound)
{
  world.change([](auto & s) { s.list.targets.clear(); });
  Tree tree(
    search(R"(min_x="1" max_x="9" min_y="-2" max_y="-1" spacing="2")", R"(stop_early="true")"));
  fly(tree, {{1, -1}, {9, -1}});
  EXPECT_EQ(tree.board->get<int>("count"), 0);
}

TEST_F(SearchAreaTest, LastLaneCountsDespiteRounding)
{
  Tree tree(search(R"(min_x="0" max_x="5" min_y="0" max_y="0.3" spacing="0.1")"));
  const double three = 0.1 * 3;
  fly(tree, {{0, 0}, {5, 0}, {5, 0.1}, {0, 0.1}, {0, 0.2}, {5, 0.2}, {5, three}, {0, three}});
}

TEST_F(SearchAreaTest, AShortSilenceOfTheMapStopsNoLegAndALongOneDoes)
{
  Tree tree(search(kRough));
  settle();
  ASSERT_EQ(tree.tick(), BT::NodeStatus::RUNNING);
  ASSERT_TRUE(go.waitForGoals(1));
  world.change([](auto & s) { s.map_sends = false; });
  const auto begin = std::chrono::steady_clock::now();
  const auto since = [&] { return std::chrono::steady_clock::now() - begin; };
  while (since() < 1400ms) {
    ASSERT_EQ(tree.tick(), BT::NodeStatus::RUNNING) << tree.why();
    std::this_thread::sleep_for(20ms);
  }
  world.change([](auto & s) { s.map_sends = true; });
  settle();
  ASSERT_EQ(tree.tick(), BT::NodeStatus::RUNNING) << tree.why();
  EXPECT_EQ(tree.mission->cancelled_through, 0u);
  world.change([](auto & s) { s.map_sends = false; });
  EXPECT_EQ(tree.run(), BT::NodeStatus::FAILURE);
  EXPECT_NE(tree.why().find("sent nothing"), std::string::npos) << tree.why();
  EXPECT_EQ(tree.mission->cancelled_through, go.goal(0).sequence);
}

TEST_F(SearchAreaTest, EnoughBeforeTheFirstLeg)
{
  Tree tree(search(kRough, R"(stop_early="true" target_count="2")"));
  settle();
  EXPECT_EQ(tree.run(), BT::NodeStatus::SUCCESS) << tree.why();
  EXPECT_EQ(go.goals(), 0u);
  EXPECT_EQ(hold.goals(), 0u);
  EXPECT_TRUE(tree.board->get<bool>("early"));
  EXPECT_EQ(tree.board->get<int>("count"), 2);
}

TEST_F(SearchAreaTest, CountsOnlyUnmarkedAndWaitsForBraking)
{
  world.change([](auto & s) {
    s.list.targets[0].mark = Target::MARK_VISITED;
    s.list.targets[1].mark = Target::MARK_SKIPPED;
    s.list.targets.push_back(pad(3, 2));
  });
  Tree tree(search(kRough, R"(stop_early="true" target_count="2")"));
  settle();
  ASSERT_EQ(tree.tick(), BT::NodeStatus::RUNNING);
  ASSERT_TRUE(go.waitForGoals(1));
  world.change([](auto & s) {
    s.list.targets.push_back(pad(4, 3));
    s.list.targets.back().may_land = false;
  });
  settle();
  ASSERT_EQ(tree.tick(), BT::NodeStatus::RUNNING);
  ASSERT_TRUE(hold.waitForGoals(1));
  EXPECT_EQ(tree.mission->cancelled_through, go.goal(0).sequence);
  EXPECT_GT(hold.goal(0).sequence, go.goal(0).sequence);
  EXPECT_EQ(tree.tick(), BT::NodeStatus::RUNNING);
  hold.finish(0, hold.kSucceeded);
  EXPECT_EQ(tree.run(), BT::NodeStatus::SUCCESS) << tree.why();
  EXPECT_EQ(go.goals(), 1u);
  EXPECT_TRUE(tree.board->get<bool>("early"));
  EXPECT_EQ(tree.board->get<int>("count"), 2);
}

TEST_F(SearchAreaTest, UnusableMapStopsARunningLegAndNamesTheCause)
{
  Tree tree(search(kRough));
  settle();
  ASSERT_EQ(tree.tick(), BT::NodeStatus::RUNNING);
  ASSERT_TRUE(go.waitForGoals(1));
  world.change([](auto & s) {
    s.list.usable = false;
    s.list.reason = "map restarted";
  });
  settle();
  EXPECT_EQ(tree.run(), BT::NodeStatus::FAILURE);
  EXPECT_NE(tree.why().find("map restarted"), std::string::npos) << tree.why();
  EXPECT_EQ(tree.mission->cancelled_through, go.goal(0).sequence);
}

TEST_F(SearchAreaTest, FailedLegIsNotAnEarlySuccess)
{
  Tree tree(search(kRough));
  settle();
  ASSERT_EQ(tree.tick(), BT::NodeStatus::RUNNING);
  ASSERT_TRUE(go.waitForGoals(1));
  GoTo::Result failure;
  failure.code = mission_executor::FlightCode::TIMEOUT;
  failure.message = "leg timed out";
  go.finish(0, go.kAborted, failure);
  EXPECT_EQ(tree.run(), BT::NodeStatus::FAILURE);
  EXPECT_NE(tree.why().find("leg timed out"), std::string::npos) << tree.why();
  EXPECT_EQ(go.goals(), 1u);
}

}  // namespace
