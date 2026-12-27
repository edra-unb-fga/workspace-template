#include <gtest/gtest.h>

#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include <behaviortree_ros2/bt_utils.hpp>
#include <rclcpp/rclcpp.hpp>

#include "mission_executor/mission_loader.hpp"
#include "test_support.hpp"

namespace
{

std::string root(const std::string & content)
{
  return "<root BTCPP_format=\"4\">\n" + content + "\n</root>\n";
}

// A file with one tree. Its body starts in line 3.
std::string tree(const std::string & id, const std::string & body)
{
  return root("<BehaviorTree ID=\"" + id + "\">\n" + body + "\n</BehaviorTree>");
}

// The package `places` has a subtree Search and two nodes. The package `team` flies the mission
// Patrol, and is empty unless a test adds something.
class MissionLoaderTest : public ::testing::Test
{
protected:
  MissionLoaderTest()
  {
    workspace.plugin("places", PLACE_PLUGIN);
    workspace.tree(
      "places", "search.xml", tree("Search", R"(<FindPlace height="{height}" place="{found}"/>)"));
  }

  // The mistakes in the mission, or nothing.
  std::string load(const std::vector<std::string> & packages)
  {
    BT::BehaviorTreeFactory factory;
    BT::RosNodeParams params(node);
    try {
      mission_executor::MissionLoader loader(packages, "Patrol", factory, params);
      loader.registerTrees(factory);
      loader.check(factory, [](BT::Blackboard & board) {
        board.set("takeoff_m", 2.0);
        board.set("word", std::string("soon"));
        board.set("with_unit", std::string("3 s"));
        board.set("not_a_number", std::nan(""));
        board.set("no_limit", std::numeric_limits<double>::infinity());
        board.set("yes", true);
      });
    } catch (const mission_executor::MissionError & error) {
      return error.what();
    }
    return "";
  }
  std::string loadPatrol(const std::string & body)
  {
    workspace.tree("team", "patrol.xml", tree("Patrol", body));
    return load({"team", "places"});
  }

  Workspace workspace;
  rclcpp::Node::SharedPtr node = std::make_shared<rclcpp::Node>("loader_test");
};

const char * const kSearch = R"(<SubTree ID="Search" height="{takeoff_m}" found="{place}"/>)";

}  // namespace

// ---- Why the loader does not use the directory loading of BehaviorTree.ROS2. ----

TEST_F(MissionLoaderTest, UpstreamLetsTheLastTreeWinAndSkipsWhatFails)
{
  workspace.tree("first", "same.xml", tree("Same", "<AlwaysSuccess/>"));
  workspace.tree("second", "same.xml", tree("Same", "<AlwaysFailure/>"));
  workspace.tree("second", "broken.xml", tree("Broken", "<NoSuchNode/>"));
  workspace.plugin("second", PLACE_PLUGIN);
  bt_server::Params params;
  params.ros_plugins_timeout = 1000;
  params.behavior_trees = {"first/trees", "second/trees"};
  params.plugins = {"places/plugins", "second/plugins"};
  BT::BehaviorTreeFactory factory;
  EXPECT_NO_THROW(BT::RegisterPlugins(params, factory, node));
  EXPECT_NO_THROW(BT::RegisterBehaviorTrees(params, factory, node));
  EXPECT_EQ(factory.registeredBehaviorTrees(), std::vector<std::string>{"Same"});
  EXPECT_EQ(factory.createTree("Same").tickOnce(), BT::NodeStatus::FAILURE);
}

// ---- Packages ----

TEST_F(MissionLoaderTest, SubtreeAndNodeOfAnotherPackage)
{
  EXPECT_EQ(
    loadPatrol(
      std::string("<Sequence>") + kSearch +
      R"(<IsPlace place="{place}" expected="102"/></Sequence>)"),
    "");
}

TEST_F(MissionLoaderTest, UndeclaredPackageIsNamed)
{
  workspace.tree(
    "team", "patrol.xml",
    tree(
      "Patrol",
      "<Sequence>\n<SubTree ID=\"Search\"/>\n\n<!-- a comment "
      "-->\n<IsPlace/>\n<Nowhere/>\n</Sequence>"));
  EXPECT_EQ(
    load({"team"}),
    "team/trees/patrol.xml:4: tree Search is in no package of this mission; places has it: add "
    "that package to `packages`\n"
    "team/trees/patrol.xml:7: node IsPlace is in no package of this mission; places has it: add "
    "that package to `packages`\n"
    "team/trees/patrol.xml:8: node Nowhere is in no package of this mission; no installed package "
    "has it");
}

TEST_F(MissionLoaderTest, SharedTreeThatNeedsAThirdPackageIsNamed)
{
  workspace.tree("shared", "again.xml", tree("Again", R"(<SubTree ID="Search" height="1"/>)"));
  workspace.tree("team", "patrol.xml", tree("Patrol", R"(<SubTree ID="Again"/>)"));
  EXPECT_EQ(
    load({"team", "shared"}),
    "shared/trees/again.xml:3: tree Search is in no package of this mission; places has it: add "
    "that package to `packages`");
  EXPECT_EQ(load({"team", "shared", "places"}), "");
}

TEST_F(MissionLoaderTest, PackageThatIsNotInstalledOrHasNothing)
{
  workspace.tree("team", "patrol.xml", tree("Patrol", "<AlwaysSuccess/>"));
  workspace.package("empty");
  EXPECT_EQ(
    load({"team", "absent", "empty"}),
    "package absent is not installed\n"
    "package empty has neither trees (share/empty/trees/*.xml) nor nodes "
    "(share/empty/plugins/*.so)");
}

TEST_F(MissionLoaderTest, PackageWithOnlyNodesOrOnlyTrees)
{
  workspace.plugin("nodes_only", PLACE_PLUGIN);
  workspace.tree("trees_only", "wait.xml", tree("Pause", R"(<Wait seconds="1"/>)"));
  workspace.tree(
    "team", "patrol.xml",
    tree(
      "Patrol", R"(<Sequence><SubTree ID="Pause"/><IsPlace place="1" expected="1"/></Sequence>)"));
  EXPECT_EQ(load({"team", "nodes_only", "trees_only"}), "");
}

TEST_F(MissionLoaderTest, OnlyFilesThatTheMissionUsesNeedTheirPackages)
{
  workspace.tree("team", "other.xml", tree("Other", R"(<SubTree ID="Search" height="1"/>)"));
  workspace.tree("team", "patrol.xml", tree("Patrol", "<AlwaysSuccess/>"));
  EXPECT_EQ(load({"team"}), "");
}

TEST_F(MissionLoaderTest, UnusedFileMayIncludeWhatIsNotThere)
{
  workspace.tree(
    "places", "other.xml",
    root(
      "<include ros_pkg=\"absent\" path=\"a.xml\"/><include path=\"none.xml\"/>"
      "<BehaviorTree ID=\"Other\"><AlwaysSuccess/></BehaviorTree>"));
  EXPECT_EQ(loadPatrol(kSearch), "");
}

TEST_F(MissionLoaderTest, MissionMustBeInItsOwnPackage)
{
  workspace.tree("team", "other.xml", tree("Other", "<AlwaysSuccess/>"));
  EXPECT_EQ(load({"team"}), "tree Patrol is not in team/trees; no installed package has it");
  workspace.tree("shared", "patrol.xml", tree("Patrol", "<AlwaysSuccess/>"));
  EXPECT_NE(load({"team"}).find("shared has it"), std::string::npos);
  EXPECT_EQ(
    load({"team", "shared"}),
    "shared/trees/patrol.xml:2: tree Patrol is not in team, the mission's own package; call it "
    "from a tree there with <SubTree ID=\"Patrol\"/>");
}

// ---- Two things with one name ----

TEST_F(MissionLoaderTest, TreeInTwoPackages)
{
  workspace.tree("team", "copy.xml", tree("Search", "<AlwaysSuccess/>"));
  EXPECT_EQ(
    loadPatrol(kSearch), "places/trees/search.xml:2: tree Search is also in team/trees/copy.xml:2");
}

TEST_F(MissionLoaderTest, TreeTwiceInOneFile)
{
  const std::string one = "<BehaviorTree ID=\"Patrol\"><AlwaysSuccess/></BehaviorTree>";
  workspace.tree("team", "patrol.xml", root(one + "\n" + one));
  EXPECT_EQ(
    load({"team"}), "team/trees/patrol.xml:3: tree Patrol is also in team/trees/patrol.xml:2");
}

TEST_F(MissionLoaderTest, NodeInTwoPackages)
{
  workspace.plugin("team", PLACE_PLUGIN, "libteam.so");
  EXPECT_EQ(
    loadPatrol(kSearch),
    "places/plugins/libplace_nodes.so: node FindPlace is also in team/plugins/libteam.so\n"
    "places/plugins/libplace_nodes.so: node IsPlace is also in team/plugins/libteam.so");
}

TEST_F(MissionLoaderTest, NodeOfTheExecutor)
{
  workspace.plugin("team", MISSION_PLUGIN);
  EXPECT_NE(
    loadPatrol(kSearch).find(
      "mission_executor/plugins/libmission_nodes.so: node Wait is also in "
      "team/plugins/libmission_nodes.so"),
    std::string::npos);
}

TEST_F(MissionLoaderTest, TreeWithTheNameOfANode)
{
  workspace.tree("places", "is_place.xml", tree("IsPlace", "<AlwaysSuccess/>"));
  workspace.tree("team", "inverter.xml", tree("Inverter", "<AlwaysSuccess/>"));
  EXPECT_EQ(
    loadPatrol(kSearch),
    "team/trees/inverter.xml:2: tree Inverter has the name of a node in BehaviorTree.CPP\n"
    "places/trees/is_place.xml:2: tree IsPlace has the name of a node in "
    "places/plugins/libplace_nodes.so");
}

// ---- Included files ----

TEST_F(MissionLoaderTest, IncludedFileOfADeclaredPackage)
{
  workspace.tree("places", "more/deep.xml", tree("Deep", "<IsPlace place=\"1\" expected=\"1\"/>"));
  const std::string patrol = R"(<BehaviorTree ID="Patrol"><SubTree ID="Deep"/></BehaviorTree>)";
  for (const std::string include :
       {R"(<include ros_pkg="places" path="trees/more/deep.xml"/>)",
        R"(<include path="../../places/trees/more/deep.xml"/>)"}) {
    workspace.tree("team", "patrol.xml", root(include + patrol));
    EXPECT_EQ(load({"team", "places"}), "");
    EXPECT_NE(
      load({"team"}).find(
        "deep.xml is in places, which the mission does not declare: add that package to "
        "`packages`"),
      std::string::npos)
      << load({"team"});
    EXPECT_EQ(load({"team"}).rfind("team/trees/patrol.xml:2: ", 0), 0u);
  }
}

TEST_F(MissionLoaderTest, TreeInAnIncludedFileHasTheNameOfAnother)
{
  workspace.tree("team", "more/search.xml", tree("Search", "<AlwaysSuccess/>"));
  workspace.tree(
    "team", "patrol.xml",
    root(
      R"(<include path="more/search.xml"/><BehaviorTree ID="Patrol"><SubTree ID="Search"/></BehaviorTree>)"));
  EXPECT_EQ(
    load({"team", "places"}),
    "places/trees/search.xml:2: tree Search is also in team/trees/more/search.xml:2");
}

TEST_F(MissionLoaderTest, IncludeThatLeadsNowhere)
{
  workspace.tree(
    "team", "patrol.xml",
    root(
      "<include path=\"none.xml\"/>\n<include path=\"/etc/passwd\"/>\n"
      "<include ros_pkg=\"absent\" path=\"a.xml\"/>\n"
      "<BehaviorTree ID=\"Patrol\"><AlwaysSuccess/></BehaviorTree>"));
  EXPECT_EQ(
    load({"team"}),
    "team/trees/patrol.xml:2: included file 'none.xml' does not exist\n"
    "team/trees/patrol.xml:3: included file /etc/passwd is not in a package\n"
    "team/trees/patrol.xml:4: package absent is not installed");
}

// ---- Missing inputs ----

TEST_F(MissionLoaderTest, SubtreeIsCalledWithoutAnInput)
{
  EXPECT_EQ(
    loadPatrol("<SubTree ID=\"Search\"/>"),
    "team/trees/patrol.xml:3: subtree Search is called without height, which FindPlace in "
    "places/trees/search.xml:3 needs");
  EXPECT_EQ(loadPatrol("<SubTree ID=\"Search\" height=\"3\"/>"), "");
}

TEST_F(MissionLoaderTest, SubtreeGetsAValueThatNobodySets)
{
  EXPECT_EQ(
    loadPatrol("<SubTree ID=\"Search\" height=\"{takeof_m}\"/>"),
    "team/trees/patrol.xml:3: {takeof_m} is never set, but FindPlace in "
    "places/trees/search.xml:3 needs it: it is not a parameter of the mission, and no node writes "
    "it");
}

TEST_F(MissionLoaderTest, InputIsMissingInTheMiddle)
{
  workspace.tree(
    "places", "outer.xml", tree("Outer", "<SubTree ID=\"Middle\" depth=\"{takeoff_m}\"/>"));
  workspace.tree(
    "places", "middle.xml", tree("Middle", "<SubTree ID=\"Search\" height=\"{level}\"/>"));
  EXPECT_EQ(
    loadPatrol("<SubTree ID=\"Outer\" takeoff_m=\"1\"/>"),
    "places/trees/outer.xml:3: subtree Middle is called without level, which FindPlace in "
    "places/trees/search.xml:3 needs");
}

TEST_F(MissionLoaderTest, AutoremapPassesWhatTheCallerHas)
{
  workspace.tree(
    "places", "climb.xml",
    tree("Climb", "<FindPlace height=\"{takeoff_m}\" place=\"{ignored}\"/>"));
  EXPECT_EQ(loadPatrol("<SubTree ID=\"Climb\" _autoremap=\"true\"/>"), "");
  EXPECT_EQ(
    loadPatrol("<SubTree ID=\"Search\" _autoremap=\"true\"/>"),
    "team/trees/patrol.xml:3: {height} is never set, but FindPlace in places/trees/search.xml:3 "
    "needs it: it is not a parameter of the mission, and no node writes it");
}

TEST_F(MissionLoaderTest, ScriptsReadAndSetValues)
{
  EXPECT_EQ(
    loadPatrol(
      "<Sequence><Script code=\"n := 0; ok := 'it is n' != 'm'\"/>"
      "<Script code=\"n += 1; n = n + 2e3\"/><AlwaysSuccess _skipIf=\"ok == false\"/></Sequence>"),
    "");
  for (const std::string body :
       {R"(<Script code="n = 1"/>)", R"(<Script code="n += 1"/>)", R"(<Script code="m := n"/>)",
        R"(<ScriptCondition code="n == 1"/>)", R"(<AlwaysSuccess _skipIf="n == 1"/>)",
        R"(<AlwaysSuccess _onSuccess="m := n"/>)",
        R"(<Precondition if="n &gt; 1" else="FAILURE"><AlwaysSuccess/></Precondition>)",
        R"(<SetBlackboard output_key="m" value="{n}"/>)"}) {
    EXPECT_EQ(loadPatrol(body).rfind("team/trees/patrol.xml:3: {n} is never set", 0), 0u)
      << body << "\n"
      << loadPatrol(body);
  }
  EXPECT_EQ(
    loadPatrol(
      R"(<Sequence><SetBlackboard output_key="m" value="1"/><Wait seconds="{m}"/></Sequence>)"),
    "");
}

TEST_F(MissionLoaderTest, DeclaredInputIsMissing)
{
  // The tree itself never uses it, but its author says that callers must give it.
  workspace.tree(
    "places", "land.xml",
    root(
      "<BehaviorTree ID=\"Pause\"><AlwaysSuccess/></BehaviorTree>\n"
      "<TreeNodesModel><SubTree ID=\"Pause\"><input_port "
      "name=\"time\"/></SubTree></TreeNodesModel>"));
  EXPECT_EQ(
    loadPatrol("<SubTree ID=\"Pause\"/>"),
    "team/trees/patrol.xml:2: In the <TreeNodesModel> the <Subtree ID=\"Pause\"> is defining a "
    "mandatory port called [time], but you are not remapping it");
}

TEST_F(MissionLoaderTest, OurOwnNodesNeedTheirValues)
{
  const std::string line = "team/trees/patrol.xml:3: ";
  EXPECT_EQ(loadPatrol("<Wait/>"), line + "Wait needs a value for seconds");
  EXPECT_EQ(loadPatrol("<Wait seconds=\"\"/>").rfind("team/trees/patrol.xml:", 0), 0u);
  EXPECT_EQ(
    loadPatrol("<TimeLimit><AlwaysSuccess/></TimeLimit>"),
    line + "TimeLimit needs a value for seconds");
  EXPECT_EQ(loadPatrol("<Takeoff/>"), line + "Takeoff needs a value for height");
  EXPECT_EQ(
    loadPatrol(R"(<GoTo x="1" z="2"/>)"),
    line + "GoTo needs a value for frame\n" + line + "GoTo needs a value for y");
  // Without a number, each would count as a time that is over.
  for (const std::string value : {"nan", "inf", "-inf", "soon", "3 s", "5,5", "true"}) {
    const auto wait = loadPatrol("<Wait seconds=\"" + value + "\"/>");
    EXPECT_EQ(wait.rfind("team/trees/patrol.xml:", 0), 0u) << value << ": " << wait;
    const auto limit =
      loadPatrol("<TimeLimit seconds=\"" + value + "\"><AlwaysSuccess/></TimeLimit>");
    EXPECT_EQ(limit.rfind("team/trees/patrol.xml:", 0), 0u) << value << ": " << limit;
  }
  EXPECT_EQ(
    loadPatrol(R"(<Wait seconds="3 s"/>)"), line + "Wait needs a number for seconds, not 3 s");
  // Numbers that a node can do without are read as well.
  EXPECT_EQ(
    loadPatrol(R"(<GoTo x="1" y="2" z="3" frame="mission" tolerance="0,5"/>)"),
    line + "GoTo needs a number for tolerance, not 0,5");
  for (const std::string value : {"nan", "inf", "{not_a_number}", "{no_limit}", "{yes}"}) {
    EXPECT_EQ(
      loadPatrol("<Hold duration=\"" + value + "\"/>"),
      line + "Hold needs a number for duration, not " + value);
  }
  EXPECT_EQ(loadPatrol(R"(<GoTo x="1" y="-2.5" z="3e0" frame="mission" tolerance=".5"/>)"), "");
  // A parameter of the mission is known before the flight, and what a node writes is not.
  EXPECT_EQ(loadPatrol(R"(<Wait seconds="{takeoff_m}"/>)"), "");
  for (const std::string name : {"word", "with_unit", "not_a_number", "no_limit", "yes"}) {
    const auto wait = loadPatrol("<Wait seconds=\"{" + name + "}\"/>");
    EXPECT_EQ(wait.rfind("team/trees/patrol.xml:", 0), 0u) << name << ": " << wait;
  }
  workspace.tree("team", "pause.xml", tree("Pause", R"(<Wait seconds="{pause}"/>)"));
  EXPECT_EQ(
    loadPatrol(R"(<SubTree ID="Pause" pause="3 s"/>)"),
    "team/trees/pause.xml:3: Wait needs a number for seconds, not {pause}");
  EXPECT_EQ(loadPatrol(R"(<SubTree ID="Pause" pause="3"/>)"), "");
  EXPECT_EQ(
    loadPatrol(R"(<Sequence><Script code="pause := 'soon'"/><Wait seconds="{pause}"/></Sequence>)"),
    "");
}

TEST_F(MissionLoaderTest, PortThatIsReadAndWrittenNeedsAValue)
{
  workspace.tree(
    "places", "visit.xml",
    tree(
      "Visit",
      "<LoopDouble queue=\"{heights}\" if_empty=\"SUCCESS\" "
      "value=\"{h}\"><AlwaysSuccess/></LoopDouble>"));
  EXPECT_EQ(
    loadPatrol("<SubTree ID=\"Visit\"/>"),
    "team/trees/patrol.xml:3: subtree Visit is called without heights, which LoopDouble in "
    "places/trees/visit.xml:3 needs");
  EXPECT_EQ(loadPatrol("<SubTree ID=\"Visit\" heights=\"1;2\"/>"), "");
  EXPECT_EQ(
    loadPatrol(R"(<SetBlackboard output_key="{m}" value="1"/>)")
      .rfind("team/trees/patrol.xml:3: {m} is never set", 0),
    0u);
}

TEST_F(MissionLoaderTest, DefaultThatHidesTheValueOfTheCaller)
{
  workspace.tree(
    "places", "climb.xml",
    root(
      "<BehaviorTree ID=\"Climb\"><FindPlace height=\"{takeoff_m}\" place=\"{p}\"/></BehaviorTree>"
      "<TreeNodesModel><SubTree ID=\"Climb\"><input_port name=\"takeoff_m\" "
      "default=\"9\"/></SubTree>"
      "</TreeNodesModel>"));
  EXPECT_EQ(
    loadPatrol("<SubTree ID=\"Climb\" _autoremap=\"true\"/>"),
    "team/trees/patrol.xml:3: subtree Climb has a default for takeoff_m, which _autoremap would "
    "use instead of the caller's value: pass takeoff_m=\"{takeoff_m}\", or a value of your "
    "own");
  EXPECT_EQ(loadPatrol("<SubTree ID=\"Climb\" _autoremap=\"true\" takeoff_m=\"3\"/>"), "");
  EXPECT_EQ(
    loadPatrol("<SubTree ID=\"Climb\" _autoremap=\"true\" takeoff_m=\"{takeoff_m}\"/>"), "");
  EXPECT_EQ(loadPatrol("<SubTree ID=\"Climb\"/>"), "");
}

TEST_F(MissionLoaderTest, OtherWaysToNameAValue)
{
  // {=} is the entry with the name of the port, and @ means the blackboard above the mission's.
  EXPECT_EQ(
    loadPatrol("<SubTree ID=\"Search\" height=\"{=}\"/>")
      .rfind("team/trees/patrol.xml:3: {height} is never set", 0),
    0u);
  workspace.tree(
    "places", "global.xml", tree("Global", "<IsPlace place=\"{@here}\" expected=\"1\"/>"));
  EXPECT_EQ(
    loadPatrol("<SubTree ID=\"Global\"/>")
      .rfind("places/trees/global.xml:3: {@here} is never set", 0),
    0u);
  EXPECT_EQ(
    loadPatrol("<Sequence><Script code=\"@here := 1\"/><SubTree ID=\"Global\"/></Sequence>"), "");
  // No call can pass a name with _.
  workspace.tree(
    "places", "private.xml", tree("Private", "<IsPlace place=\"{_here}\" expected=\"1\"/>"));
  for (const std::string call :
       {"<SubTree ID=\"Private\"/>", "<SubTree ID=\"Private\" _autoremap=\"true\"/>",
        "<SubTree ID=\"Private\" _here=\"1\"/>"}) {
    EXPECT_EQ(
      loadPatrol(call),
      "places/trees/private.xml:3: {_here} is never set, but IsPlace in places/trees/private.xml:3 "
      "needs it: a name with _ stays inside its tree, and no node there writes it");
  }
  // A condition of a call is read in the tree of the caller.
  EXPECT_EQ(loadPatrol("<SubTree ID=\"Search\" height=\"1\" _skipIf=\"takeoff_m &lt; 1\"/>"), "");
  EXPECT_EQ(
    loadPatrol("<SubTree ID=\"Search\" height=\"1\" _skipIf=\"low\"/>")
      .rfind("team/trees/patrol.xml:3: {low} is never set", 0),
    0u);
}

TEST_F(MissionLoaderTest, ValueIsWrittenToNoName)
{
  workspace.tree(
    "places", "nameless.xml", tree("Nameless", "<SetBlackboard output_key=\"\" value=\"1\"/>"));
  EXPECT_EQ(
    loadPatrol("<SubTree ID=\"Nameless\" _autoremap=\"true\"/>"),
    "places/trees/nameless.xml:3: SetBlackboard needs an output_key");
}

// ---- What BehaviorTree.CPP finds itself gets the name of the file. ----

TEST_F(MissionLoaderTest, OtherMistakesNameTheFile)
{
  // The line is that of the file, blank lines included.
  EXPECT_EQ(loadPatrol("\n\n<Inverter/>").rfind("team/trees/patrol.xml: Error at line 5: ", 0), 0u);
  workspace.tree(
    "places", "search.xml", tree("Search", "<FindPlace height=\"high\" place=\"{found}\"/>"));
  EXPECT_EQ(loadPatrol(kSearch).rfind("places/trees/search.xml:2: ", 0), 0u) << loadPatrol(kSearch);
  EXPECT_EQ(
    loadPatrol("<SubTree ID=\"Patrol\"/>").rfind("team/trees/patrol.xml:2: Recursive", 0), 0u);
  workspace.tree("places", "search.xml", "<root>");
  EXPECT_EQ(loadPatrol(kSearch).rfind("places/trees/search.xml:1: not valid XML", 0), 0u)
    << loadPatrol(kSearch);
}

TEST_F(MissionLoaderTest, MistakesThatOnlyRegisteringFindsNameTheFile)
{
  const std::string model =
    "<TreeNodesModel><SubTree ID=\"Search\"><input_port "
    "name=\"height\"/></SubTree></TreeNodesModel>";
  workspace.tree(
    "team", "patrol.xml",
    root(
      model +
      "<BehaviorTree ID=\"Patrol\"><SubTree ID=\"Search\" _autoremap=\"yes\"/></BehaviorTree>"));
  EXPECT_EQ(load({"team", "places"}).rfind("team/trees/patrol.xml:2: ", 0), 0u);
  workspace.tree(
    "team", "patrol.xml",
    root(
      "<TreeNodesModel><SubTree ID=\"Search\"><input_port "
      "default=\"1\"/></SubTree></TreeNodesModel>"
      "<BehaviorTree ID=\"Patrol\"><AlwaysSuccess/></BehaviorTree>"));
  EXPECT_EQ(load({"team"}).rfind("team/trees/patrol.xml: Missing attribute [name]", 0), 0u);
  workspace.tree(
    "team", "patrol.xml",
    root(
      "<include path=\"patrol.xml\"/><BehaviorTree ID=\"Patrol\"><AlwaysSuccess/></BehaviorTree>"));
  // BehaviorTree.CPP refuses this, but the loader reads every file only once.
  EXPECT_EQ(load({"team"}), "");
}

TEST_F(MissionLoaderTest, TreeIsUsedLikeANode)
{
  EXPECT_EQ(
    loadPatrol("<Search height=\"1\"/>"),
    "team/trees/patrol.xml:3: Search is a tree, not a node: write <SubTree ID=\"Search\" .../>");
}

TEST_F(MissionLoaderTest, RegistersWhatWasChecked)
{
  workspace.tree("team", "more/part.xml", tree("Part", "<AlwaysSuccess/>"));
  workspace.tree(
    "team", "patrol.xml",
    root(
      "<include path=\"more/part.xml\"/>"
      "<BehaviorTree ID=\"Patrol\"><SubTree ID=\"Part\"/></BehaviorTree>"));
  BT::BehaviorTreeFactory factory;
  const mission_executor::MissionLoader loader(
    {"team"}, "Patrol", factory, BT::RosNodeParams(node));
  workspace.tree("team", "more/part.xml", tree("Part", "<AlwaysFailure/>"));
  loader.registerTrees(factory);
  EXPECT_EQ(factory.createTree("Patrol").tickOnce(), BT::NodeStatus::SUCCESS);
}

TEST_F(MissionLoaderTest, LibraryThatRegistersNothing)
{
  workspace.plugin("places", NO_PLUGIN);
  EXPECT_EQ(loadPatrol(kSearch).rfind("places/plugins/libno_nodes.so: registers no nodes", 0), 0u);
}

TEST_F(MissionLoaderTest, ServerNameThatTheTreeChangesIsRefused)
{
  const std::string go_to = R"(<GoTo action_name="{there}" x="1" y="0" z="2" frame="mission"/>)";
  const std::string wanted =
    "team/trees/patrol.xml:3: the server of GoTo is {there}, which the tree changes; every server "
    "must be known before takeoff";
  for (const std::string step :
       {R"(<Script code="there := 'flight/go_to'"/>)",
        R"(<SetBlackboard output_key="there" value="flight/go_to"/>)"}) {
    EXPECT_EQ(loadPatrol("<Sequence>" + step + go_to + "</Sequence>"), wanted);
  }
  // A mission parameter that is right before takeoff, and that += makes another server.
  const std::string named = R"(<GoTo action_name="{word}" x="1" y="0" z="2" frame="mission"/>)";
  EXPECT_EQ(loadPatrol(named), "");
  EXPECT_NE(
    loadPatrol("<Sequence><Script code=\"word += '_backup'\"/>" + named + "</Sequence>")
      .find("the server of GoTo is {word}, which the tree changes"),
    std::string::npos);
  EXPECT_EQ(
    loadPatrol(R"(<GoTo action_name="flight/go_to" x="1" y="0" z="2" frame="mission"/>)"), "");
}

TEST_F(MissionLoaderTest, InvalidFlightPortCombinationsAreRefusedBeforeArming)
{
  const std::string line = "team/trees/patrol.xml:3: ";
  EXPECT_EQ(
    loadPatrol("<Hold/>"),
    line + "Hold needs either a positive duration or until_replaced=\"true\"");
  EXPECT_EQ(
    loadPatrol(R"(<Hold duration="5" until_replaced="true"/>)"),
    line + "Hold cannot use both duration and until_replaced");
  EXPECT_EQ(loadPatrol(R"(<Hold duration="-1"/>)"), line + "Hold needs a non-negative duration");
  EXPECT_EQ(loadPatrol(R"(<Hold duration="5"/>)"), "");
  EXPECT_EQ(loadPatrol(R"(<Hold until_replaced="true"/>)"), "");

  EXPECT_EQ(
    loadPatrol(R"(<GoTo x="1" y="0" z="2" frame="enu"/>)"),
    line + "GoTo has unknown frame 'enu': use mission, takeoff or body_level");
  EXPECT_EQ(
    loadPatrol(R"(<GoTo x="1" y="0" z="2" frame="mission" heading_mode="north"/>)"),
    line + "GoTo has unknown heading_mode 'north': use keep, angle, face_point or face_path");
  EXPECT_EQ(
    loadPatrol(R"(<GoTo x="1" y="0" z="2" frame="mission" heading_mode="angle"/>)"),
    line + "GoTo with heading_mode 'angle' needs heading");
  EXPECT_EQ(
    loadPatrol(R"(<GoTo x="1" y="0" z="2" frame="mission" heading="1.0"/>)"),
    line + "GoTo with heading_mode 'keep' does not use heading");
  EXPECT_NE(
    loadPatrol(R"(<GoTo x="1" y="0" z="2" frame="mission" heading_mode="face_point"/>)")
      .find("GoTo with heading_mode 'face_point' needs face_x"),
    std::string::npos);
  EXPECT_EQ(
    loadPatrol(
      R"(<GoTo x="1" y="0" z="2" frame="mission" heading_mode="face_point" face_x="1" face_y="2" face_frame="mission"/>)"),
    "");

  EXPECT_EQ(
    loadPatrol(R"(<BeginMission min_height="1"/>)"),
    line + "BeginMission needs both min_height and max_height, or neither");
  EXPECT_EQ(
    loadPatrol(R"(<BeginMission min_height="5" max_height="2"/>)"),
    line + "BeginMission min_height must not be above max_height");
  EXPECT_EQ(loadPatrol(R"(<BeginMission min_height="1" max_height="5"/>)"), "");

  // Negative heights, speeds, timeouts, and durations are refused before arming.
  EXPECT_EQ(loadPatrol(R"(<Takeoff height="-2"/>)"), line + "Takeoff needs a positive height");
  EXPECT_EQ(loadPatrol(R"(<Takeoff height="0"/>)"), line + "Takeoff needs a positive height");
  EXPECT_EQ(
    loadPatrol(R"(<Takeoff height="2" max_climb_speed="-1"/>)"),
    line + "Takeoff needs a non-negative max_climb_speed");
  EXPECT_EQ(
    loadPatrol(R"(<Takeoff height="2" timeout="-1"/>)"),
    line + "Takeoff needs a non-negative timeout");
  EXPECT_EQ(
    loadPatrol(R"(<GoTo x="1" y="0" z="2" frame="mission" max_horizontal_speed="-1"/>)"),
    line + "GoTo needs a non-negative max_horizontal_speed");
  EXPECT_EQ(
    loadPatrol(R"(<GoTo x="1" y="0" z="2" frame="mission" max_vertical_speed="-1"/>)"),
    line + "GoTo needs a non-negative max_vertical_speed");
  EXPECT_EQ(
    loadPatrol(R"(<GoTo x="1" y="0" z="2" frame="mission" max_yaw_rate="-0.5"/>)"),
    line + "GoTo needs a non-negative max_yaw_rate");
  EXPECT_EQ(
    loadPatrol(R"(<GoTo x="1" y="0" z="2" frame="mission" tolerance="-0.1"/>)"),
    line + "GoTo needs a non-negative tolerance");
  EXPECT_EQ(
    loadPatrol(R"(<GoTo x="1" y="0" z="2" frame="mission" settle_time="-0.5"/>)"),
    line + "GoTo needs a non-negative settle_time");
  EXPECT_EQ(
    loadPatrol(R"(<GoTo x="1" y="0" z="2" frame="mission" timeout="-1"/>)"),
    line + "GoTo needs a non-negative timeout");
  EXPECT_EQ(
    loadPatrol(R"(<BeginMission max_radius="-5"/>)"),
    line + "BeginMission needs a non-negative max_radius");
  EXPECT_EQ(
    loadPatrol(R"(<BeginMission max_horizontal_speed="-1"/>)"),
    line + "BeginMission needs a non-negative max_horizontal_speed");
  EXPECT_EQ(
    loadPatrol(R"(<BeginMission min_height="-1" max_height="5"/>)"),
    line + "BeginMission needs a non-negative min_height");
  EXPECT_EQ(
    loadPatrol(R"(<TimeLimit seconds="-1"><Hold duration="1"/></TimeLimit>)"),
    line + "TimeLimit needs a positive seconds");
  EXPECT_EQ(
    loadPatrol(R"(<TimeLimit seconds="0"><Hold duration="1"/></TimeLimit>)"),
    line + "TimeLimit needs a positive seconds");
  EXPECT_EQ(loadPatrol(R"(<Wait seconds="-1"/>)"), line + "Wait needs a non-negative seconds");
  EXPECT_EQ(
    loadPatrol(R"(<TargetVisible topic_name="/detections" max_age_s="-0.5"/>)"),
    line + "TargetVisible needs a non-negative max_age_s");
}

TEST_F(MissionLoaderTest, RefusesBadSearchSettingsBeforeFlight)
{
  workspace.plugin("mission_executor", TARGET_PLUGIN);
  const auto check = [&](const std::string & settings) {
    return loadPatrol(
      "<SearchArea min_x=\"0\" min_y=\"-2\" " + settings +
      R"( x="{x}" y="{y}"><GoTo frame="mission" x="{x}" y="{y}" z="3"/><Hold duration="1"/></SearchArea>)");
  };
  EXPECT_EQ(check(R"(max_x="5" max_y="4" spacing="{takeoff_m}")"), "");
  for (const auto & [settings, reason] : std::vector<std::pair<std::string, std::string>>{
         {R"(max_x="0" max_y="4" spacing="1")", "max_x"},
         {R"(max_x="5" max_y="-3" spacing="1")", "max_y"},
         {R"(max_x="5" max_y="4" spacing="0")", "spacing"},
         {R"(max_x="5" max_y="4" spacing="1" target_count="0")", "target_count"},
         {R"(max_x="5" max_y="4" spacing="1" target_count="1.5")", "target_count"},
         {R"(max_x="5" max_y="4" spacing="1" along="z")", "along"}}) {
    const auto error = check(settings);
    EXPECT_NE(error.find(reason), std::string::npos) << error;
  }
}

TEST_F(MissionLoaderTest, ASearchNeedsPlacesInMissionAndAHoldThatEnds)
{
  workspace.plugin("mission_executor", TARGET_PLUGIN);
  const auto check = [&](const std::string & frame, const std::string & hold) {
    return loadPatrol(
      R"(<Sequence><Script code="east := 5"/>
      <SearchArea min_x="0" max_x="{east}" min_y="-2" max_y="4" spacing="3" x="{x}" y="{y}">
      <GoTo frame=")" +
      frame + R"(" x="{x}" y="{y}" z="3"/><Hold )" + hold + "/></SearchArea></Sequence>");
  };
  EXPECT_EQ(check("mission", R"(duration="1")"), "");  // with a setting that the tree makes itself
  for (const auto frame : {"body_level", "takeoff"}) {
    const auto error = check(frame, R"(duration="1")");
    EXPECT_NE(error.find("SearchArea needs GoTo frame"), std::string::npos) << error;
  }
  const auto error = check("mission", R"(until_replaced="true")");
  EXPECT_NE(error.find("SearchArea needs Hold with"), std::string::npos) << error;
}
