# Mission composition and execution

A scenario selects vehicle, world, a ROS launch resource, and an installed
mission configuration. `reference_missions/config` supplies YAML parameters; its `trees`
directory supplies BT XML. ROS launch owns the persistent node graph. The tree coordinates
tasks; the Python adapter alone owns PX4 messages and recovery. Perception publishes observations.

Select examples at startup: `tools/demo up x500_down --mission route`, or use
`mission_route`, `mission_hover`, and the regression scenario `mission_multi_flight`.
`first_hover` is the smallest one, for the [first flight of a real drone](first-real-flight.md): up to 1.5 m, 10 s
in place, down, within 3 m and at most 1 m/s.
The named `mission_route` scenario overrides its second waypoint to 3 m ENU altitude,
while the first waypoint and return height are 2 m; it demonstrates independent
route heights. Passing `--mission route` on another scenario switches to `route`'s
own configuration in `reference_missions/config/route.yaml` instead of carrying over the
previous mission's parameter overrides.
Then run `tools/demo mission` explicitly. Repeat after confirmed landing without restarting
Gazebo; `tools/demo up x500_down --restart` recreates the whole simulation.

## Flight context

The [flight contract](flight-behaviour.md) says what the drone does. This is what the mission program adds:

- **The mission ID** is made by the program, `run-<UUIDv4>`, new for each mission. The flight nodes
  know it. It is not a port and not on the blackboard, so a tree cannot get it wrong.
- **One mission at a time.** `BeginMission` starts it at the adapter and fixes the start point. A
  mission can begin once: another try needs a new mission.
- **The end always comes.** Whatever ends the tree (it finished, failed, threw an error, was
  cancelled, took longer than `mission_timeout_s`, or the program was asked to stop), the program
  sends `EndMission` until it gets an answer and waits up to `recovery_timeout_s` for "landed and
  disarmed". A tree may finish in the air: the adapter then lands the drone. Only a mission that
  never began has nothing to end.
- **The adapter can end the mission too**, for example when a pilot takes over. The program sees
  that in `/flight/state` and stops the tree, whatever it was doing. It does the same when the
  adapter is silent for longer than the vehicle's `adapter_silence_s`, 3 s for the x500, and half a second
  more in case this program itself was frozen and has not read its messages yet, or has started
  again and no longer knows the mission.
  If the pilot stays in Hold past `recovery_timeout_s`, the result still says `a pilot took over`
  (code 300) and warns that landing and disarming were not confirmed. The adapter stays silent.
  `VehicleState.mission_ending_code` says why the current mission is ending, even if control
  changes again. After release, `last_mission_code` gives the final reason.
- **The sign of life** goes out after each completed tick. A tree that hangs in a tick goes silent,
  and the adapter lands the drone after the vehicle's `mission_dead_after_s`, 5 s for the x500.
- **Why a mission failed** is in the result, in `detail` of `/mission/state` and in the reason of
  `EndMission`: an error that the tree threw, a missing server checked before takeoff, a `TimeLimit`
  expiration (with the last cause from inside in brackets, if any), or the last failure of a flight
  or ROS node that led to the end, such as
  `GoTo (flight/go_to) failed: aborted: 60.0 m from the start, max_radius is 50 m (code 105)` or
  `a pilot took over: GoTo (flight/go_to) failed: aborted: PX4 is in mode 4 (code 300)`.
  A failure is forgotten when a node above it succeeds or a control node above it moves on to another
  branch (such as a `Fallback` or `IfThenElse`). A mission-ending code (`>= 300`) always wins. When
  only a condition failure is known, the detail says `the tree failed; last condition not met: ...`.
  A cancelled mission says `mission cancelled` in its detail. A mission that fails prints
  `Mission failed (<run-id>): <reason>` at the command line; if the mission program dies in flight,
  `tools/run_mission.py` sends one cancel and stops soon after with the reason, and when `core` has
  stopped because a critical program died, `tools/demo mission` prints that reason and suggests
  `tools/demo restart-core`.
- **Stopping the program** with SIGINT or SIGTERM ends the mission too. The program asks the adapter
  to end it, again if there is no answer, for up to 500 ms, and does not wait for the landing. If it
  dies without an answer, the adapter misses its sign of life.

The states in `/mission/state` are `failed` after a deadline or an error, and `cancelled` only when
a client cancelled. `recovery_unconfirmed` means that nobody has confirmed "landed and disarmed".
Mission parameters reach the blackboard through `mission_{double,string,bool}_{keys,values}`. No
tree or vision node sends stabilization or rate commands.

## Flight nodes

Ports have the names of the [message fields](../src/flight_interfaces/action). A number that is left
out is the adapter's business: it uses its default, or works it out. Each node knows the name of its server, such as
`flight/go_to`. Only a tree for another server gives one, in `action_name`, or in `service_name` for `BeginMission`.

| Node | Ports | Optional |
|---|---|---|
| `BeginMission` | | Stricter limits: `max_horizontal_speed`, `max_climb_speed`, `max_descent_speed`, `max_yaw_rate`, `max_radius`, and `min_height` with `max_height` |
| `Takeoff` | `height` | `max_climb_speed`, `timeout` |
| `GoTo` | `x`, `y`, `z`, `frame` (`mission`, `takeoff` or `body_level`) | `heading_mode`, `max_horizontal_speed`, `max_vertical_speed`, `max_yaw_rate`, `tolerance`, `settle_time`, `timeout` |
| `Hold` | `duration` or `until_replaced="true"` | |
| `Land` | | |

Before descending below 1 m after travel, send `Hold` and wait for the drone to stay steady before
sending the low `GoTo`. A timed `Hold` succeeds only when the drone was slow for the whole time. A
refusal leaves the old goal running. Approach within 1 m sideways above the pad first. For a long
leg allow about 1.4 m height (the default low height plus arrival tolerance). A goal at 1 m can
finish just below it. These are the numbers of the x500. The height of 1 m, here and below, is the vehicle's `low_height_m`, 1.4 m is 0.4 m more, and the 1 m sideways is its `low_sideways_m`. See the [vehicle limits and low goals](flight-behaviour.md#3-goals).

The other way round you need nothing: **`GoTo` climbs first by itself.** If the drone is below 1 m by PX4's height, the
adapter refuses a goal to the side. `GoTo` then flies straight up to 1.4 m, sends your goal once more, and writes both in
the log. This also helps when PX4's height is wrong: the drone may be 2 m up while PX4 says 0.6 m, and without the climb
it could not fly home. `GoTo` does not climb when your goal itself ends below 1 m or uses `body_level`, when `max_height`
leaves no room, on the ground, or when a pilot or PX4 has taken over. If your goal also breaks another limit, for example
too far away, the drone climbs and then reports that limit. A node of your own that sends `GoTo` goals does not climb.

`heading_mode` is `keep` (the default), `angle` with `heading` in radians, `face_point` with
`face_x`, `face_y` and `face_frame`, or `face_path`. The drone does not turn north by itself. A
mission with a front camera asks for it, as `hover` and `waypoint` do. In your own C++ node set both
fields of the goal: `heading` counts only with `heading_mode = Goal::HEADING_ANGLE`, and nobody
warns you without it.

```xml
<GoTo frame="mission" x="0" y="0" z="2" heading_mode="angle" heading="1.5708"/>
```

Every flight node succeeds with the code `OK` and fails with any other. The output port `code` has
it, or -1 when the adapter did not answer. Decide by the code, never by the text:

```xml
<Fallback>
  <GoTo frame="mission" x="60" y="0" z="2" code="{code}"/>
  <Sequence>
    <ScriptCondition code="code == 105"/>  <!-- OUTSIDE_LIMITS -->
    <GoTo frame="mission" x="40" y="0" z="2"/>
  </Sequence>
</Fallback>
```

## Clocks and blocking

Mission time is the simulator's clock with `use_sim_time`, else a steady clock. Everything the
tree measures uses it: `mission_timeout_s`, the search for a server, request timeouts,
`max_age_s` of a condition, `Wait` and `TimeLimit`. A paused simulator stops mission time. At a
real-time factor of 0.25, one simulated second takes about four wall seconds. The built-in
`Sleep`, `Delay` and `Timeout` know nothing about the simulator: use `Wait` and `TimeLimit`.

| Node | Port | Meaning |
|---|---|---|
| `Wait` | `seconds` | Succeeds when the time has passed |
| `TimeLimit` | `seconds` | Stops its child and fails when the time has passed |

Both need their `seconds`, as `Takeoff` needs `height` and `GoTo` needs a place and a frame. Without it, or with
something that is no number, such as `3 s` or `0,5`, the mission is refused before the flight. What a node or a script
of the tree writes is known only in flight.

`TimeLimit` and `mission_timeout_s` look at the time before they tick, so nothing new starts
once the time is over. A child that would finish in the first tick after the limit is too late.

If the simulator's clock goes back, timers keep the time they counted before and go on from
there, so nothing gets its full time again. A message whose age is unknown counts as too old:
one that arrived before the clock started, or before the clock went back.

The tree ticks 20 times per mission second. With `use_sim_time`, the mission program says `ready` and
takes a mission only once it has heard the simulator's clock. Recovery after the tree ends also uses mission time.
The adapter sends state even during a pause. Its silence limit applies on both clocks.
Server discovery and the [mission client's wait](performance.md#what-the-controls-mean) use wall time.

The executor checks `mission_timeout_s`
between ticks. It cannot interrupt a blocked tick. Keep synchronous plugins brief and return
`RUNNING` while asynchronous work is pending. Never sleep, spin or wait for a flight result in a
tick or callback ([EDRA004](linting.md#edra004--non-blocking-callbacks)).

The launch graph treats `camera_frames` as flight-critical alongside the adapter
and mission runner. Each has a targeted exit handler that shuts down the graph,
with an error exit code. When the mission runner or `camera_frames` exits during a
mission, the handler first asks the adapter to land now, once a second until the
mission is ending. The graph then stays up until the drone is landed and disarmed or
somebody else flies it, but at most for `landing_timeout_s` (launch argument, 150 s
of wall time), or 5 s if the adapter has not said anything yet.
Perception observers respawn independently after two seconds. Keep observers
outside the critical shutdown handlers ([EDRA009](linting.md#edra009--launch-fault-isolation)).
See [troubleshooting](troubleshooting.md#when-a-program-stops-or-dies) for what happens and what to run when each program dies.

## Official BT integration

BehaviorTree.ROS2 is pinned at `6c6aa078ee7bc52fec98984bed4964556abf5beb`, built
with Lyrical `ros-lyrical-behaviortree-cpp` (`4.10.*` or `4.11.*`, enforced at build time by `docker/check-bt-version.sh` on both desktop and ARM64 images). A small tracked patch runs the completion hook on exceptions,
joins `TreeExecutionServer`'s worker thread on destruction, and
corrects action-handle initialization/assignment. The execution server remains in use; the executor
[loads plugins and trees itself](#use-trees-and-nodes-of-other-packages), because the upstream loader
skips a file that fails. Nodes derive from [our own base classes](#write-a-node), not from the upstream
`RosActionNode` and `RosServiceNode`: those wait inside a tick, up to twice the server timeout when
they are stopped, and a result that arrives after that wait calls into the deleted node.
`mission_executor/plugins` holds the flight nodes, the target conditions and timers
(`mission_nodes`), and the nodes of the [target map](target-map.md) (`target_nodes`); XML uses
explicit ROS action/service names. `/mission/execute` is the upstream ExecuteTree action.
The active scenario permits only its selected tree and an empty payload; it rejects overlap.
The launch file sets `ros_plugins_timeout: 5000` (milliseconds) for ROS action and service
plugins, covering server discovery and request timeouts. Creating the tree alone (as in `--check`)
does not require servers, but before the first tick of a mission the executor waits up to
`ros_plugins_timeout` (stopping early on cancel) for every action or service server named in the
finished tree—including names from mission parameters and in branches that may never run—and
refuses the mission before arming if one is missing. A server name that is still unknown then,
because its entry is misspelled or only filled in by a step of the tree, is refused too, and
`mission_runner --check` refuses a server name that a step of the tree changes. So is a node
of another package that knows its server but leaves its `action_name` or `service_name` port empty:
give the port a default value, or write the name in the tree. A mission that never began reports `the
mission had not begun` and does not ask for a simulator restart.

Tree registration is asynchronous. The executor rejects a goal immediately if the selected
tree has yet to register, so the registration callback can run. Once registered, direct
action callers can wait up to `ready_wait_s` (4.5 wall seconds by default, maximum 5)
for fresh flight readiness. This allows for a three-second Fast DDS discovery resend.
The CLI discovers the action server and subscribes to both state topics in parallel.
It requires a matching mission in `ready` or a terminal state and a ready `/flight/state`
received within three wall seconds. An adapter with another mission blocks dispatch even when the
executor retains a terminal state. If the drone is still not ready when the wait ends, the error says
why. A drone that is on the ground and not ready, although it has PX4, a position and a heading, gets
the mission without that wait: nothing that is still missing comes by itself. The adapter's answer to
`BeginMission` says what it is, and an old arm command is cleared only when the adapter is asked.

Inspect `/flight/state`, `/mission/state`, and `/mission/transitions`. Transition messages
carry the mission ID, tree, node UID/name, and old/new status. Logs contain the same transitions.
The Groot2 remote viewer port (`groot2_port`) is off (`0`) by default; set it to a port in
`1..49151` only when connecting a viewer. No Groot2 GUI is bundled; execution never depends on a
viewer.

## Extend the starter

`downstream_example` is a small copyable package with a compiled BT plugin and its own
mission YAML/XML resources. It reuses the standard launch graph and flight actions:

```bash
tools/demo dev-build                  # initial build populates both core and sim overlays
tools/demo up downstream_example --dev
tools/demo verify                     # custom plugin, hover and safe landing
tools/demo down
# After editing src/downstream_example/src/report_execution.cpp:
tools/demo dev-build --core
tools/demo up downstream_example --dev
tools/demo mission
tools/demo down
# Final gate executes installed resources without the mounted source overlay:
tools/demo build
tools/demo up downstream_example
tools/demo verify
tools/demo down
```

The package's CMake installs its plugin library to `share/downstream_example/plugins` and its
trees to `share/downstream_example/trees`. The executor always loads both directories of the
mission's own package, and the nodes of `mission_executor`. Plugin libraries are trusted code, so
review them as application code. To use another package as well, see
[below](#use-trees-and-nodes-of-other-packages).
Scenarios select `mission.package` and `mission.name`; `--mission` selects another
configuration within that same package. A new composition of existing nodes needs only
new YAML/XML resources. Use a new package for a coherent reusable mission/plugin or a
different launch graph with dependencies of its own. Register any new package under `src/`
with `<export><edra_service>` (`EDRA012`), document it in `docs/architecture.md` (`EDRA014`), and add it to the Dockerfile package layers; see [building](building.md). Shared flight ownership stays in
the adapter.

Define every class in a plugin source file, helpers included, inside `namespace { ... }`, as
[the example](../src/downstream_example/src/report_execution.cpp) does: all plugins share one
symbol table, so two that define the same class name would otherwise silently run one
plugin's code for both ([EDRA015](linting.md#edra015--private-plugin-classes)).

The example plugin has a synchronous node that logs a label, and a condition,
`Airborne`: off the ground, and flown by this mission and not by a pilot. Synchronous tree nodes must remain brief: never spin, sleep, or wait for flight
completion in a tick. Use the base classes below for everything that takes time. Keep PX4 command publishers out of mission/perception plugins. Scenario route points retain
their independently configured ENU z coordinate; they do not inherit another waypoint's height.

## Use trees and nodes of other packages

A mission names the packages it uses in one place, its `config/<name>.yaml`:

```yaml
tree: Patrol
packages: [shared_search]
parameters:
  takeoff_m: 2.0
  mission_timeout_s: 300.0
```

All trees and nodes of `shared_search` can then be used like the mission's own, without a copy
and without a change to that package:

```xml
<BehaviorTree ID="Patrol">
  <Sequence>
    <SubTree ID="Search" height="{takeoff_m}" found="{place}"/>
    <IsPlace place="{place}" expected="102"/>
  </Sequence>
</BehaviorTree>
```

A package is shared by installing trees to `share/<package>/trees/*.xml`, plugin libraries to
`share/<package>/plugins/*.so`, or both. Add it to the `exec_depend` of the package that uses it.
This works the same way in another workspace that is built on top of the platform.

- `packages` lists every package that the mission needs, also those that only a shared tree needs.
- The tree in `tree:` must be in the mission's own package. It can be a single call of a shared one.
- Files in a directory below `trees` are read only through `<include path="..."/>` or
  `<include ros_pkg="..." path="..."/>`, and only from a declared package.
- A shared tree can fly the drone like the mission's own trees. The mission's ID reaches every node
  by itself.

### What is checked before takeoff

`mission_runner --check` loads the mission as for a flight and stops there. `tools/demo up`
and `tools/demo gui` run it before they start the simulator, with the parameters of the standard
launch file, and the runner repeats it when it starts. A launch file of your own must give the
runner `mission_packages`: the mission's own package first, then those in `packages`.
Also pass `px4_flight_adapter.vehicle.mission_parameters(vehicle)` to the runner. Without these limits
it skips the vehicle height check, its steps use the x500's `low_height_m` and `low_speed_m_s`, and the
flight node still refuses unsafe goals.

A mission is refused, with the file and mostly the line, if:

- a package is not installed, or has neither trees nor nodes;
- a tree or node is in no declared package; the message names the installed package that has it;
- two trees, or two nodes, of the declared packages have the same name. It does not matter whether
  the mission uses them. Otherwise the last one read would replace the other;
- a subtree is called without a value that it reads, or anything else reads a value that is neither
  a parameter of the mission nor written by a node or script. A port that a node both reads and
  writes needs a value too;
- a subtree called with `_autoremap` has a default for a value that the caller also has:
  BehaviorTree.CPP would use the default. Pass that value, or one of your own, explicitly;
- a plugin library does not load, or a file has another mistake that BehaviorTree.CPP finds;
- `Hold` gives neither or both of `duration` and `until_replaced="true"` (or a negative duration),
  `GoTo` uses an unknown `frame` or `heading_mode` or mismatched `heading`/`face_*` ports,
  `BeginMission` sets only one of `min_height` and `max_height` (or `min_height > max_height`),
  or a flight/timing node gives a negative height, speed, limit, timeout, or non-positive
  `Takeoff` height or `TimeLimit` duration.
- A fixed `Takeoff` height is below `flight.min_takeoff_height_m` at any takeoff.
  Before the first `Land` in document order, with subtrees expanded, the height must also be
  within `allowed_space.min_height_m` and `allowed_space.max_height_m`. After a landing the
  ground can be higher or lower, so only the flight node checks the target relative to the
  mission start. Both `tools/demo up --check` and the runner check literals and unchanged
  mission parameters. The flight node checks heights computed in flight.

```text
own_missions/config/patrol.yaml: the mission cannot fly
own_missions/trees/patrol.xml:4: tree Search is in no package of this mission; shared_search has it: add that package to `packages`
```

The check does not know the order in which nodes run: a value that is written too late still
fails in flight. It also does not know which ports of a node are optional, so a port that a tree
leaves out, such as `x` of `GoTo`, fails only when the node runs. To the check, a node writes only
its output ports, so declare them. If a subtree needs a value that it does not read through a
port, declare it, and callers without `_autoremap` must give it:

```xml
<TreeNodesModel>
  <SubTree ID="Search"><input_port name="height"/></SubTree>
</TreeNodesModel>
```

The check creates every node of the tree once more, without ticking it. Constructors must
therefore not command anything. The runner flies the trees that it checked: a file that is edited
later counts from the next start. Files that were renamed or deleted in the source stay installed
until the install directory is cleaned, and can then be reported as a second tree with one name.

## Write a node

[`mission_executor/ros_nodes.hpp`](../src/mission_executor/include/mission_executor/ros_nodes.hpp)
has a base class for each kind of ROS node. Your code runs only inside a tick, on the tree's
thread, so it needs no locks.

| Base class | You write | You may also write |
|---|---|---|
| `ActionNode<ActionT>` | `setGoal(goal)` | `onResult(result)`, `onFeedback(feedback)`, `onFailure(failure)` |
| `ServiceNode<ServiceT>` | `setRequest(request)`, `onResponse(response)` | `onFailure(failure)` |
| `ConditionNode<MessageT>` | `check(message)` | |

Each class brings the ports it needs itself: `action_name`, `service_name`, or `topic_name` and
`max_age_s`. If your node has more ports, pass them through `providedBasicPorts` in
`providedPorts`, as below.

A node that flies derives from `FlightNode<ActionT>` in
[`flight_node.hpp`](../src/mission_executor/include/mission_executor/flight_node.hpp) instead of
`ActionNode`. You write only `setGoal(goal)`. The class fills in the mission ID and the sequence
number, reports a goal that the tree gave up as cancelled, and turns the code into success or failure.
To read the result, such as `final_pose`, override `onResult(result)` and end it with
`return FlightNode::onResult(result);`. In `onFailure(failure)`, `code()` is the adapter's code, or -1
without an answer. A target in `body_level` needs a stamp: `goal.target.header.stamp = now();`.

A complete plugin with one flight node and one condition:

```cpp
#include <behaviortree_ros2/plugins.hpp>
#include <flight_interfaces/action/hold.hpp>
#include <flight_interfaces/msg/vehicle_state.hpp>
#include <mission_executor/flight_node.hpp>

namespace
{

using flight_interfaces::action::Hold;
using flight_interfaces::msg::VehicleState;

class HoldMinutes : public mission_executor::FlightNode<Hold>
{
public:
  using FlightNode::FlightNode;
  static BT::PortsList providedPorts()
  {
    // Without the first one, every tree has to give action_name.
    return providedBasicPorts(
      {BT::InputPort<std::string>("action_name", "flight/hold", "Name of the server"),
       BT::InputPort<double>("minutes")});
  }
  bool setGoal(Goal & goal) override
  {
    if (!read<double>("minutes", goal.duration)) {
      return false;
    }
    goal.duration *= 60;
    return true;
  }
};

class OnGround : public mission_executor::ConditionNode<VehicleState>
{
public:
  using ConditionNode::ConditionNode;
  bool check(const VehicleState & state) override { return state.ground != state.GROUND_UNKNOWN; }
};

}  // namespace

BT_REGISTER_ROS_NODES(factory, params)
{
  factory.registerNodeType<HoldMinutes>("HoldMinutes", params);
  factory.registerNodeType<OnGround>("OnGround", params);
}
```

```xml
<HoldMinutes minutes="2"/>
<OnGround topic_name="flight/state" max_age_s="2"/>
```

In a node for a service, the port with the name of the server is `service_name`.

In CMake, find `mission_executor` and link `mission_executor::ros_nodes`, as
[the example](../src/downstream_example/CMakeLists.txt) does.

**Stopping an action** never waits. The node asks the server to cancel and forgets the goal in
the same tick. If the server accepts the goal only later, the cancel follows then. Late answers
to an old goal cannot reach the next one. The next goal can therefore arrive before the server
has finished cancelling: the server decides what happens then. The flight adapter brakes and
hovers after a cancel, and a new goal ends the braking.

**A failure** is logged with its reason, such as `GoTo (flight/go_to) failed: refused`. The
others are `no server`, `timed out`, `aborted`, `cancelled by the server` and `invalid input`,
followed by the message of the result if there is one. Override `onFailure(failure)` to go on
anyway; because every server named in the tree is checked before takeoff, `onFailure(Failure::kNoServer)`
handles a server that disappears later, not one that was never there. The timeout covers only the answer to the request. Once a goal is accepted, its result
may take any time, also when the server has died. Put a `TimeLimit` around the node to limit
that.

**Every hook that returns a status** (`onResult`, `onResponse`, `onFailure`) must return
`SUCCESS` or `FAILURE`. The goal is already over, so there is nothing to keep waiting for.
Anything else is an error that names the node and ends the mission.

**A condition** looks at the newest message only. It is true while `check()` accepts that
message and both its arrival and its measurement are at most `max_age_s` old (default 0.5 s).
Arrival uses mission time. A nonzero `header.stamp` uses the ROS clock and may lead it by at
most 0.25 s. With no such stamp only arrival counts. A message received before simulation time
starts, or invalidated by either clock stepping back, stays unusable until a new one arrives.
Choose an age of
several message periods, so that a tree that ticks faster than the messages arrive does not
flicker. Write `topic_name` in the tree itself, not as a parameter of the mission: the node
subscribes when the tree is created, and the parameters from the mission's YAML file arrive only
after that.

Two conditions for `vision_msgs/Detection3DArray` are included. Both have the port `topic_name`:

| Node | True |
|---|---|
| `TargetVisible` | While the newest detections contain a target. False at once when the detector reports nothing, and after `max_age_s` when it is silent |
| `TargetDetected` | Once a target was seen, even between two ticks. Each node in the tree has its own memory, from the creation of the tree until the mission ends. The clock plays no part: it stays true when the clock goes back |
