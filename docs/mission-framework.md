# Mission composition and execution

A scenario selects vehicle, world, camera mapping, a ROS launch resource, and an installed
mission configuration. `reference_missions/config` supplies YAML parameters; its `trees`
directory supplies BT XML. ROS launch owns the persistent node graph. The tree coordinates
tasks; the Python adapter alone owns PX4 messages and recovery. Perception publishes observations.

Select examples at startup: `tools/demo up x500_down --mission route`, or use
`mission_route`, `mission_hover`, and the regression scenario `mission_multi_flight`.
The named `mission_route` scenario overrides its second waypoint to 3 m ENU altitude,
while the first waypoint and return height are 2 m; it demonstrates independent
route heights. Passing `--mission route` on another scenario switches to `route`'s
own configuration in `reference_missions/config/route.yaml` instead of carrying over the
previous mission's parameter overrides.
Then run `tools/demo mission` explicitly. Repeat after confirmed landing without restarting
Gazebo; `tools/demo up x500_down --restart` recreates the whole simulation.

## Flight context

`/flight/begin_execution` reserves a fresh execution identifier and captures PX4's estimated
local position. Each Takeoff/GoTo/Land goal carries that identifier. GoTo uses mission-relative
ENU meters, with axes parallel to the world rather than rotated by takeoff heading. The origin
stays fixed across land/rearm segments; a new mission captures a new origin. Takeoff height is
above the current grounded altitude. Land descends at the current location; the tree first
moves to its desired landing destination. Estimator and clock resets invalidate the context.

`/flight/finish_execution` releases safe executions or requests bounded landing recovery
and returns typed status codes (`STATUS_RELEASED`, `STATUS_RECOVERING`, `STATUS_REJECTED`,
`STATUS_UNCONFIRMED`). `MissionExecutor` finalizes each execution once, never treats
rejected ownership as confirmed landing, separates forced deadline aborts (`failed`)
from client cancellations (`cancelled`), and forwards declared mission parameters to the
blackboard via `mission_{double,string,bool}_{keys,values}` while keeping `execution_id`
runtime-owned. Cancellation is not confirmed safe until `/flight/finish_execution` confirms safe release (`STATUS_RELEASED` with `safe=true`) or fresh landed/disarmed telemetry and released ownership are observed on `/flight/state`. An unconfirmed recovery rejects
new commands; use a full restart or explicitly re-establish safe state through the
completion service. Holds and the mission timeout use simulation time. The adapter's action
and recovery watchdogs use wall time. No tree or vision node sends stabilization or rate commands.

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

`TimeLimit` and `mission_timeout_s` look at the time before they tick, so nothing new starts
once the time is over. A child that would finish in the first tick after the limit is too late.

If the simulator's clock goes back, timers keep the time they counted before and go on from
there, so nothing gets its full time again. A message whose age is unknown counts as too old:
one that arrived before the clock started, or before the clock went back. During a flight the
adapter also invalidates the execution and lands, which fails the mission.

The adapter still enforces its own action and recovery deadlines in wall time, and
`tools/demo mission` limits its wait for the result in wall time.

`TreeExecutionServer` schedules ticks on a steady clock. The executor checks `mission_timeout_s`
between ticks. It cannot interrupt a blocked tick. Keep synchronous plugins brief and return
`RUNNING` while asynchronous work is pending. Never sleep, spin or wait for a flight result in a
tick or callback ([EDRA004](linting.md#edra004--non-blocking-callbacks)).

The launch graph treats `camera_frames` as flight-critical alongside the adapter
and mission runner. Each has a targeted exit handler that shuts down the graph.
Perception observers respawn independently after two seconds. Keep observers
outside the critical shutdown handlers ([EDRA009](linting.md#edra009--launch-fault-isolation)).

## Official BT integration

BehaviorTree.ROS2 is pinned at `6c6aa078ee7bc52fec98984bed4964556abf5beb`, qualified locally
with Lyrical `ros-lyrical-behaviortree-cpp` (`4.10.*` or `4.11.*`, enforced at build time by `docker/check-bt-version.sh` on both desktop and ARM64 images). A small tracked patch runs the completion hook on exceptions,
joins `TreeExecutionServer`'s worker thread on destruction, and
corrects action-handle initialization/assignment. The execution server remains in use; the executor
[loads plugins and trees itself](#use-trees-and-nodes-of-other-packages), because the upstream loader
skips a file that fails. Nodes derive from [our own base classes](#write-a-node), not from the upstream
`RosActionNode` and `RosServiceNode`: those wait inside a tick, up to twice the server timeout when
they are stopped, and a result that arrives after that wait calls into the deleted node.
`mission_executor/plugins` holds the flight nodes, and the target conditions and timers
(`mission_nodes`); XML uses
explicit ROS action/service names. `/mission/execute` is the upstream ExecuteTree action.
The active scenario permits only its selected tree and an empty payload; it rejects overlap.
The launch file sets `ros_plugins_timeout: 5000` (milliseconds) for ROS action and service
plugins, covering server discovery and request timeouts. A missing server fails the node that
needs it, not the creation of the tree.

Tree registration is asynchronous. The executor rejects a goal immediately if the selected
tree has yet to register, so the registration callback can run. Once registered, direct
action callers can wait up to `ready_wait_s` (4.5 wall seconds by default, maximum 5)
for fresh flight readiness. This allows for a three-second Fast DDS discovery resend.
The CLI discovers the action server and subscribes to both state topics in parallel.
It requires a matching mission in `ready` or a terminal state and a ready `/flight/state`
received within three wall seconds. An active, recovering or faulted adapter blocks dispatch
even when the executor retains a terminal state.

Inspect `/flight/state`, `/mission/state`, and `/mission/transitions`. Transition messages
carry execution, tree, node UID/name, and old/new status. Logs contain the same transitions.
The upstream server provides a Groot2 socket, but no Groot2 GUI is bundled. FOSS graphical
viewer work remains deferred; execution never depends on a viewer.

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

The example plugin has a synchronous node that logs the execution ID and a condition,
`Airborne`. Synchronous tree nodes must remain brief: never spin, sleep, or wait for flight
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
- A shared tree that commands a flight reads `execution_id`. Call it with `_autoremap="true"`, which
  passes every value of the caller that has the same name
  ([EDRA006](linting.md#edra006--bt-xml-contract) forbids passing `execution_id` by hand).

### What is checked before takeoff

`mission_runner --check` loads the mission as for a flight and stops there. `tools/demo up`
and `tools/demo gui` run it before they start the simulator, with the parameters of the standard
launch file, and the runner repeats it when it starts. A launch file of your own must give the
runner `mission_packages`: the mission's own package first, then those in `packages`. A mission is refused, with the file and mostly the line, if:

- a package is not installed, or has neither trees nor nodes;
- a tree or node is in no declared package; the message names the installed package that has it;
- two trees, or two nodes, of the declared packages have the same name. It does not matter whether
  the mission uses them. Otherwise the last one read would replace the other;
- a subtree is called without a value that it reads, or anything else reads a value that is neither
  a parameter of the mission nor written by a node or script. A port that a node both reads and
  writes needs a value too;
- a subtree called with `_autoremap` has a default for a value that the caller also has:
  BehaviorTree.CPP would use the default. Pass that value, or one of your own, explicitly;
- a plugin library does not load, or a file has another mistake that BehaviorTree.CPP finds.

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

A complete plugin with one action node and one condition:

```cpp
#include <behaviortree_ros2/plugins.hpp>
#include <flight_interfaces/action/land.hpp>
#include <flight_interfaces/msg/flight_state.hpp>
#include <mission_executor/ros_nodes.hpp>

namespace
{

using flight_interfaces::action::Land;
using flight_interfaces::msg::FlightState;

class LandHere : public mission_executor::ActionNode<Land>
{
public:
  using ActionNode::ActionNode;
  static BT::PortsList providedPorts()
  {
    return providedBasicPorts(
      {BT::InputPort<std::string>("execution_id"), BT::InputPort<double>("timeout_s")});
  }
  bool setGoal(Goal & goal) override
  {
    return read<std::string>("execution_id", goal.execution_id) &&
           read<double>("timeout_s", goal.timeout_s);
  }
  BT::NodeStatus onResult(const Result & result) override
  {
    return result.success ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
  }
};

class OnGround : public mission_executor::ConditionNode<FlightState>
{
public:
  using ConditionNode::ConditionNode;
  bool check(const FlightState & state) override { return state.landed; }
};

}  // namespace

BT_REGISTER_ROS_NODES(factory, params)
{
  factory.registerNodeType<LandHere>("LandHere", params);
  factory.registerNodeType<OnGround>("OnGround", params);
}
```

```xml
<LandHere action_name="/flight/land" execution_id="{execution_id}" timeout_s="60"/>
<OnGround topic_name="/flight/state" max_age_s="2"/>
```

A service node names its server in the port `service_name`:

```xml
<BeginExecution service_name="/flight/begin_execution" execution_id="{execution_id}"/>
```

In CMake, find `mission_executor` and link `mission_executor::ros_nodes`, as
[the example](../src/downstream_example/CMakeLists.txt) does.

**Stopping an action** never waits. The node asks the server to cancel and forgets the goal in
the same tick. If the server accepts the goal only later, the cancel follows then. Late answers
to an old goal cannot reach the next one. The next goal can therefore arrive before the server
has finished cancelling: the server decides what happens then. Today's flight adapter lands on
every cancel, so do not replace a flight goal in the air yet.

**A failure** is logged with its reason, such as `GoTo (/flight/go_to) failed: refused`. The
others are `no server`, `timed out`, `aborted`, `cancelled by the server` and `invalid input`,
followed by the message of the result if there is one. Override `onFailure(failure)` to go on
anyway. The timeout covers only the answer to the request. Once a goal is accepted, its result
may take any time, also when the server has died. Put a `TimeLimit` around the node to limit
that.

**Every hook that returns a status** (`onResult`, `onResponse`, `onFailure`) must return
`SUCCESS` or `FAILURE`. The goal is already over, so there is nothing to keep waiting for.
Anything else is an error that names the node and ends the mission.

**A condition** looks at the newest message only. It is true while `check()` accepts that
message and the message arrived at most `max_age_s` ago (default 0.5 s). Choose an age of
several message periods, so that a tree that ticks faster than the messages arrive does not
flicker. Write `topic_name` in the tree itself, not as a parameter of the mission: the node
subscribes when the tree is created, and the parameters from the mission's YAML file arrive only
after that.

Two conditions for `vision_msgs/Detection3DArray` are included. Both have the port `topic_name`:

| Node | True |
|---|---|
| `TargetVisible` | While the newest detections contain a target. False at once when the detector reports nothing, and after `max_age_s` when it is silent |
| `TargetDetected` | Once a target was seen, even between two ticks. Each node in the tree has its own memory, from the creation of the tree until the mission ends. The clock plays no part: it stays true when the clock goes back |
