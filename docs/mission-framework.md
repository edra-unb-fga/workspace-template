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
completion service. Holds use simulation time. Action/recovery/mission watchdogs use wall
time. No tree or vision node sends stabilization or rate commands.

## Clocks and blocking

`RosActionNode` and `RosServiceNode` measure their request timeouts on the ROS node
clock. With `use_sim_time`, a paused simulator stops those clocks. At a real-time
factor of 0.25, one simulated second takes about four wall seconds. The adapter
still enforces its own action and recovery deadlines in wall time.

`TreeExecutionServer` schedules ticks on a steady clock. The executor checks
`mission_timeout_s` on that clock between ticks. It cannot interrupt a blocked
tick. Keep synchronous plugins brief and return `RUNNING` while asynchronous
work is pending. Never sleep, spin or wait for a flight result in a tick or
callback ([EDRA004](linting.md#edra004--non-blocking-callbacks)).

The launch graph treats `camera_frames` as flight-critical alongside the adapter
and mission runner. Each has a targeted exit handler that shuts down the graph.
Perception observers respawn independently after two seconds. Keep observers
outside the critical shutdown handlers ([EDRA009](linting.md#edra009--launch-fault-isolation)).

## Official BT integration

BehaviorTree.ROS2 is pinned at `6c6aa078ee7bc52fec98984bed4964556abf5beb`, qualified locally
with Lyrical `ros-lyrical-behaviortree-cpp` (`4.10.*` or `4.11.*`, enforced at build time by `docker/check-bt-version.sh` on both desktop and ARM64 images). A small tracked patch runs the completion hook on exceptions,
joins `TreeExecutionServer`'s worker thread on destruction, and
corrects action-handle initialization/assignment. The official action/service wrappers and
plugin loader remain in use. `mission_executor/plugins` holds flight task plugins; XML uses
explicit ROS action/service names. `/mission/execute` is the upstream ExecuteTree action.
The active scenario permits only its selected tree and an empty payload; it rejects overlap.
The launch file sets `ros_plugins_timeout: 5000` (milliseconds) for ROS action and service
plugins, covering server discovery and request timeouts.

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
tools/demo dev-build --packages-select downstream_example
tools/demo up downstream_example --dev
tools/demo mission
tools/demo down
# Final gate executes installed resources without the mounted source overlay:
tools/demo build
tools/demo up downstream_example
tools/demo verify
tools/demo down
```

The mission resource's `plugins` lists `downstream_example/plugins`; the package's CMake
installs the library there. The executor adds those plugins alongside the flight plugins
and loads XML from the selected mission package's `trees` directory. Plugin libraries
are trusted code, so retain package-local paths and review them as application code.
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

The example plugin logs the execution ID and returns immediately. Synchronous tree nodes
must remain brief. Use the official asynchronous ROS action/service wrappers for cancellable,
long-lived work; never spin, sleep, or wait for flight completion in a tree's synchronous tick.
Keep PX4 command publishers out of mission/perception plugins. Scenario route points retain
their independently configured ENU z coordinate; they do not inherit another waypoint's height.
