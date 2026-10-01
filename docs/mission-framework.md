# Mission composition and execution

A scenario selects vehicle, world, camera mapping, a ROS launch resource, and an installed
mission configuration. `reference_missions/config` supplies YAML parameters; its `trees`
directory supplies BT XML. ROS launch owns the persistent node graph. The tree coordinates
tasks; the Python adapter alone owns PX4 messages and recovery. Perception publishes observations.

Select examples at startup: `tools/demo up x500_down --mission route`, or use
`mission_route`, `mission_hover`, and the regression scenario `mission_multi_flight`.
Then run `tools/demo mission` explicitly. Repeat after confirmed landing without restarting
Gazebo; `tools/demo up x500_down --restart` recreates the whole simulation.

## Flight context

`/flight/begin_execution` reserves a fresh execution identifier and captures PX4's estimated
local position. Each Takeoff/GoTo/Land goal carries that identifier. GoTo uses mission-relative
ENU meters, with axes parallel to the world rather than rotated by takeoff heading. The origin
stays fixed across land/rearm segments; a new mission captures a new origin. Takeoff height is
above the current grounded altitude. Land descends at the current location; the tree first
moves to its desired landing destination. Estimator and clock resets invalidate the context.

`/flight/finish_execution` releases safe executions or requests bounded landing recovery.
Cancellation is not confirmed safe until fresh landed/disarmed telemetry is received. An
unconfirmed recovery rejects new commands; use a full restart or explicitly re-establish
safe state through the completion service. Holds use simulation time. Action/recovery/mission
watchdogs use wall time. No tree or vision node sends stabilization or rate commands.

## Official BT integration

BehaviorTree.ROS2 is pinned at `6c6aa078ee7bc52fec98984bed4964556abf5beb`, qualified locally
with Jazzy BT.CPP 4.10.0. A small tracked patch runs the completion hook on exceptions and
corrects action-handle initialization/assignment. The official action/service wrappers and
plugin loader remain in use. `mission_executor/plugins` holds flight task plugins; XML uses
explicit ROS action/service names. `/mission/execute` is the upstream ExecuteTree action.
The active scenario permits only its selected tree and an empty payload; it rejects overlap.

Inspect `/flight/state`, `/mission/state`, and `/mission/transitions`. Transition messages
carry execution, tree, node UID/name, and old/new status. Logs contain the same transitions.
The upstream server provides a Groot2 socket, but no Groot2 GUI is bundled. FOSS graphical
viewer work remains deferred; execution never depends on a viewer.
