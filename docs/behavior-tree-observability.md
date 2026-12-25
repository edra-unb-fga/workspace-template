# Behavior Tree state and viewers

The mission executor uses the official [BehaviorTree.ROS2 execution server and task wrappers](https://behaviortree.dev/docs/ros2_integration/). Each mission has a fresh `run-<UUIDv4>` ID, independent of process and machine uptime. The field `mission_id` carries it. Its custom status logger publishes every node transition on `/mission/transitions` and writes the same information to container logs. `/mission/state` publishes the life of the mission, why it failed and whether the drone is confirmed down; `/flight/state` says who is in control, the phase, and why the drone is not ready.

Before the first mission, the executor publishes `ready` once on `/mission/state` when the selected tree is registered and a fresh `/flight/state` says that a mission can be asked for. The message names the mission and has an empty `mission_id`. After the first admission, flight updates never republish `ready`. A late transient-local subscriber sees the latest terminal state (`succeeded`, `failed`, `cancelled` or `recovery_unconfirmed`) until the next admission. Check fresh `/flight/state` separately before attempting another flight.

## Inspect and record a run

Start a scenario, then open `tools/demo shell`. In that container shell:

```bash
ros2 topic echo /mission/transitions    # live node UID/name and previous/current status
# Ctrl-C, then inspect the latest lifecycle state:
ros2 topic echo --once /mission/state --qos-durability transient_local --qos-reliability reliable
ros2 topic echo --once /flight/state
# Record before sending tools/demo mission from another host terminal:
timeout --signal=INT 120 ros2 bag record -o /artifacts/mission-state --topics \
  /clock /mission/state /mission/transitions /flight/state
```

The transition publisher remains advertised between executions. Delivery is volatile: subscribe or start recording and allow DDS discovery before execution to retain the full trace. Late subscribers cannot retrieve earlier transitions. A timeout that sends SIGINT normally exits with code 124 even when rosbag finalizes successfully; inspect `ros2 bag info` and the files before treating that exit as a recording failure. Recording image topics can dominate bag size, so the focused trace above records only clock and state. The state topic is transient-local so a new observer can retrieve the latest lifecycle state. A cancelled or failed tree does not establish safe landing by itself; check the result detail and fresh landed/disarmed flight state. `tools/demo up ... --restart` saves previous container logs under `artifacts/restart-*.log` before recreating the simulation.

## Graphical viewer status

Groot2's GUI is not bundled. The remote viewer port (`groot2_port`) is off (`0`) by default so the execution server opens no Groot2 socket unless a port (`1..49151`) is configured explicitly, and this container does not expose monitoring ports to the host. [Groot2's free tier](https://www.behaviortree.dev/groot/) currently limits monitoring/replay to 20 nodes and is not FOSS. A future optional GUI integration must explicitly configure its ports and dependencies; flight never depends on a viewer.

The older [Groot](https://github.com/BehaviorTree/Groot) targets BT.CPP 3.8 and is unsuitable for the 4.x version used here. [Bosch Research's Apache-2.0 bt_tools](https://github.com/boschresearch/bt_tools) offers `bt_live`, but expects an fbl tree log and `/behavior_tree_log`. Our typed transition topic has a different contract. Compatibility and a translation/logging adapter must be evaluated before offering it as a runnable FOSS viewer. That graphical work is deferred; the ROS text/rosbag inspection above is available now.

## Other diagnostics, when needed

| Need | Tool | Current support |
|---|---|---|
| Verify image content, optical/body frames, observed marker geometry | RViz | Saved configuration bundled; see [camera](camera.md) |
| Find graph, action or QoS problems | ROS CLI | Bundled; see [walkthrough](walkthrough.md) |
| Replay numerical flight/latency signals | rosbag2, then PlotJuggler | Recording bundled; PlotJuggler is an optional follow-up |
| Track readiness and perception freshness | `/flight/state`, `/diagnostics` | Bundled messages; diagnostics dashboard optional |
| Inspect PX4 estimator/mode/parameters interactively | QGroundControl | Optional follow-up; MAVLink connectivity must be configured deliberately |
| Inspect a tree graph live | Groot2 or qualified FOSS viewer | Deferred |

Add optional tools to a derived/container profile when a specific diagnostic question warrants them. They are not prerequisites for the default demonstration.
