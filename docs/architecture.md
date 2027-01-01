# Architecture

Two Docker Compose services run on the same host over an isolated internal Docker bridge network (`N2` / `sim_bus` with `ipc: private`, `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`, and `FASTDDS_BUILTIN_TRANSPORTS=UDPv4`):

- **`sim` (`reference-sim:local`, `amd64`, [`docker/entrypoint-sim.sh`](../docker/entrypoint-sim.sh)):** Hosts Gazebo Jetty, PX4 v1.18.0 SITL built from its pinned release commit, Micro XRCE-DDS Agent 2.4.x (isolated in `/opt/microxrce-install` with bundled FastDDS 2.14.8), `ros_gz_bridge` (`/clock`, selected camera streams, and optional evaluation ground-truth pose), `reference_sim`, `reference_bringup`, and RViz2 when GUI mode is active. PX4's built-in client connects to the local Agent on UDP 8888 inside `sim`, while the Agent speaks DDS across `sim_bus` (PX4's startup script takes the domain from `ROS_DOMAIN_ID`).
- **`core` (`reference-core:local`, multi-arch `amd64`/`arm64`, [`docker/entrypoint-core.sh`](../docker/entrypoint-core.sh)):** Starts after `sim` becomes healthy and hosts only the pure ROS 2 Lyrical application graph (`flight_interfaces`, `px4_flight_adapter`, `mission_executor`, `reference_missions`, `downstream_example`, `node_tools`, `camera_tools`, `aruco_perception`, `pad_perception`, `target_interfaces`, `target_map`), with zero PX4, Gazebo, RViz, or Agent binaries installed. The mission itself remains an explicit action request (`tools/demo mission`).

Gazebo `/clock` is bridged to ROS, the flight adapter and mission use `use_sim_time`, and PX4 XRCE-DDS time synchronization is disabled. Gazebo is then the common simulation clock even when the host runs far below real time, as described in the [PX4 ROS 2 time guide](https://docs.px4.io/main/en/ros2/user_guide). If the clock stops for 10 s, the flight node ends the mission.

```mermaid
flowchart LR
  subgraph core["core container (reference-core:local)"]
    B[BehaviorTree.CPP mission] -->|Takeoff / GoTo / Hold / Land actions| A[Python flight adapter]
    C[camera_tools / aruco_perception / pad_perception]
  end
  subgraph sim["sim sidecar (reference-sim:local)"]
    X[XRCE-DDS Agent] <--> P[PX4 SITL]
    P <--> G[Gazebo Jetty]
    G -->|clock, image, camera info| R[ros_gz_bridge]
    R --> V[RViz2 GUI]
  end
  A <-->|N2 UDPv4 DDS over sim_bus| X
  R -->|N2 UDPv4 DDS over sim_bus| A
  R -->|N2 UDPv4 DDS over sim_bus| C
```

The ROS action contract keeps mission policy out of the PX4 message layer. BT nodes wait for action results without blocking the ROS executor. A cancelled goal makes the drone brake and hover, and the end of a mission makes it land. The adapter sends position targets and proof of life at 20 Hz. If the mission process stalls or disappears, the adapter brakes and lands after 5 s. If the adapter itself stalls, its heartbeat stops and PX4's Offboard-loss response takes over. Startup sets that response to Land after 1 s, together with the other agreed [PX4 settings](px4-settings.md), and checks them in the running PX4 before ROS can reach it. This is a simulation setting, not a hardware flight policy.

The C++ mission runner uses the official [BehaviorTree.ROS2](https://behaviortree.dev/docs/ros2_integration/)
`TreeExecutionServer`, loadable plugins, and [its own base classes](mission-framework.md#write-a-node)
for action, service and condition nodes.
`reference_missions` supplies XML trees and configuration; the executor has no PX4 message
dependency. Select the mission before startup with `--mission waypoint`, `route`, `hover`,
`multi_flight`, `rough`, `targets` or `several_pads`, then invoke `tools/demo mission`. Only the selected tree is admitted.
Mission state and node transitions appear on `/mission/state` and `/mission/transitions`.
The pinned upstream wrapper has a small tracked lifecycle patch for exceptions and
repeated action execution; see [dependencies](dependencies.md).

The mission program and the flight adapter talk as the [flight behaviour](flight-behaviour.md)
says. Each mission has its own ID and begins with `BeginMission`, which fixes the start point, so
the frame `mission` stays the same after landing and taking off again. The adapter alone commands
PX4. Success requires that the drone is confirmed landed and disarmed. See
[flight context](mission-framework.md#flight-context) for the mission side, and the
[flight node](flight-node.md) for the adapter.

The Python adapter can be replaced by a tested C++ implementation behind the same actions.
PX4's [ROS 2 control interface](https://docs.px4.io/main/en/ros2/px4_ros2_control_interface)
is a further path requiring a separate compatibility experiment.

## Package & Service Module Map

Every package under `src/` declares `<export><edra_service>` (`core`, `sim`, or `core-vision`), discovered by `tools/packages.py` and enforced by `EDRA012` and `EDRA014`.

| Package | Service (`edra_service`) | Owner | Purpose | Notes |
| --- | --- | --- | --- | --- |
| `flight_interfaces` | `core` | `platform` | Messages of the [flight behaviour](flight-behaviour.md): goals, services, vehicle state, mission state and transitions | C++ interface package |
| `target_interfaces` | `core` | `platform` | Messages of the [target map](target-map.md): the target list and the mark service | C++ interface package |
| `px4_flight_adapter` | `core` | `platform` | The [flight node](flight-node.md): sole PX4 Offboard owner, flight decisions, frames, heartbeat | See [AGENTS.md](../src/px4_flight_adapter/AGENTS.md) |
| `mission_executor` | `core` | `platform` | Official BehaviorTree.ROS2 execution server, flight task plugins, base classes for mission nodes, transition logging | C++ executor + gtests |
| `target_map` | `core` | `platform` | [One entry for each real target](target-map.md), from any detector's sightings; says whether a landing is allowed. `mission_view` draws targets and state [for RViz](rviz.md) | Python nodes; the map runs when a scenario asks, `mission_view` always |
| `node_tools` | `core` | `platform` | What every Python node does the same way: [topic settings](#ros-topic-settings), settings fixed at the start, stopping cleanly, asking a service again | Depends on no camera or flight code |
| `camera_tools` | `core` | `platform` | Shared camera topic constants, `LatestSlot`/freshness helpers, `camera_frames` & `camera_probe`, and what every detector shares | Single source for camera topics and [detections](detections.md) |
| `reference_missions` | `core` | `template` | Selectable BT XML trees, scenario launch (`demo.launch.py`) | `ament_cmake` in late core layer |
| `downstream_example` | `core` | `template` | Copyable mission resources and package-local C++ BT plugin | Example extension package |
| `aruco_perception` | `core` | `template` | Calibrated optical/body ArUco fiducial observations and an example detector; no flight control | Non-critical respawned observer |
| `pad_perception` | `core` | `platform` | [Boxes from a trained model](detections.md#boxes-from-a-trained-model) and the [exact place of a boxed pad](detections.md#pads-from-their-drawings), from its drawing and real size; no flight control | Python nodes; run when a scenario asks |
| `reference_sim` | `sim` | `template` | Project Gazebo worlds, the `x500_depth_down` and `x500_vision_down` vehicle models and marker model templates | `sim` sidecar only |
| `reference_bringup` | `sim` | `template` | Saved [RViz views](rviz.md) and inspection launch (`inspect.launch.py`) | `sim` sidecar only |

This `sim` + `core` container split isolates simulator/PX4/Agent dependencies from the portable multi-arch ROS 2 application runtime on the same machine while preserving all scenario contracts, action/topic boundaries, and independent `core` restarts. See [deployment boundaries](deployment.md) and [roadmap](roadmap.md).

## ROS topic settings

The [Python profiles](../src/node_tools/node_tools/qos.py) and
[C++ profiles](../src/mission_executor/include/mission_executor/topics.hpp) use reliable,
volatile delivery and keep the last N samples unless listed otherwise. Sensor data means
best effort, volatile, depth 5. The simulator has its own [bridge](../tools/bridge.py).

| Topic | Publisher | Subscribers |
| --- | --- | --- |
| Flight state, odometry and goal | 10 | 10, verification 1, pose and map history 50, tree inputs sensor data |
| Mission progress | 10 | Keep all at the adapter |
| Mission state, transitions | 1 transient local, 100 respectively | Mission client reads state at 1 transient local |
| PX4 commands and telemetry | Commands 10 | Adapter reads telemetry best effort 50, probes sensor data, recorder reads commands at 100 |
| Images and calibration | Sensor data, calibration 128 | Sensor data, image evaluation best effort 32, calibration probes best available 128 |
| Search area and lanes | 1 transient local | RViz |
| Detections, markers, diagnostics and targets | 10, error relay 50 | Probes 10, map 50, tree inputs and relay sensor data |
| TF and static TF | ROS TF defaults | Pose history 100, static transient local, tree inputs sensor data |
