# Architecture

Two Docker Compose services run on the same host over an isolated internal Docker bridge network (`N2` / `sim_bus` with `ipc: private`, `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`, and `FASTDDS_BUILTIN_TRANSPORTS=UDPv4`):

- **`sim` (`reference-sim:local`, `amd64`, [`docker/entrypoint-sim.sh`](../docker/entrypoint-sim.sh)):** Hosts Gazebo Jetty, PX4 v1.18.0 SITL built from its pinned release commit, Micro XRCE-DDS Agent 2.4.x (isolated in `/opt/microxrce-install` with bundled FastDDS 2.14.8), `ros_gz_bridge` (`/clock`, selected camera streams, and optional evaluation ground-truth pose), `reference_sim`, `reference_bringup`, and RViz2 when GUI mode is active. PX4's built-in client connects to the local Agent on UDP 8888 inside `sim`, while the Agent speaks DDS across `sim_bus` (PX4's startup script takes the domain from `ROS_DOMAIN_ID`).
- **`core` (`reference-core:local`, multi-arch `amd64`/`arm64`, [`docker/entrypoint-core.sh`](../docker/entrypoint-core.sh)):** Starts after `sim` becomes healthy and hosts only the pure ROS 2 Lyrical application graph (`flight_interfaces`, `flight_interfaces_next`, `px4_flight_adapter`, `mission_executor`, `reference_missions`, `downstream_example`, `camera_tools`, `aruco_perception`), with zero PX4, Gazebo, RViz, or Agent binaries installed. The mission itself remains an explicit action request (`tools/demo mission`).

Gazebo `/clock` is bridged to ROS, the flight adapter and mission use `use_sim_time`, and PX4 XRCE-DDS time synchronization is disabled. Gazebo is then the common simulation clock even when the host runs far below real time, as described in the [PX4 ROS 2 time guide](https://docs.px4.io/main/en/ros2/user_guide). Wall-clock deadlines still bound action ownership if the simulation stalls.

```mermaid
flowchart LR
  subgraph core["core container (reference-core:local)"]
    B[BehaviorTree.CPP mission] -->|Takeoff / GoTo / Land actions| A[Python flight adapter]
    C[camera_tools / aruco_perception]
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

The ROS action contract keeps mission policy out of the PX4 message layer. BT nodes wait for action results without blocking the ROS executor, and cancellation asks the adapter to land. The adapter sends position targets and proof of life at 10 Hz, with a short bounded handoff between completed actions. If the mission process stalls or disappears, the adapter eventually stops the heartbeat; PX4's Offboard-loss response takes over. Startup sets that response to Land after 1 s, together with the other agreed [PX4 settings](px4-settings.md), and checks them in the running PX4 before ROS can reach it. This is a simulation setting, not a hardware flight policy.

The C++ mission runner uses the official [BehaviorTree.ROS2](https://behaviortree.dev/docs/ros2_integration/)
`TreeExecutionServer`, loadable plugins, and [its own base classes](mission-framework.md#write-a-node)
for action, service and condition nodes.
`reference_missions` supplies XML trees and configuration; the executor has no PX4 message
dependency. Select the mission before startup with `--mission waypoint`, `route`, `hover`
or `multi_flight`, then invoke `tools/demo mission`. Only the selected tree is admitted.
Mission state and node transitions appear on `/mission/state` and `/mission/transitions`.
The pinned upstream wrapper has a small tracked lifecycle patch for exceptions and
repeated action execution; see [dependencies](dependencies.md).

Each run reserves an execution ID through `/flight/begin_execution`. Its origin is fixed
at mission start, so all GoTo coordinates refer to the same local ENU origin even after
landing and rearming. Takeoff climbs above the current ground position. The adapter alone
owns Offboard and execution recovery. Success requires fresh landed/disarmed confirmation;
cancellation, timeout and estimator/clock resets request bounded landing recovery.
See [flight control](control-boundary.md) for this boundary.

The Python adapter can be replaced by a tested C++ implementation behind the same actions.
PX4's [ROS 2 control interface](https://docs.px4.io/main/en/ros2/px4_ros2_control_interface)
is a further path requiring a separate compatibility experiment.

## Package & Service Module Map

Every package under `src/` declares `<export><edra_service>` (`core`, `sim`, or `core-vision`), discovered by `tools/packages.py` and enforced by `EDRA012` and `EDRA014`.

| Package | Service (`edra_service`) | Owner | Purpose | Notes |
| --- | --- | --- | --- | --- |
| `flight_interfaces` | `core` | `platform` | Cancellable Takeoff/GoTo/Land actions, execution services, and `FlightState` | C++ interface package |
| `flight_interfaces_next` | `core` | `platform` | Messages of the [agreed flight behaviour](flight-behaviour.md), used by [`flight_node`](flight-node.md) only | Not in use yet. Replaces `flight_interfaces` |
| `px4_flight_adapter` | `core` | `platform` | Sole PX4 Offboard owner, ENU/NED conversion, heartbeat, and recovery | See [AGENTS.md](../src/px4_flight_adapter/AGENTS.md) |
| `mission_executor` | `core` | `platform` | Official BehaviorTree.ROS2 execution server, flight task plugins, base classes for mission nodes, transition logging | C++ executor + gtests |
| `camera_tools` | `core` | `platform` | Shared camera topic constants, `LatestSlot`/freshness helpers, `camera_frames` & `camera_probe`, and what every detector shares | Single source for camera topics and [detections](detections.md) |
| `reference_missions` | `core` | `template` | Selectable BT XML trees, scenario launch (`demo.launch.py`), camera extrinsics | `ament_cmake` in late core layer |
| `downstream_example` | `core` | `template` | Copyable mission resources and package-local C++ BT plugin | Example extension package |
| `aruco_perception` | `core` | `template` | Calibrated optical/body ArUco fiducial observations and an example detector; no flight control | Non-critical respawned observer |
| `reference_sim` | `sim` | `template` | Project Gazebo worlds and marker model templates | `sim` sidecar only |
| `reference_bringup` | `sim` | `template` | Saved RViz view and inspection launch (`inspect.launch.py`) | `sim` sidecar only |

This `sim` + `core` container split isolates simulator/PX4/Agent dependencies from the portable multi-arch ROS 2 application runtime on the same machine while preserving all scenario contracts, action/topic boundaries, and independent `core` restarts. See [deployment boundaries](deployment.md) and [roadmap](roadmap.md).
