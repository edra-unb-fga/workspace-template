# Architecture

One Docker container hosts Gazebo Jetty, PX4 v1.18.0 SITL built from its pinned release commit, Micro XRCE-DDS Agent 2.4.x (isolated in `/opt/microxrce-install`), and ROS 2 Lyrical on Ubuntu 26.04. PX4's built-in client connects to the local Agent on UDP 8888. The container runs the simulator and adapter on startup; the mission is a separate explicit command. `ros_gz_bridge` maps the selected stock camera's actual Gazebo topics to fixed ROS topics.

Gazebo `/clock` is bridged to ROS, the flight adapter and mission use `use_sim_time`, and PX4 XRCE-DDS time synchronization is disabled. Gazebo is then the common simulation clock even when the host runs far below real time, as described in the [PX4 ROS 2 time guide](https://docs.px4.io/main/en/ros2/user_guide). Wall-clock deadlines still bound action ownership if the simulation stalls.

```mermaid
flowchart LR
  B[BehaviorTree.CPP mission] -->|Takeoff / GoTo / Land actions| A[Python flight adapter]
  A -->|Offboard heartbeat, position setpoints, arm / land| P[PX4 SITL]
  P <--> G[Gazebo Jetty]
  P <--> X[XRCE-DDS Agent]
  G -->|image and camera info| R[ros_gz_bridge]
  R --> C[ROS camera consumer / RViz]
```

The ROS action contract keeps mission policy out of the PX4 message layer. BT nodes wait for action results without blocking the ROS executor, and cancellation asks the adapter to land. The adapter sends position targets and proof of life at 10 Hz, with a short bounded handoff between completed actions. If the mission process stalls or disappears, the adapter eventually stops the heartbeat; PX4's Offboard-loss response takes over. The startup sets `COM_OF_LOSS_T=1` second and `COM_OBL_RC_ACT=4` (Land) through PX4's supported `PX4_PARAM_*` environment override. This is a simulation setting, not a hardware flight policy.

The C++ mission runner uses the official [BehaviorTree.ROS2](https://behaviortree.dev/docs/ros2_integration/)
`TreeExecutionServer`, ROS action/service wrappers and a loadable flight-node plugin.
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

The first demo optimizes for one computer and one container. The next deployment experiment splits simulator/PX4/Agent from ROS application on the same machine, keeping scenarios and action/topic contracts. See [roadmap](roadmap.md).
