# Architecture

One Docker container hosts Gazebo Harmonic, PX4 v1.17.0 SITL built from its pinned release commit, Micro XRCE-DDS Agent v2.4.3, and ROS 2 Jazzy. PX4's built-in client connects to the local Agent on UDP 8888. The container runs the simulator and adapter on startup; the mission is a separate explicit command. `ros_gz_bridge` maps the selected stock camera's actual Gazebo topics to fixed ROS topics.

Gazebo `/clock` is bridged to ROS, the flight adapter and mission use `use_sim_time`, and PX4 XRCE-DDS time synchronization is disabled. Gazebo is then the common simulation clock even when the host runs far below real time, as described in the [PX4 ROS 2 time guide](https://docs.px4.io/v1.17/en/ros2/user_guide). Wall-clock deadlines still bound action ownership if the simulation stalls.

```mermaid
flowchart LR
  B[BehaviorTree.CPP mission] -->|Takeoff / GoTo / Land actions| A[Python flight adapter]
  A -->|Offboard heartbeat, position setpoints, arm / land| P[PX4 SITL]
  P <--> G[Gazebo Harmonic]
  P <--> X[XRCE-DDS Agent]
  G -->|image and camera info| R[ros_gz_bridge]
  R --> C[ROS camera consumer / RViz]
```

The ROS action contract keeps mission policy out of the PX4 message layer. BT nodes wait for action results without blocking the ROS executor, and cancellation asks the adapter to land. The adapter sends position targets and proof of life at 10 Hz, with a short bounded handoff between completed actions. If the mission process stalls or disappears, the adapter eventually stops the heartbeat; PX4's Offboard-loss response takes over. The startup sets `COM_OF_LOSS_T=1` second and `COM_OBL_RC_ACT=4` (Land) through PX4's supported `PX4_PARAM_*` environment override. This is a simulation setting, not a hardware flight policy.

The C++ mission runner uses BehaviorTree.CPP directly with `rclcpp_action` clients. [BehaviorTree.ROS2](https://behaviortree.dev/docs/ros2_integration/) offers reusable ROS action wrappers and is a reasonable future swap if the tree grows. The Python adapter can likewise be replaced by a tested C++ implementation behind the same actions. PX4's [ROS 2 control interface](https://docs.px4.io/main/en/ros2/px4_ros2_control_interface) is a further path, but portions remain experimental and require a separate compatibility review.

The first demo optimizes for one computer and one container. The next deployment experiment splits simulator/PX4/Agent from ROS application on the same machine, keeping scenarios and action/topic contracts. See [roadmap](roadmap.md).
