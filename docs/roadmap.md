# Versioned roadmap

## v0.1: reference demonstration

One pinned container, four stock scenarios, explicit one-waypoint BT mission, stable camera topics, default and matrix tests, and English guides. The private repository is configured as a GitHub template; keep the default demonstration repeatable as it evolves.

## v0.2: same-machine deployment comparison

Split PX4/Gazebo/Agent from the ROS application into two containers. Reuse scenarios and ROS actions/topics. Compare mission success, camera frame rate, action latency, startup reliability, CPU, memory, and Gazebo real-time factor against v0.1. Adopt the split only if its dependency or operational benefit justifies added networking work. No multi-machine target is implied.

## v0.3: fiducial localization

Estimate a marker's 3D pose from calibrated images, publish transforms with stale-target handling, and compare ROS-generated position targets against [PX4 precision landing](https://docs.px4.io/main/en/advanced_features/precland). Do not make camera observations control flight until transforms, latency, and loss behavior are demonstrated.

## v0.4: alternative PX4 integration

Evaluate a C++ offboard adapter and the [PX4 ROS 2 control interface](https://docs.px4.io/main/en/ros2/px4_ros2_control_interface) against the existing actions. Keep the supported high-level flight boundary. Review interface stability and version compatibility separately.

## ARM64 / Raspberry Pi pathway

The companion image checks architecture portability of the ROS application. A chosen Pi, camera, flight controller, transport, device mapping, camera calibration, and PX4 link are prerequisites for hardware validation. The simulated `Image`/`CameraInfo` contract should survive the source swap, but neither camera operation nor real flight is claimed by the image build.
