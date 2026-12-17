# Deployment boundaries

The first supported runtime is one Linux x86-64 computer and one Docker container. Gazebo, PX4 SITL, XRCE-DDS Agent, ROS nodes, RViz, and tests are all containerized. The host supplies Docker and the Compose plugin for the primary walkthrough, plus [graphics access](graphics.md) and X11 authentication for GUI mode. The [Docker-only path](docker-only-walkthrough.md) does not require Compose. No networked multi-computer deployment is in scope.

The ARM64 companion Dockerfile builds the ROS application and matching `px4_msgs` on a native ARM64 runner. It does not claim to run PX4 SITL or Gazebo on a Pi. A real Pi deployment would connect the ROS adapter to a separate PX4 flight controller over a selected, tested XRCE-DDS transport. The real camera publisher would publish calibrated `Image` and `CameraInfo` on the same ROS topics as simulation. Device access, libcamera stack, camera model, calibration, optical transform, and flight controller wiring need a hardware-specific experiment. No real-flight command should be inferred from the simulation defaults.

The planned two-container variant stays on one desktop. Move simulator/PX4/Agent into one service and ROS application into another, then compare it with the current single-container baseline using the same scenarios. Introduce network or DDS configuration only when that experiment justifies the split.
