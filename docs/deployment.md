# Deployment boundaries

The first supported runtime is one Linux x86-64 computer and one Docker container. Gazebo, PX4 SITL, XRCE-DDS Agent, ROS nodes, RViz, and tests are all containerized. The host supplies Docker and the Compose plugin for the primary walkthrough, plus [graphics access](graphics.md) and X11 authentication for GUI mode. The [Docker-only path](docker-only-walkthrough.md) does not require Compose. No networked multi-computer deployment is in scope.

## Desktop clock and domain

The simulator entrypoint starts and supervises the Gazebo clock bridge for every
scenario, including camera-free vehicles. It starts the camera bridge only when
needed. The application launch file reads the resolved scenario from
`/run/reference/scenario.json` and defaults to `use_sim_time:=true`. Setting
`use_sim_time:=false` on `ros2 launch reference_missions demo.launch.py` selects
system timestamps and steady elapsed time for the adapter without starting Gazebo.
Keep simulation on the default clock. A node exit still shuts down the application
graph. The desktop entrypoint also stops the other processes if a component exits.

Compose uses ROS domain 0 by default. To select a different domain, start with
`ROS_DOMAIN_ID=42 tools/demo up x500_down`. The same value reaches the ROS nodes
and PX4's `UXRCE_DDS_DOM_ID` at startup. Reserve domains 171–180 for mock ROS tests.
A different domain does not isolate Gazebo or PX4 ports, so run one demo at a time.

## Companion and split deployment

The ARM64 companion Dockerfile builds the ROS application and matching `px4_msgs` on a native ARM64 runner. It does not claim to run PX4 SITL or Gazebo on a Pi. A real Pi deployment would connect the ROS adapter to a separate PX4 flight controller over a selected, tested XRCE-DDS transport. The real camera publisher would publish calibrated `Image` and `CameraInfo` on the same ROS topics as simulation. Device access, libcamera stack, camera model, calibration, optical transform, and flight controller wiring need a hardware-specific experiment. No real-flight command should be inferred from the simulation defaults.

The planned two-container variant stays on one desktop. Move simulator/PX4/Agent into one service and ROS application into another, then compare it with the current single-container baseline using the same scenarios. Introduce network or DDS configuration only when that experiment justifies the split.
