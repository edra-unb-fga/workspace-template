# EDRA PX4–ROS 2 reference starter

This private, forkable starter demonstrates one Linux x86-64 Docker container running PX4 v1.17.0 SITL, Gazebo Harmonic, Micro XRCE-DDS Agent, ROS 2 Jazzy, and an explicit BehaviorTree.CPP waypoint mission. The mission arms, takes off, flies to one local ENU point, holds, and lands. PX4 continues to stabilize the aircraft and handle its configured failsafes. No host ROS or PX4 installation is used.

Gazebo supplies the shared PX4/ROS simulation clock, so the control demo remains coherent when rendering makes simulation slower than wall time. Flight actions retain bounded wall-clock deadlines.

## Run

Host prerequisites: Docker with the Compose plugin, a Linux x86-64 desktop, and sufficient disk/RAM for a source build and rendered camera simulation. The first build is large. For GUI mode, use an authenticated X11 session with `xauth`.

```bash
tools/demo build
tools/demo up                 # default: x500_down in edra_marker
tools/demo verify             # bounded world, flight, landing, and camera test
tools/demo down
```

`tools/demo mission` starts the flight explicitly without running the camera test. `tools/demo gui x500_front` starts the same container with Gazebo and RViz on X11. `tools/demo up x500_depth` selects the depth camera. `tools/demo up x500_down --world aruco` is a validated override. A change in vehicle camera type requires choosing the matching scenario, rather than silently breaking the sensor contract.

The host launcher calls Docker only for setup and execution; its only other dependencies are shell, Python standard library for reading generated JSON, and `xauth` for GUI mode. All ROS, PX4, Gazebo, and test commands run inside the container.

## Packages

| Package | Role |
| --- | --- |
| `edra_interfaces` | Cancellable takeoff, go-to, and land ROS actions |
| `edra_px4` | Sole PX4 Offboard owner; ENU/NED conversion, heartbeat, timeouts |
| `edra_mission_bt` | C++ BehaviorTree.CPP sequence and ROS action clients |
| `edra_camera` | Actual Image/CameraInfo frame observer |
| `edra_sim` | Project world and future project-owned models |
| `edra_bringup` | Saved RViz view and inspection launch |

See [architecture](docs/architecture.md), [scenario contract](docs/scenarios.md), [flight control boundary](docs/control-boundary.md), [camera contract](docs/camera.md), [walkthrough](docs/walkthrough.md), [verification](docs/verification.md), and [roadmap](docs/roadmap.md).

The [deployment guide](docs/deployment.md) describes the limited ARM64 companion path and the future same-machine container split.
The [dependency record](docs/dependencies.md) lists the source and base image pins.

The repository is intended to become a GitHub template once the default flight and full variant matrix are stable. Keep scenario variants in files in this repository; a separate worlds submodule is warranted only when the world assets gain independent users or releases.
