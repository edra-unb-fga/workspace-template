# EDRA PX4–ROS 2 reference starter

This private, forkable starter demonstrates one Linux x86-64 Docker container running PX4 v1.17.0 SITL, Gazebo Harmonic, Micro XRCE-DDS Agent, ROS 2 Jazzy, and an explicit BehaviorTree.CPP waypoint mission. The mission arms, takes off, flies to one local ENU point, holds, and lands. PX4 continues to stabilize the aircraft and handle its configured failsafes. No host ROS or PX4 installation is used.

Gazebo supplies the shared PX4/ROS simulation clock, so the control demo remains coherent when rendering makes simulation slower than wall time. Flight actions retain bounded wall-clock deadlines.

## Run the GUI demonstration

From the repository root (the directory containing `compose.yaml` and `tools/demo`), use a Linux x86-64 X11 desktop with Docker, the Docker Compose plugin, and `xauth`. The first source build is large. Check `docker compose version` before starting; if it is unavailable, use the [tested Docker-only GUI commands](docs/walkthrough.md#docker-only-gui-on-a-host-without-compose).

```bash
docker compose version
tools/demo build
tools/demo gui x500_down      # opens Gazebo and RViz; does not fly yet
tools/demo camera             # checks real ROS image and camera-info frames
tools/demo mission            # explicit takeoff, waypoint, hold, and landing
tools/demo down
```

Run `camera` and `mission` after Gazebo finishes loading; `mission` can take longer when rendering slows simulation. For an automated headless flight and camera check, use `tools/demo up x500_down`, then `tools/demo verify`, then `tools/demo down`. `tools/demo gui x500_front` and `tools/demo up x500_depth` select other stock vehicles. `tools/demo up x500_down --world aruco` is a validated world override. A change in vehicle camera type requires choosing the matching scenario.

The host launcher calls Docker only for setup and execution; it also uses shell, standard Unix utilities, Python standard library for reading generated JSON, and `xauth` for GUI mode. All ROS, PX4, Gazebo, and test commands run inside the container.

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

This repository is a GitHub template. Keep scenario variants in files in this repository; a separate worlds submodule is warranted only when the world assets gain independent users or releases.
