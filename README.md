# EDRA PX4–ROS 2 reference starter

This private, forkable starter demonstrates a two-container split architecture on Linux x86-64 Docker: a **`sim` sidecar** (`reference-sim:local`, `amd64`) running PX4 v1.18.0 SITL, Gazebo Jetty, Micro XRCE-DDS Agent, `ros_gz_bridge`, and RViz2, paired over an isolated Docker bridge network (`N2`) with a swappable **`core` container** (`reference-core:local`, multi-arch `amd64`/`arm64`) running ROS 2 Lyrical, the Python flight adapter, BehaviorTree.CPP mission execution, and calibrated perception. The default mission arms, takes off, flies to one local ENU point, holds, and lands. Route and hover missions are also selectable. PX4 continues to stabilize the aircraft and handle its configured failsafes. No host ROS or PX4 installation is used.

Gazebo supplies the shared PX4/ROS simulation clock, so the control demo remains coherent when rendering makes simulation slower than wall time. Flight limits count in that clock, too.

## Run the GUI demonstration

From the repository root (the directory containing `compose.yaml` and `tools/demo`), use a Linux x86-64 X11 desktop with Docker, the [Docker Compose plugin](https://docs.docker.com/compose/install/linux/), and `xauth`. Accessible Intel/AMD graphics is selected automatically; use the [graphics guide](docs/graphics.md) for host checks, software fallback or NVIDIA. The first source build is large. The separate [Docker-only walkthrough](docs/docker-only-walkthrough.md) works on a host without Compose.

```bash
docker compose version
tools/demo build
tools/demo gui x500_down  # opens Gazebo and RViz at a requested 1x; does not fly yet
# Accessible Intel/AMD /dev/dri is used automatically; otherwise a warning explains software fallback.
# Force software: add --software. NVIDIA: add --nvidia (hardware unverified).
# To reduce simulation speed: add --max-rtf 0.5.
# Another drone? Replace x500_down with x500_front, x500_depth, or x500.
# Another world? Add --world aruco.
# Another mission? Add --mission route or --mission hover.
tools/demo camera            # checks real ROS image and camera-info frames
tools/demo mission           # explicit takeoff, waypoint, hold, and landing
# tools/demo land            # from another terminal: land now, also when the mission program hangs
tools/demo down
```

Run `camera` and `mission` after Gazebo finishes loading. The [Compose walkthrough](docs/walkthrough.md) shows the complete run and inspection path; [GUI replay](docs/gui-audit.md) lists every mission and perception example for review. `--dri` requires an accessible Intel/AMD render device; `--max-rtf` caps the requested simulation rate to 0.25–1.0. For an automated headless flight and camera check, use `tools/demo up x500_down`, `tools/demo verify`, then `tools/demo down`.

The host launcher calls Docker only for setup and execution; it also uses shell, standard Unix utilities, Python standard library for reading generated JSON, and `xauth` for GUI mode. All ROS, PX4, Gazebo, and test commands run inside the container.

## Packages

| Package | Role |
| --- | --- |
| `flight_interfaces` | Messages of the flight contract: takeoff, go-to, hold and land actions, mission begin and end, vehicle state |
| `px4_flight_adapter` | The [flight node](docs/flight-node.md), sole PX4 Offboard owner: flight decisions, frames, heartbeat, limits |
| `mission_executor` | Official BT.ROS2 execution server, task plugins and transition logging |
| `reference_missions` | Selectable XML trees and scenario launch/configuration resources |
| `downstream_example` | Copyable mission resources and a package-local C++ BT plugin |
| `camera_tools` | Actual Image/CameraInfo frame observer |
| `aruco_perception` | Calibrated optical/body fiducial observations; no flight control |
| `reference_sim` | Project world and future project-owned models |
| `reference_bringup` | Saved RViz view and inspection launch |

See [architecture](docs/architecture.md), [scenario contract](docs/scenarios.md), [flight control boundary](docs/control-boundary.md), [flight behaviour](docs/flight-behaviour.md), [flight node](docs/flight-node.md), [camera contract](docs/camera.md), [walkthrough](docs/walkthrough.md), [local builds](docs/building.md), [graphics setup](docs/graphics.md), [performance](docs/performance.md), [Behavior Tree observability](docs/behavior-tree-observability.md), [verification](docs/verification.md), [mission extension](docs/mission-framework.md), and [roadmap](docs/roadmap.md).

The [deployment guide](docs/deployment.md) describes the `N2` split networking contract between `sim` and `core`, the shared multi-arch `core` image (`amd64` + `arm64`), and real-hardware boundary assumptions.
The [dependency record](docs/dependencies.md) lists the source and base image pins.

This repository is a GitHub template. Keep scenario variants in files in this repository; a separate worlds submodule is warranted only when the world assets gain independent users or releases.
