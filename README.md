# EDRA PX4–ROS 2 reference starter

[![ARM flight](https://github.com/edra-unb-fga/workspace-template/actions/workflows/arm-flight.yaml/badge.svg?branch=main)](https://github.com/edra-unb-fga/workspace-template/actions/workflows/arm-flight.yaml?query=branch%3Amain)

A forkable starter for drone missions with PX4 and ROS 2, on a simulated drone. Everything runs in two Docker containers, so the host needs no ROS, PX4 or Gazebo:

- **`sim`** has the simulated world: PX4 v1.18.0, Gazebo Jetty, the PX4–ROS link and RViz. It runs on x86-64.
- **`core`** has the ROS 2 Lyrical programs that fly the drone: missions as behaviour trees, the flight adapter and marker detection. It also builds for ARM64.

The default mission takes off, flies to one point, holds, and lands. PX4 stabilises the drone and keeps its own failsafes. Real hardware has not been flown.

To work in a separate project, [use published images](docs/published.md) when available
or [copy the example from a local build](example_workspace/README.md).

## Run the demonstration

You need a Linux x86-64 host with Docker Engine 28 or newer, the [Docker Compose plugin](https://docs.docker.com/compose/install/linux/) and Python 3.11 or newer. The GUI also needs an X11 desktop and `xauth`. The first build compiles PX4 and takes long; the finished images use about 11 GB. Windows and macOS are not supported, and AMD and NVIDIA graphics are experimental: see [which computers work](docs/graphics.md#which-computers-work).

```bash
docker compose version
tools/demo build
tools/demo gui x500_down     # opens Gazebo and RViz; does not fly yet
tools/demo camera            # checks real camera images and calibration
tools/demo mission           # take off, fly to a point, hold, land
# tools/demo land            # in another terminal: land now, also when the mission program hangs
tools/demo down
```

If startup warns that `net.core.rmem_max` is below 4 MiB, camera images may be lost. Linux 6.18 and newer default to 4 MiB. To raise a lower limit permanently, run this on the host:

```bash
echo net.core.rmem_max=4194304 | sudo tee /etc/sysctl.d/99-edra-camera.conf && sudo sysctl --system
```

Containers that already run keep the old limit until `tools/demo up --restart`.

Run `camera` and `mission` after Gazebo has loaded. Intel and AMD graphics are used when available, otherwise software rendering, which is slow. Options for `gui`:

| To change | Use |
| --- | --- |
| Drone | `x500_front`, `x500_depth` or `x500` (no camera) instead of `x500_down`, or `--vehicle x500_depth_down` / `--vehicle x500_vision` (no GPS) |
| World | `--world aruco` |
| Mission | `--mission route` or `--mission hover` |
| Graphics | `--software`, or `--nvidia` (never tried on hardware); see [graphics](docs/graphics.md) |
| Speed | `--max-rtf 5` requests five times real speed (0.25 to 5, default 1). See the speed reached with `tools/demo measure` |

Without a screen, this flies the same mission and checks flight, landing and camera:

```bash
tools/demo up x500_down
tools/demo verify
tools/demo down
```

`tools/demo help` lists all commands. The [walkthrough](docs/walkthrough.md) explains each step.

## Documentation

| Page | About |
| --- | --- |
| [Walkthrough](docs/walkthrough.md) | One mission from build to cleanup. [Without Compose](docs/docker-only-walkthrough.md) |
| [Examples](docs/gui-audit.md) | Every scenario and what to look for |
| [Architecture](docs/architecture.md) | Containers, packages and how they connect. [Deployment](docs/deployment.md) has the network between them |
| [Builds](docs/building.md) | Building, editing code, which code runs |
| [Scenarios](docs/scenarios.md) | World, mission and vehicle of a run. [Vehicles](docs/vehicles.md) has the drones, their cameras and limits |
| [Missions](docs/mission-framework.md) | Writing trees and nodes. [Watching a tree](docs/behavior-tree-observability.md) |
| [Flight control](docs/control-boundary.md) | Who may command the drone. [What it does](docs/flight-behaviour.md) in every situation, its [node](docs/flight-node.md), [PX4 settings](docs/px4-settings.md) and [localization without GPS](docs/localization.md) |
| [Camera](docs/camera.md) | Topics, calibration and ArUco markers |
| [Graphics](docs/graphics.md), [performance](docs/performance.md) | Drivers, speed and measurements |
| [Verification](docs/verification.md), [troubleshooting](docs/troubleshooting.md) | What the checks prove, and common problems |
| [Dependencies](docs/dependencies.md) | Pinned versions. [Older released image](docs/released-baseline.md) |
| [Roadmap](docs/roadmap.md), [decisions](docs/decisions/README.md) | What comes next, what was decided and why |

To contribute, read [AGENTS.md](AGENTS.md) and the [workflow](.github/WORKFLOW.md). This repository is a GitHub template: until images are published, start your own project from a copy of it.
