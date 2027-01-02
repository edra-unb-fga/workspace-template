# EDRA PX4–ROS 2 reference starter

[![ARM flight](https://github.com/edra-unb-fga/workspace-template/actions/workflows/arm-flight.yaml/badge.svg?branch=main)](https://github.com/edra-unb-fga/workspace-template/actions/workflows/arm-flight.yaml?query=branch%3Amain)

A forkable starter for drone missions with PX4 and ROS 2, on a simulated drone. Everything runs in two Docker containers, so the host needs no ROS, PX4 or Gazebo:

- **`sim`** has the simulated world: PX4 v1.18.0, Gazebo Jetty, the PX4–ROS link and RViz. It runs on x86-64.
- **`core`** has the ROS 2 Lyrical programs that fly the drone: missions as behaviour trees, the flight adapter and marker detection. It also builds for ARM64.

The default mission takes off, flies to one point, holds, and lands. PX4 stabilises the drone and keeps its own failsafes. Real hardware has not been flown.

To work in a separate project, [use published images](docs/published.md)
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

If startup warns that `net.core.rmem_max` is below 4 MiB, camera images may be lost. The warning names the fix, and the [camera page](docs/camera.md#transport-and-qos) explains it.

Run `camera` and `mission` after Gazebo has loaded. Intel and AMD graphics are used when available, otherwise software rendering, which is slow. The [walkthrough](docs/walkthrough.md#2-start-the-simulator) lists the options for drone, world, mission, graphics and speed.

Without a screen, this flies the same mission and checks flight, landing and camera:

```bash
tools/demo up x500_down
tools/demo verify
tools/demo down
```

`tools/demo help` lists all commands. The [walkthrough](docs/walkthrough.md) explains each step.

## Documentation

Read it as a [website](https://edra-unb-fga.github.io/workspace-template/) (development version) or here:

| Page | About |
| --- | --- |
| [Walkthrough](docs/walkthrough.md) | One mission from build to cleanup. |
| [Examples](docs/gui-audit.md) | Every scenario and what to look for |
| [Architecture](docs/architecture.md) | Containers, packages and how they connect. [Deployment](docs/deployment.md) has the network between them |
| [Builds](docs/building.md) | Building, editing code, which code runs |
| [Repairs](docs/repairs.md) | A bug found in your own workspace, back to this repository |
| [Scenarios](docs/scenarios.md) | World, mission and vehicle of a run. [Vehicles](docs/vehicles.md) has the drones, their cameras and limits |
| [Missions](docs/mission-framework.md) | Writing trees and nodes. [Watching a tree](docs/behavior-tree-observability.md), [RViz and recordings](docs/rviz.md) |
| [Flight control](docs/control-boundary.md) | Who may command the drone. [What it does](docs/flight-behaviour.md) in every situation, its [node](docs/flight-node.md), [PX4 settings](docs/px4-settings.md) and [localization without GPS](docs/localization.md) |
| [First flight of a real drone](docs/first-real-flight.md) | The computer on the drone, PX4's settings, the pilot's checklist and the order of tests. Not tried on hardware yet |
| [Camera](docs/camera.md) | Topics, calibration and ArUco markers |
| [Graphics](docs/graphics.md), [performance](docs/performance.md) | Drivers, speed and measurements |
| [Verification](docs/verification.md), [troubleshooting](docs/troubleshooting.md) | What the checks prove, and common problems |
| [Dependencies](docs/dependencies.md) | Pinned versions. |
| [Roadmap](docs/roadmap.md), [decisions](docs/decisions/README.md) | What comes next, what was decided and why |

To contribute, read [CONTRIBUTING.md](CONTRIBUTING.md). For your own project, start from [published images](docs/published.md) instead of a copy of this repository: repairs then arrive by changing one version number.
