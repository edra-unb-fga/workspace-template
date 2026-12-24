# Roadmap

The goal is a foundation that other workspaces can build missions on: predictable flight, reusable tree parts, clear perception and vehicle interfaces, and working examples of each. [Issue #1](https://github.com/edra-unb-fga/workspace-template/issues/1) holds the plan and its order. This page only says where things stand. The [decision ledger](decisions/README.md) holds what was decided, what is open and what waits.

## Works today

- Simulated flights in two containers, with takeoff, go-to and land as ROS actions, and missions as behaviour trees.
- Four PX4 vehicles, four worlds, and scenario files that combine them.
- Calibrated camera images, and ArUco markers reported as poses. No mission uses them to fly yet.
- Checks that fly the drone and judge the flight, the landing and the camera, also on hosted runners.
- `core` builds and passes its tests on ARM64. No Raspberry Pi, camera or flight controller has been connected.

## Next: January foundation

| Step | Issues |
| --- | --- |
| Switch to the [agreed flight behaviour](flight-behaviour.md) | [#88](https://github.com/edra-unb-fga/workspace-template/issues/88), [#91](https://github.com/edra-unb-fga/workspace-template/issues/91), [#92](https://github.com/edra-unb-fga/workspace-template/issues/92) |
| Fail well | [#93](https://github.com/edra-unb-fga/workspace-template/issues/93), [#94](https://github.com/edra-unb-fga/workspace-template/issues/94) |
| Vehicles, arenas, flight without GPS | [#95](https://github.com/edra-unb-fga/workspace-template/issues/95), [#96](https://github.com/edra-unb-fga/workspace-template/issues/96), [#97](https://github.com/edra-unb-fga/workspace-template/issues/97) |
| Reuse between packages and workspaces | [#98](https://github.com/edra-unb-fga/workspace-template/issues/98), [#99](https://github.com/edra-unb-fga/workspace-template/issues/99) |
| Honest detections and remembered targets | [#100](https://github.com/edra-unb-fga/workspace-template/issues/100), [#101](https://github.com/edra-unb-fga/workspace-template/issues/101) |
| Missions that land on markers | [#102](https://github.com/edra-unb-fga/workspace-template/issues/102), [#32](https://github.com/edra-unb-fga/workspace-template/issues/32), [#103](https://github.com/edra-unb-fga/workspace-template/issues/103) |

After the first mission ([#32](https://github.com/edra-unb-fga/workspace-template/issues/32)) comes the `v0.2.0` release with published images.
