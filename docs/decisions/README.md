# Decision ledger

What was decided, what is still open, and what waits, each with the reason. "Look again when" is advice for noticing that a decision has aged. It is not a gate, and nobody has to wait for it. Add or change a row in the pull request that makes the decision.

## Decided

| Decision | Why | Look again when | Source |
| --- | --- | --- | --- |
| Two containers: `sim` for the simulator, `core` for the ROS programs | `core` stays free of PX4 and Gazebo and also builds for ARM64. Camera delivery [did not get worse](../performance.md#measurements) | A real drone needs a different split | [#24](https://github.com/edra-unb-fga/workspace-template/issues/24) |
| Ubuntu 26.04, ROS 2 Lyrical, Gazebo Jetty and PX4 v1.18, all [pinned](../dependencies.md) | Long support, and OpenCV and NumPy come from the distribution | PX4, ROS or Gazebo publishes a release we need. Move them together | [#48](https://github.com/edra-unb-fga/workspace-template/issues/48) |
| Micro XRCE-DDS Agent 2.4, not 3 | PX4 v1.18's client speaks the 2.x protocol | The pinned PX4 uses protocol 3 by default | [#48](https://github.com/edra-unb-fga/workspace-template/issues/48) |
| Missions run on BehaviorTree.ROS2's execution server, with a small patch | Trees, plugins and the action interface are maintained elsewhere | The patch no longer applies, or upstream fixes the same faults | [#27](https://github.com/edra-unb-fga/workspace-template/issues/27) |
| Mission nodes use our own base classes | The upstream ones wait inside a tick and can call into a deleted node | Upstream nodes no longer block | [#90](https://github.com/edra-unb-fga/workspace-template/issues/90) |
| Only the flight adapter commands PX4 | Two senders could fight over the drone. A check (EDRA001) enforces it | Another adapter passes the same flight and failure checks | [#1](https://github.com/edra-unb-fga/workspace-template/issues/1), [#26](https://github.com/edra-unb-fga/workspace-template/issues/26) |
| New [flight behaviour](../flight-behaviour.md): stopping means brake and hold, and a takeover means silence | Today a cancel lands the drone, and the adapter answers a takeover with Land commands | A flight test shows a number or rule to be wrong. Not switched on until [#92](https://github.com/edra-unb-fga/workspace-template/issues/92) | [#86](https://github.com/edra-unb-fga/workspace-template/issues/86) |
| PX4's limits on acceleration, tilt and turning belong to the vehicle and are checked before flight | A goal sent to PX4 can only carry speeds. Changing PX4 settings in flight could leave a different drone behind | PX4 accepts these limits with a goal | [#86](https://github.com/edra-unb-fga/workspace-template/issues/86), [#88](https://github.com/edra-unb-fga/workspace-template/issues/88) |
| Marker landings use our own position goals, not PX4's precision landing | Precision landing needs a global position, and we also fly without GPS. Two ways to land would mean two owners of the descent | PX4's precision landing works without a global position | [#23](https://github.com/edra-unb-fga/workspace-template/issues/23) |
| PX4 keeps the only position estimate. We build no visual positioning here | A second estimate beside PX4 would contradict it. Own localization [feeds PX4 or adds a frame](../flight-behaviour.md#position-from-our-own-localization) | A project needs to fly on its own camera-based position | [#86](https://github.com/edra-unb-fga/workspace-template/issues/86), [#97](https://github.com/edra-unb-fga/workspace-template/issues/97) |
| Detectors only report what they see. The mission decides, and moves the drone through the adapter | Movement keeps one owner, and one detector can replace another | – | [#3](https://github.com/edra-unb-fga/workspace-template/issues/3) |
| The simulator's true position is for judging results, never for flying | A mission that uses it would only work in simulation. A check (EDRA002) enforces it | – | [#3](https://github.com/edra-unb-fga/workspace-template/issues/3) |
| The example that detected everyday objects with YOLO is gone | It was never shown to detect anything in our scenes | [#31](https://github.com/edra-unb-fga/workspace-template/issues/31) brings a detector trained for pads | [#31](https://github.com/edra-unb-fga/workspace-template/issues/31) |
| No trained models in Git or in the images | The images stay small, and a new model needs no new image | – | [#31](https://github.com/edra-unb-fga/workspace-template/issues/31), [#47](https://github.com/edra-unb-fga/workspace-template/issues/47) |
| This repository holds the platform and examples. Event-specific missions, datasets and models live in private workspaces | The platform stays public and reusable | – | [#1](https://github.com/edra-unb-fga/workspace-template/issues/1) |
| Workspaces will use published images instead of copying this repository | Fixes arrive with a new version instead of a merge by hand | The upgrade test in [#47](https://github.com/edra-unb-fga/workspace-template/issues/47) fails | [#47](https://github.com/edra-unb-fga/workspace-template/issues/47) |
| The release waits for the first mission | The mission is there to find what is wrong with the foundation | [#32](https://github.com/edra-unb-fga/workspace-template/issues/32) passes | [#1](https://github.com/edra-unb-fga/workspace-template/issues/1) |

## Open

| Question | State | Decided in |
| --- | --- | --- |
| How are targets remembered? | One node keeps one position for each target. Its design needs approval before it is built. Starting numbers: 0.15 m position error, 2 m between identical pads | [#101](https://github.com/edra-unb-fga/workspace-template/issues/101) |
| How close must a marker landing be? | Starting number 0.3 m, to be confirmed by measurement | [#32](https://github.com/edra-unb-fga/workspace-template/issues/32) |
| When does a mission give up on a lost target? | Starting numbers: 1 s without a sighting, two new searches | [#102](https://github.com/edra-unb-fga/workspace-template/issues/102) |
| Which flight numbers hold in the air? | Those marked "Measure" in the [flight behaviour](../flight-behaviour.md#7-numbers) are starting values | [#92](https://github.com/edra-unb-fga/workspace-template/issues/92) |
| Which extra tolerances does the flight report use? | [Proposed](../verification.md#proposed-report-tolerances-pending-approval), waiting for approval | [#92](https://github.com/edra-unb-fga/workspace-template/issues/92) |

## Waiting

Open issues that were put off on purpose, and what would bring them back.

| Issue | Why it waits | Look again when |
| --- | --- | --- |
| [#2](https://github.com/edra-unb-fga/workspace-template/issues/2) Simulation speed (group) | The benchmark and the fast profile exist. [#18](https://github.com/edra-unb-fga/workspace-template/issues/18) and [#62](https://github.com/edra-unb-fga/workspace-template/issues/62) are left | The simulator is too slow for a mission |
| [#4](https://github.com/edra-unb-fga/workspace-template/issues/4) Deployment and PX4 integration (group) | Simulation comes first. Holds [#20](https://github.com/edra-unb-fga/workspace-template/issues/20), [#25](https://github.com/edra-unb-fga/workspace-template/issues/25), [#26](https://github.com/edra-unb-fga/workspace-template/issues/26) and [#54](https://github.com/edra-unb-fga/workspace-template/issues/54) | One of those starts |
| [#9](https://github.com/edra-unb-fga/workspace-template/issues/9) Skills for coding agents | The guides are still changing | The same instructions are repeated in many tasks |
| [#10](https://github.com/edra-unb-fga/workspace-template/issues/10) Live view of the tree | Topics, logs and recordings are enough so far. Groot2 is not open source | Following a mission as text becomes too hard |
| [#11](https://github.com/edra-unb-fga/workspace-template/issues/11) Published images | After the first mission. The old v0.1.3 image is private | [#32](https://github.com/edra-unb-fga/workspace-template/issues/32) passes |
| [#18](https://github.com/edra-unb-fga/workspace-template/issues/18) AMD and NVIDIA graphics | No such machine to test on | Somebody has one |
| [#20](https://github.com/edra-unb-fga/workspace-template/issues/20) Optical flow in simulation | Put off until the foundation stands | A drone gets a flow sensor |
| [#25](https://github.com/edra-unb-fga/workspace-template/issues/25) Raspberry Pi with camera and flight controller | Simulation comes first. The first target is a Pi 5 | The hardware is on the table |
| [#26](https://github.com/edra-unb-fga/workspace-template/issues/26) Another way to control PX4, such as PX4's ROS 2 interface library | The adapter stays until an alternative passes the same checks | The new adapter is hard to maintain, or lacks something the library has |
| [#31](https://github.com/edra-unb-fga/workspace-template/issues/31) Trained detector for landing pads | ArUco markers are enough for the first missions | A mission needs pads without markers |
| [#33](https://github.com/edra-unb-fga/workspace-template/issues/33) Landing on pictures on the ground | Needs the detector of [#31](https://github.com/edra-unb-fga/workspace-template/issues/31) and measured errors | [#31](https://github.com/edra-unb-fga/workspace-template/issues/31) works |
| [#34](https://github.com/edra-unb-fga/workspace-template/issues/34) Faster inference | Nothing to compare before [#31](https://github.com/edra-unb-fga/workspace-template/issues/31) | The detector is too slow on the target computer |
| [#35](https://github.com/edra-unb-fga/workspace-template/issues/35) Separate repositories for an SDK or worlds | One user so far. Splitting costs versions and pins | Two independent users, or worlds with their own releases |
| [#47](https://github.com/edra-unb-fga/workspace-template/issues/47) Workspaces on published images | Its local part moved to [#99](https://github.com/edra-unb-fga/workspace-template/issues/99). The rest needs the release | [#32](https://github.com/edra-unb-fga/workspace-template/issues/32) passes |
| [#54](https://github.com/edra-unb-fga/workspace-template/issues/54) Zenoh instead of Fast DDS | Fast DDS works. The comparison follows [#25](https://github.com/edra-unb-fga/workspace-template/issues/25) and [#31](https://github.com/edra-unb-fga/workspace-template/issues/31) | Discovery or transport fails, or the Pi link needs it |
| [#62](https://github.com/edra-unb-fga/workspace-template/issues/62) Benchmark clean-up on termination and stricter hover and image checks | Flight comes first. Until then read benchmark results with care | Before the next comparison |

The flight contract also leaves following a moving target, hovering under a supervisor, and named anchors [for later](../flight-behaviour.md#9-left-for-later). Closed duplicates [#41](https://github.com/edra-unb-fga/workspace-template/issues/41) to [#45](https://github.com/edra-unb-fga/workspace-template/issues/45) are covered by [#32](https://github.com/edra-unb-fga/workspace-template/issues/32) to [#35](https://github.com/edra-unb-fga/workspace-template/issues/35), [#9](https://github.com/edra-unb-fga/workspace-template/issues/9) and [#10](https://github.com/edra-unb-fga/workspace-template/issues/10).
