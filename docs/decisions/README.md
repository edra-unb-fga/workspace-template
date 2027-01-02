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
| Only the flight adapter commands PX4 | Two senders could fight over the drone. A check (EDRA001) enforces it | Another adapter passes the same flight and failure checks | [#3](https://github.com/edra-unb-fga/workspace-template/issues/3), [#26](https://github.com/edra-unb-fga/workspace-template/issues/26) |
| [Flight behaviour](../flight-behaviour.md): stopping means brake and hold, and a takeover means silence | Before, a cancel landed the drone, and the adapter answered a takeover with Land commands | A flight test shows a number or rule to be wrong | [#86](https://github.com/edra-unb-fga/workspace-template/issues/86), [#92](https://github.com/edra-unb-fga/workspace-template/issues/92) |
| PX4's limits on acceleration, tilt and turning belong to the vehicle and are checked before flight | A goal sent to PX4 can only carry speeds. Changing PX4 settings in flight could leave a different drone behind | PX4 accepts these limits with a goal | [#86](https://github.com/edra-unb-fga/workspace-template/issues/86), [#88](https://github.com/edra-unb-fga/workspace-template/issues/88) |
| Marker landings use our own position goals, not PX4's precision landing | Precision landing needs a global position, and we also fly without GPS. Two ways to land would mean two owners of the descent | PX4's precision landing works without a global position | [#23](https://github.com/edra-unb-fga/workspace-template/issues/23) |
| PX4 keeps the only position estimate. We build no visual positioning here | A second estimate beside PX4 would contradict it. Own localization [feeds PX4 or adds a frame](../flight-behaviour.md#position-from-our-own-localization) | A project needs to fly on its own camera-based position | [#86](https://github.com/edra-unb-fga/workspace-template/issues/86), [#97](https://github.com/edra-unb-fga/workspace-template/issues/97) |
| Detectors only report what they see. The mission decides, and moves the drone through the adapter | Movement keeps one owner, and one detector can replace another | – | [#3](https://github.com/edra-unb-fga/workspace-template/issues/3) |
| The simulator's true position is for judging results, never for flying | A mission that uses it would only work in simulation. A check (EDRA002) enforces it | – | [#3](https://github.com/edra-unb-fga/workspace-template/issues/3) |
| The example that detected everyday objects with YOLO is gone | It was never shown to detect anything in our scenes | [#31](https://github.com/edra-unb-fga/workspace-template/issues/31) brings a detector trained for pads, planned for v0.3.0 | [#31](https://github.com/edra-unb-fga/workspace-template/issues/31) |
| No trained models in Git or in the images | The images stay small, and a new model needs no new image | – | [#31](https://github.com/edra-unb-fga/workspace-template/issues/31), [#47](https://github.com/edra-unb-fga/workspace-template/issues/47) |
| This repository holds the platform and examples. Event-specific missions, datasets and models live in private workspaces | The platform stays public and reusable | – | [#1](https://github.com/edra-unb-fga/workspace-template/issues/1) |
| Workspaces will use published images instead of copying this repository | Fixes arrive with a new version instead of a merge by hand | The upgrade test in [#47](https://github.com/edra-unb-fga/workspace-template/issues/47) fails | [#47](https://github.com/edra-unb-fga/workspace-template/issues/47) |
| Within v0.2.x a team's workspace keeps working after an upgrade and a rebuild. Messages can gain fields but never lose them. [v0.3.0 changes a few things](../published.md#from-v02-to-v030) | A repair is only taken when it costs nothing | v0.3.0 starts | [#47](https://github.com/edra-unb-fga/workspace-template/issues/47) |
| One node remembers one position for each target, and a target must be seen again from close above before a landing | The drone's position drifts, so an old position is good for flying there but not for landing on it | The starting numbers are measured: 0.15 m position error, 2 m between identical pads | [#101](https://github.com/edra-unb-fga/workspace-template/issues/101) |
| Published images will be public | Nobody needs a token to start | – | [#11](https://github.com/edra-unb-fga/workspace-template/issues/11) |
| The first release waited for the first mission, which has passed | The mission was there to find what is wrong with the foundation | – | [#1](https://github.com/edra-unb-fga/workspace-template/issues/1), [#32](https://github.com/edra-unb-fga/workspace-template/issues/32) |
| A trained pad detector is planned for v0.3.0: public example pads in this repository, own pads in private workspaces | The public half shows the whole way from artwork to a flying detector. A workspace adds its own pads, pictures and model without changing the platform. The new world can replace `benchmark_yard` | v0.3.0 starts | [#31](https://github.com/edra-unb-fga/workspace-template/issues/31) |

## Our own parts

Where we use our own code although a standard one exists. Most of these reasons were written down only in December 2026, after a comparison with the standard option. "Tried" means built or run, "read" means documentation and source only.

| Our own part | The standard option | Why ours | Look again when |
| --- | --- | --- | --- |
| The [flight adapter](../flight-behaviour.md) takes control through PX4's Offboard mode | A mode of our own through [PX4's ROS 2 library](https://docs.px4.io/main/en/ros2/px4_ros2_control_interface) (built, not flown) | Offboard and its messages are PX4's own too. The library has no braking on cancel, position jumps or reasons for a failure, so that layer stays ours either way. With PX4 1.18 and GPS the drone returns home when such a mode dies, and we want it to land where it is | PX4 2.0 is released. Its development version lets a mode [choose what happens when it dies](https://github.com/PX4/PX4-Autopilot/pull/30096). See [#26](https://github.com/edra-unb-fga/workspace-template/issues/26) |
| `tools/demo` and the launcher | Docker Compose alone, `just`, a dev container (read) | Compose cannot refuse another checkout's containers, turn Ctrl-C into a cancel, or land when files are damaged | It has outgrown Bash. A Python program with the same commands is planned after v0.2.0 |
| The scenario files | Launch arguments, parameter files, `xacro` (read) | One file is checked as a whole before a slow start: mission against vehicle limits, pads, cameras, PX4 settings | A standard tool checks across files |
| The simulated PX4 in the tests | PX4 SITL, ROS remapping, `launch_testing`, `rosbag2` | A point mass written by hand from PX4 documentation and measurements lets us test thousands of decisions without ROS. It cannot reproduce real dynamics, networking or hardware. [Three flights on both the model and PX4](../verification.md#checking-the-logic-model) check phases, modes, outcomes, times and distances. | – |
| The flight judges | – | No tool knows our rules for a good flight | – |
| The flight recorder | `rosbag2` (read) | It was written together with the judges, not chosen against `rosbag2` | After v0.2.0: record one flight both ways and compare |
| The rules in `tools/demo check` | `ament_lint`, pre-commit, Ruff alone (read) | The rules span Python, C++, launch files and trees, such as "only the adapter commands PX4". The checks need nothing installed but Docker | – |
| Matching a picture with its camera data in the detectors | `message_filters` (tried) | It paired a picture with calibration of another size and says nothing about pictures it left out | – |
| Taking the newest picture (`LatestSlot`) | A subscription that keeps one message (tried) | The standard way works as well, but cannot count the dropped pictures we report | The count is no longer needed |
| The position at the time of a picture (`image_pose`) | `tf2` alone (tried) | `tf2` draws a line across gaps in the data and answers too often | – |
| Preparing the picture and reading the boxes of a trained model (`box_node`) | LibreYOLO's own ONNX runner (tried, as the reference), OpenCV's `dnn` letterbox (read) | LibreYOLO brings PyTorch into the image, and OpenCV rounds the padding differently. Ours gives LibreYOLO's boxes on the same pictures; `cv2.dnn` still does the overlap removal | A model of another family is needed |
| The ArUco detector and the target map | `aruco_opencv`, `apriltag_ros` (read) | `aruco_opencv` reports no uncertainty, which the map needs. `apriltag_ros` reads other markers than ours | – |
| Commands to PX4 go by topic (`vehicle_command`), and the [flight node](../flight-node.md) watches PX4's status for their effect | PX4's `vehicle_command` service (tried) | PX4 carried out all 24,000 commands sent one at a time through the service, but 147 replies never came. By topic 1 answer of 24,000 was missing (December 2026, in the simulator). The status shows the effect in either case | PX4 releases a repair for its service ([PX4 #30098](https://github.com/PX4/PX4-Autopilot/issues/30098)) |
| Plain nodes, no lifecycle nodes | `rclpy.lifecycle`, Nav2's manager (read) | "Active" does not say whether the drone may take off. That comes from flight data, and a dead program is noticed anyway | – |
| The platform's launcher and guides come as an image | A download on the release page | One reference pins the images, the launcher and the guides together | The first users find it confusing |

## Open

| Question | State | Decided in |
| --- | --- | --- |
| How close must a marker landing be? | Starting number 0.3 m. The first mission kept within it in the simulator. Not measured on a real drone | [#32](https://github.com/edra-unb-fga/workspace-template/issues/32) |
| When does a mission give up on a lost target? | For one pad it was accepted that the mission approaches once more from above the remembered place, then flies home. Searching again comes with several pads | [#32](https://github.com/edra-unb-fga/workspace-template/issues/32), [#103](https://github.com/edra-unb-fga/workspace-template/issues/103) |
| May the trained detector lead a landing? | To be decided with measurements, once [#31](https://github.com/edra-unb-fga/workspace-template/issues/31) has a detector | [#33](https://github.com/edra-unb-fga/workspace-template/issues/33) |
| Which flight numbers hold in the air? | Those marked "Measure" in the [flight behaviour](../flight-behaviour.md#7-numbers) are starting values | [#92](https://github.com/edra-unb-fga/workspace-template/issues/92) |
| Which extra tolerances does the flight report use? | [Proposed](../verification.md#proposed-report-tolerances-pending-approval), waiting for approval | [#92](https://github.com/edra-unb-fga/workspace-template/issues/92) |

## Waiting

Open issues that were put off on purpose, and what would bring them back.

| Issue | Why it waits | Look again when |
| --- | --- | --- |
| [#2](https://github.com/edra-unb-fga/workspace-template/issues/2) Simulation speed (group) | The fast profile and `tools/demo measure` exist. [#18](https://github.com/edra-unb-fga/workspace-template/issues/18) is left | The simulator is too slow for a mission |
| [#4](https://github.com/edra-unb-fga/workspace-template/issues/4) Deployment and PX4 integration (group) | Simulation comes first. Holds [#20](https://github.com/edra-unb-fga/workspace-template/issues/20), [#25](https://github.com/edra-unb-fga/workspace-template/issues/25), [#26](https://github.com/edra-unb-fga/workspace-template/issues/26) and [#54](https://github.com/edra-unb-fga/workspace-template/issues/54) | One of those starts |
| [#9](https://github.com/edra-unb-fga/workspace-template/issues/9) Skills for coding agents | The guides are still changing | The same instructions are repeated in many tasks |
| [#10](https://github.com/edra-unb-fga/workspace-template/issues/10) Live view of the tree | Topics, logs and recordings are enough so far. Groot2 is not open source | Following a mission as text becomes too hard |
| [#18](https://github.com/edra-unb-fga/workspace-template/issues/18) AMD and NVIDIA graphics | No such machine to test on | Somebody has one |
| [#20](https://github.com/edra-unb-fga/workspace-template/issues/20) Optical flow in simulation | Put off until the foundation stands | A drone gets a flow sensor |
| [#25](https://github.com/edra-unb-fga/workspace-template/issues/25) Run on a drone's computer: general setup first, then Raspberry Pi 5 | Simulation comes first | Proposed for the setup without hardware: the architecture review for v0.3.0. For the Pi: the board, camera and flight controller are there |
| [#26](https://github.com/edra-unb-fga/workspace-template/issues/26) Another way to control PX4, such as PX4's ROS 2 interface library | [Compared in December 2026](#our-own-parts) and flown on PX4's development version. Offboard stays for now | PX4 2.0 is released and the library's Python side can choose what happens when our program fails |
| [#34](https://github.com/edra-unb-fga/workspace-template/issues/34) Faster inference | The detector of [#31](https://github.com/edra-unb-fga/workspace-template/issues/31) is proposed to start with one model format. LiteRT and NCNN are compared later | The detector is too slow somewhere |
| [#35](https://github.com/edra-unb-fga/workspace-template/issues/35) Separate repositories for some packages or worlds | One user so far. Splitting costs versions and pins | The architecture review for v0.3.0, with what two workspaces had to copy, change or update |
| [#54](https://github.com/edra-unb-fga/workspace-template/issues/54) Zenoh instead of Fast DDS | Fast DDS works. The comparison follows [#25](https://github.com/edra-unb-fga/workspace-template/issues/25) and [#31](https://github.com/edra-unb-fga/workspace-template/issues/31) | Discovery or transport fails, or the Pi link needs it |

The flight contract also leaves following a moving target, hovering under a supervisor, and named anchors [for later](../flight-behaviour.md#9-left-for-later).
