# Qualification history

What earlier versions passed. None of it describes the current code; that is in [verification](verification.md). Image IDs, frame counts and failed trials are in the older versions of [this page](https://github.com/edra-unb-fga/workspace-template/blob/0ec68e9/docs/verification-history.md) and of the [verification page](https://github.com/edra-unb-fga/workspace-template/blob/0ec68e9/docs/verification.md#recorded-qualification).

"Four vehicles" means `x500`, `x500_front`, `x500_down` and `x500_depth`, each with a flight, a confirmed landing and its expected camera images.

| Date | Version | Passed | Hosted |
| --- | --- | --- | --- |
| 2026-09-26 | One container, ROS 2 Jazzy, PX4 v1.17 | Four vehicles, Offboard loss | |
| 2026-09-26 | Shared simulation clock | Four vehicles, Offboard loss, a flight limited to two processors | |
| 2026-09-29 | GUI with Intel rendering, Compose | GUI flight at half speed, default flight without GUI. The day before, both windows had opened without RViz painting: an open window proves nothing | [run](https://github.com/edra-unb-fga/workspace-template/actions/runs/36523483181) |
| 2026-10-01 | BehaviorTree.ROS2 executor, calibrated ArUco, OpenCV 5 | Four vehicles, all missions, Offboard loss, restarts, ArUco against true positions | [run](https://github.com/edra-unb-fga/workspace-template/actions/runs/36927010601) |
| 2026-10-08 | Same | [All 13 scenarios of that time in the GUI](gui-audit.md#earlier-review-2026-10-08) | |
| 2026-12-16 | Safer cancel, landing and benchmark clean-up | Four vehicles, `mission_multi_flight`, ArUco, Offboard loss | |
| 2026-12-17 | Ubuntu 26.04, ROS 2 Lyrical, Gazebo Jetty, PX4 v1.18 | Four vehicles, all missions, ArUco, Offboard loss, GUI flights of two scenarios with Intel rendering | [run](https://github.com/edra-unb-fga/workspace-template/actions/runs/50179050312) |
| 2026-12-18 | Split into `sim` and `core` | Four vehicles, ArUco, Offboard loss, restarting only `core` | [run](https://github.com/edra-unb-fga/workspace-template/actions/runs/50406944327), [four vehicles and Offboard loss](https://github.com/edra-unb-fga/workspace-template/actions/runs/50439963529) |
| 2026-12-21 | Flight evidence, ArUco recall gate, static checks | `mission_multi_flight`, ArUco with and without the marker | [run](https://github.com/edra-unb-fga/workspace-template/actions/runs/50762141504) |
