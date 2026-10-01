# Scenario contract

`scenarios/*.yaml` use schema version `2` and bind a stock PX4 Gazebo vehicle, world,
camera contract, launch resource, perception choice and mission configuration. Schema 1
is accepted with a migration warning. The Docker backed launcher validates the file and
optional `--vehicle`, `--world` and `--mission` overrides before starting a simulator.
Vehicle overrides must retain the same camera contract. Unknown names and invalid
numeric mission values fail early.

`tools/demo up` and `tools/demo gui` also accept a runtime-only `--max-rtf` value from 0.25 to 1.0. The selected cap is recorded in `.runtime/scenario.json` and applied through Gazebo's physics service after startup; it does not alter the versioned YAML mission or asset contract. GPU selection is also a runtime choice; see [graphics setup](graphics.md) and [performance](performance.md).

| Scenario | PX4 model | Expected sensor |
| --- | --- | --- |
| `x500` | `gz_x500` | no camera |
| `x500_front` | `gz_x500_mono_cam` | forward RGB |
| `x500_down` | `gz_x500_mono_cam_down` | downward RGB |
| `x500_depth` | `gz_x500_depth` | forward RGB and depth |

The default `marker` world includes a project marker but no marker-guided control. Stock
vehicles come from the PX4 asset submodule fixed by the release commit. Project SDF files
live under `src/reference_sim/gz/worlds` and `src/reference_sim/gz/models`.

Mission configurations live in `reference_missions/config`, with XML trees in `trees`.
A scenario selects a package/name pair and may override validated parameters. Named
examples `mission_route`, `mission_hover` and `mission_multi_flight` demonstrate composition.
`aruco_inspection` selects hover plus calibrated fiducial observations. It does not pass
perception targets to the flight adapter.

`spawn_pose_enu` is a six-element world pose `[x,y,z,roll,pitch,yaw]`, in metres/radians.
`marker.offset_enu_m` is added to the spawn position along **world ENU axes**, independent
of spawn yaw. `marker.yaw_rad` is a world yaw. Marker ID, dictionary and coded square size
are explicit. Startup generates run-local assets under `/tmp/reference-assets` and saves
their resolved configuration there. It does not edit the pinned stock assets.

Each camera scenario names its Gazebo RGB sensor and, for depth, the Gazebo depth topic. `tools/bridge.py` discovers the full model-scoped paths from `gz topic -l` after the selected vehicle spawns, then writes explicit `GZ_TO_ROS` mappings. This avoids assuming identical Gazebo topic paths across stock models. The stable ROS contract is `/camera/image_raw`, `/camera/camera_info`, and, for depth, `/camera/depth/image_raw`. Topic presence alone is insufficient; `camera_tools` verifies actual nonempty frames, calibration, frame IDs, and advancing timestamps. Scene content depends on pose and clipping; see the [camera guide](camera.md#what-should-be-visible).
