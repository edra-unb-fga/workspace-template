# Scenario contract

`scenarios/*.yaml` use schema version `2` and bind a stock PX4 Gazebo vehicle, world,
camera contract, launch resource, perception choice and mission configuration. Schema 1
is accepted with a migration warning. The Docker backed launcher validates the file and
optional `--vehicle`, `--world`, `--mission` and graphics overrides before starting a simulator.
Vehicle overrides must retain the same camera contract.

A mistake stops startup before a running session is touched, with one line that names the
file and field, for example `scenarios/foo.yaml: camera.extrinsics: unknown field`. Every
mapping the platform reads accepts only the fields described here (a perception node's
`parameters` are its own, and each mission declares its own parameters). `launch.package`
and `launch.file` are looked up and loaded the way `ros2 launch` does in the `core`
container, and the file must define `generate_launch_description`, which is not called
before startup.

`recovery_timeout_s`, declared by the mission or left at its default of 65 s, must leave
time to land. The flight adapter gets 5 seconds less than the value, in wall time. PX4 needs
about 1 s to start down, the descent from the mission's highest configured altitude (counted
at 0.7 m/s up to 10 m and 1.5 m/s above), 1 s to detect touchdown and 2 s to disarm, all in
simulated time, so a lower `max_rtf` raises the minimum. From 2 m that is 12 s at `max_rtf`
1 and 33 s at 0.25. This is a floor, not a recommendation: a slow host needs more.

`tools/demo up` and `tools/demo gui` also accept a runtime-only `--max-rtf` value from 0.25 to 1.0. The selected cap is recorded in `.runtime/scenario.json` and applied through Gazebo's physics service after startup; it does not alter the versioned YAML mission or asset contract. GPU selection is also a runtime choice; see [graphics setup](graphics.md) and [performance](performance.md).

| Scenario | PX4 model | Expected sensor |
| --- | --- | --- |
| `x500` | `gz_x500` | no camera |
| `flight_report` | `gz_x500` | no camera, evaluation pose for the [flight report](verification.md#flight-behaviour-report) |
| `x500_front` | `gz_x500_mono_cam` | forward RGB |
| `x500_down` | `gz_x500_mono_cam_down` | downward RGB |
| `x500_depth` | `gz_x500_depth` | forward RGB and depth |

The default `marker` world includes a project marker but no marker-guided control. Stock
vehicles come from the PX4 asset submodule fixed by the release commit. Project SDF files
live under `src/reference_sim/gz/worlds` and `src/reference_sim/gz/models`.

Mission configurations live in `reference_missions/config`, with XML trees in `trees`.
A scenario selects a package/name pair and may override validated parameters. Named
examples `mission_route`, `mission_hover` and `mission_multi_flight` demonstrate composition.
`aruco_inspection` selects hover plus calibrated fiducial observations. `aruco_poses` flies
a route over a yawed marker to judge the same observer from several poses. `aruco_absent` runs
the same downward observer in the marker-free stock `default` world with a non-target
distractor for negative-control evaluation. Neither passes perception targets to the flight
adapter.

`spawn_pose_enu` is a six-element world pose `[x,y,z,roll,pitch,yaw]`, in metres/radians.
`marker.offset_enu_m` is added to the spawn position along **world ENU axes**, independent
of spawn yaw. `marker.yaw_rad` is a world yaw. Marker ID, dictionary and coded square size
are explicit. The marker is the world's `<include>` named `reference_marker`: a `marker:`
section for a world without one is an error.

An external world (`world: {package, name}`) keeps the pose its SDF gives `reference_marker`
unless the scenario says otherwise: `offset_enu_m` places it flat at spawn + offset, and
`yaw_rad` alone turns a flat marker where it is (for a tilted one, give `offset_enu_m` as
well or neither). Project and stock worlds use the spawn-relative position, `[0, 0, 0.001]`
by default. `tools/demo` records the marker's real world pose as `marker.world_pose_enu`
(`translation` and `rotation_xyzw`) in `.runtime/scenario.json`, and the ground-truth
evaluator scores against it. A world without the marker has no such field.
The SDF pose must be relative to the world. Optional `distractors` use the same dictionary/ID/size/offset/yaw fields;
each identity must differ from the configured target fixture. Their offsets also follow
world ENU. `aruco_front_inspection` demonstrates a nonzero spawn and front-camera view.
Startup generates run-local assets under `/tmp/reference-assets` and saves
their resolved configuration there. It does not edit the pinned stock assets.

Each camera scenario names its Gazebo RGB sensor and, for depth, the Gazebo depth topic. `tools/bridge.py` discovers the full model-scoped paths from `gz topic -l` after the selected vehicle spawns, then writes explicit `GZ_TO_ROS` mappings. This avoids assuming identical Gazebo topic paths across stock models. The stable ROS contract is `/camera/image_raw`, `/camera/camera_info`, and, for depth, `/camera/depth/image_raw` plus `/camera/depth/camera_info`. Topic presence alone is insufficient; `camera_tools` verifies actual nonempty frames, calibration, frame IDs, and advancing timestamps. Scene content depends on pose and clipping; see the [camera guide](camera.md#what-should-be-visible).

## Graphics profiles and observations

`profiles/normal.yaml` and `profiles/fast.yaml` use their own schema 1. Select with
`--profile normal` or `--profile fast`; explicit CLI flags override the selected settings.
`--camera-resolution stock|720p|360p`, `--shadows on|off`, `--gui-size 1280x720|960x540`
and `--no-rviz` control sensor image size, scene shadows, Gazebo's initial window size
and RViz respectively. They do not change collision, mass, motor or physics-step parameters.
Camera calibration is generated by the sensor for the chosen resolution. Both alternatives
are 16:9 while stock mono is 4:3, so vertical coverage changes as well as pixel count.

`benchmark` selects the deterministic yard and an extended hover for bounded measurements;
the harness cancels it into confirmed landing after its sample (default `timeout_s: 500.0`;
notice slow `--max-rtf` caps warn when `hold_s / max_rtf >= timeout_s`).
`downstream_example` selects a separate mission/plugin package and forwards its custom
`inspection_label: downstream-scenario` blackboard parameter to `ReportExecution`.
All mission parameters live in each mission's `config/<name>.yaml`; scenario overrides are
validated against that mission's declared keys (`execution_id` is runtime-owned and
cannot be overridden). Selecting a different mission via `--mission <name>` replaces the
scenario's parameters with the requested mission's own configuration, whereas selecting
the scenario's own mission preserves its overrides. Perception configuration never implicitly
enables observation-driven flight.

## Extension seams and preflight

- In YAML, `world: {package, name}` selects an external ROS package providing
  `gz/worlds/<name>.sdf` (resolved to `world` and `world_package` in
  `.runtime/scenario.json`; project worlds default `world_package` to `reference_sim`,
  stock PX4 `default` sets it to `null`, and a top-level `world_package` key in YAML is
  rejected). `rviz_config: {package, name}` selects `config/<name>.rviz` (defaulting to
  `reference_bringup/camera`). Both are validated by the `sim` preflight
  (`tools/prepare_sim.py --check`) before restart teardown; external world packages that
  shadow stock PX4 model directories are rejected.
- `mission: {package, name}` selects `config/<name>.yaml` of an installed package. Its `packages`
  lists the other packages whose trees and nodes the mission uses. The `core` preflight lets the
  mission runner load and check all of them before teardown; see
  [mission composition](mission-framework.md#use-trees-and-nodes-of-other-packages).
- Declarative perception uses `perception: {kind: custom, nodes: [{package, executable, parameters}, ...]}`
  (or single-node shorthand `{package, executable, parameters}` omitting `kind`). Each
  executable is validated via `ExecutableInPackage` before teardown, duplicate critical or
  ArUco nodes are rejected, and observers launch with independent respawn outside critical
  `OnProcessExit` shutdown. Legacy `kind: aruco` normalizes to the same `nodes`
  representation.
- `evaluation.targets` lists expected `<include>` target names. When
  `ground_truth: true` and either `expect_target: true` or `targets` is non-empty,
  preflight validates those entries against the world SDF and local model files before
  teardown, and requires `reference_marker` when ArUco evaluation has
  `expect_target: true`.
