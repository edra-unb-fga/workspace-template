# Scenario contract

`scenarios/*.yaml` use schema version `3` and bind a [vehicle](vehicles.md), world,
launch resource, own ROS `nodes:` (or the `perception: {kind: aruco}` short form) and mission configuration.
Scenario files with `schema: 2` (using `perception: {kind: custom, nodes: [...]}` and omitting
`target_map.detections`) are still translated at read time with a one-line warning through v0.3.x;
mixing schema 2 and schema 3 fields in one file is refused. The default mission is `waypoint`.
The launcher validates the file and
optional `--vehicle`, `--world`, `--arena`, `--mission` and graphics overrides before starting a simulator.
Any vehicle fits any scenario: a program without `camera:` runs even on a vehicle with no camera,
and a program with `camera: <name>` receives that camera's topics and optical frame by ROS remapping.

A mistake stops startup before a running session is touched, with one line that names the
file and field, for example `scenarios/foo.yaml: marker.size: unknown field`. Every
mapping the platform reads accepts only the fields described here (a perception node's
`parameters` are its own, and each mission declares its own parameters). `launch.package`
and `launch.file` are looked up and loaded the way `ros2 launch` does in the `core`
container, and the file must define `generate_launch_description`, which is not called
before startup.

`recovery_timeout_s`, declared by the mission or left at its default of 65 s, must leave
time to land, in flight time. PX4 needs up to 5 s to brake, about 1 s to start down, the descent from the mission's highest configured altitude (counted
at 0.7 m/s up to 10 m and 1.5 m/s above), 1 s to detect touchdown and 2 s to disarm, all in
flight time. From 2 m that is at least 12 s at any speed.

`tools/demo up` and `tools/demo gui` also accept a runtime-only `--max-rtf` value from 0.25 to 5.0 (default 1.0). The selected cap is recorded in `.runtime/scenario.json` and applied through Gazebo's physics service after startup; it does not alter the versioned YAML mission or asset contract. GPU selection is also a runtime choice; see [graphics setup](graphics.md) and [performance](performance.md).

| Scenario | Vehicle | Expected sensor |
| --- | --- | --- |
| `x500` | `x500` | no camera |
| `flight_report` | `x500` | no camera, evaluation pose for the [flight report](verification.md#flight-behaviour-report) |
| `x500_front` | `x500_front` | forward RGB |
| `x500_down` | `x500_down` | downward RGB |
| `x500_depth` | `x500_depth` | forward RGB and depth |
| `landing_flat_pad`, `landing_raised_pad` | `x500_down` | downward RGB, in the arena `pads` |
| `drawn_pads` | `x500_down` | downward RGB, in the arena `drawn_pads`: two pads with [drawings](#pads-with-a-drawing), on textured ground |
| `drawn_pads_detector` | `x500_down` | as `drawn_pads`, with [boxes from your trained model](detections.md#boxes-from-a-trained-model): finds a pad, lands on it and flies home |
| `round_trip` | `x500_down` | [Two-flight check](verification.md#pad-landing-and-return-home) with a fixed waypoint in `pads` |
| `target_map` | `x500_down` | downward RGB, in the arena `three_pads`, with the [target map](target-map.md) |
| `target_map_errors` | `x500_down` | as `target_map`, with [deliberate detection errors](detections.md#deliberate-errors-in-simulation) |
| `rough_mission` | `x500_down` | downward RGB, one flat pad in `hidden_pad`, two flights |
| `several_pads` | `x500_down` | downward RGB, [lands once on each pad](#land-on-several-pads) in `three_pads` |

### Find a pad and fly home

This simulator experiment needs clear, level ground and GPS. To fly it headless:

```bash
tools/demo up rough_mission --software
tools/demo mission
tools/demo down
```

The [tree](../src/reference_missions/trees/rough.xml) [searches](target-map.md#search-an-area) all three
lanes at 3 m before asking the [target map](target-map.md) for a pad. The lane ends are 0 and 5 m
east of takeoff, at 2 m south, 1 m north and 4 m north. The area, and `stop_early: true` to stop at
the first pad, are [settings of the mission](../src/reference_missions/config/rough.yaml). To change the pad without telling the mission where
it is, copy [the arena](../scenarios/arenas/hidden_pad.yaml) to `scenarios/arenas/<name>.yaml`,
change its `name` and the object's position (inside the lanes) and yaw, then add `--arena <name>`
to `up`. Keep the 0.5 m marker with ID 7.

[ApproachTarget](target-map.md#approach-a-target) flies above the remembered place at
the search height, or higher for at least 2 m of clearance. It watches for 2 s,
centres again at 2 m above the pad and watches for 7 s. [DescendToTarget](target-map.md#the-last-metres) checks the same permission
on the way down and corrects towards the latest place. It hands over to `Land` near
`land_height_m` above the pad, with a fresh sighting and low sideways speed.

Set this height where the lens can still see the marker. The centered straight lens uses 0.65 m.
Moving the same lens 25 cm forward can cut off the marker as high as 0.83 m.
For that mount use `mission.parameters.land_height_m: 0.85` and check the view in flight.
The example fisheye sits 25 cm ahead and loses the marker below about 0.8 m, so
`pad_visit_fisheye` uses 0.9 m. The tree checks for 0.6 to 1.25 m before takeoff.
A lower goal on a flat pad can violate the vehicle's minimum flight height.
After disarm it marks the pad visited, takes off and lands at the original start.

A refusal before descent leads directly to one more approach. A failure during
descent first triggers a brake and a vertical climb. If both attempts fail, the drone
returns to search height. It then flies home and lands, as it also does if it found no pad. The mission then ends as
failed with `last condition not met: landed on a pad`, although the drone is home and safe.
A pilot takeover or a lost position ends the mission where it is, as in every mission. So does
anything that fails once the landing on the pad has begun, such as the second takeoff, and a climb
to the search height that does not succeed.

The mark alone cannot prove where it touched down.

### Land on several pads

`tools/demo up several_pads`, then `tools/demo mission`. The [tree](../src/reference_missions/trees/several_pads.xml)
searches the whole area, lands once on each pad on the map, takes off again and flies home. Identical pads are
told apart by their place. A pad whose approach fails twice is marked skipped and the next one follows.
Any other failure ends the mission.

It succeeds with exactly as many landings as `target_count` (3) and the drone home. Otherwise it comes home and
fails. A skipped entry alone is no failure, because it may have been a false sighting. The log says why it was skipped.
It counts landings and cannot tell whether two of them were on the same pad: set `apart_m` to the real smallest
distance between pads, which makes that unlikely. If the map fails in the air, the drone flies home too, and the log
has the reason.
The area is in [its settings](../src/reference_missions/config/several_pads.yaml).

## Arenas

An arena is a file of its own, `scenarios/arenas/<name>.yaml`: a world, a takeoff point, and
the markers and pads in it. A scenario names it with `arena: <name>` and then has no `world`,
`spawn_pose_enu`, `marker` or `distractors`. Scenarios without `arena` work as described in the
rest of this page.

```yaml
schema: 1
name: pads                       # the file's name
world: default                   # default, aruco or {package, name}
takeoff:
  position_enu_m: [0.0, 0.0]
objects:
  - name: pad_raised
    position_enu_m: [0.0, 3.0]
    height_m: 0.5
    yaw_rad: -0.8
    pad_size_m: 1.2              # a solid square pad; leave it out for a marker without a pad
    marker: {id: 7, size_m: 0.5} # leave it out for a pad without a marker
```

- **Names** of arenas and objects are identifiers: letters, digits and `_`, not starting with a digit,
  no hyphen. `objects` is always there; an arena without any says `objects: []`.
- **`marker`** needs an `id`. `dictionary` is `DICT_4X4_50` (default), `DICT_5X5_100` or
  `DICT_6X6_250`, and the last number says how many IDs it has, counted from 0. `size_m` is the
  width of the coded square, 0.5 by default.
- **Frame.** All positions are metres in the arena's own frame, which is the Gazebo world's: x
  east, y north. The takeoff point is one entry in it, so moving it moves nothing else.
- **`height_m`** is the height above z 0 of that frame: for a takeoff point (default 0) where the
  drone starts, for an object the height of its upper side. The defaults are 0.02 for a pad and
  0.001 for a marker without one.
- **`yaw_rad`** turns anticlockwise from east (default 0).
- **Pads are solid** from z 0 up to `height_m`, so a drone can land and disarm on them. A marker
  without a pad is only drawn, so it lies on the ground: a higher one is refused, except in a world of
  your own. A pad must be 1.25 times as wide as its marker, for the white border, and pads must not
  overlap. A pad narrower than about 0.4 m, the width of the x500's feet, is an obstacle and not a
  place to land; startup does not check that.
- **To start on a pad**, give the takeoff point the pad's `height_m` and keep it 0.2 m or more inside
  the edge. To start on the ground, keep it 0.4 m or more away from every pad. The two lengths are `feet_m` and
  `radius_m` in the vehicle's [`shape`](vehicles.md#the-file). Startup refuses a start
  inside a pad, over its edge or in the air. In a world of your own, which can have higher ground, a
  start in the air is not noticed.
- **Several objects may carry the same marker.** Only names are unique, also against the world's
  own models and the drone.
- **World.** Everything the world file contains stays. A world that brings its own
  `reference_marker` (`marker`, `benchmark_yard`) is refused, because the arena would not list it.
  `aruco` is accepted, and keeps PX4's own marker.
- **The detector is separate.** `nodes:` (or the short form `perception: {kind: aruco, ...}`) says what to look for and how large it is. It is
  not compared with the arena, so a mission can also look for a marker that is not there.

### Pads with a drawing

A pad can carry a picture of your own instead of a marker:

```yaml
  - name: pad_base
    position_enu_m: [3.0, 0.0]
    yaw_rad: 0.5
    drawing: {file: ref_pad_base.svg, size_m: [1.5, 1.0]}   # width and height
```

The solid pad is exactly as large as the drawing, so it has no `pad_size_m` and no `marker`.

- **The file** is an SVG or PNG file in `scenarios/drawings/`, of your workspace or of the platform. A name
  may not exist in both. The platform has `ref_pad_base.svg` (1.5 x 1 m) and `ref_pad_target.svg` (1 x 1 m).
  With the published images, `tools/demo` mounts your `scenarios/drawings/` read-only into both programs, so a
  drawing of your own needs no image build.
- **The size is real.** The drawing fills the pad, so its own shape must match `size_m` within 1 %. An SVG
  file needs a `viewBox`. What is transparent is painted white.
- **Which way up.** With `yaw_rad: 0` and seen from above, the picture is as in the file: its right side is
  east and its top is north. The width lies along the pad's x axis.
- SVG files are drawn by librsvg, which is in both images. It draws shapes, gradients and embedded pictures,
  not linked picture files; text depends on the fonts in the image, so turn text into paths.

The overlap, takeoff and landing checks use the rectangle's own two sides.
`tools/demo up drawn_pads` shows both pads.

`tools/demo up <scenario> --arena <other>` flies the same scenario in another arena. It needs a
scenario that names one, and `--world` is not accepted there. In a workspace that uses the
published images, arenas go into its own `scenarios/arenas/`; those of the platform can be named too.

`landing_flat_pad` and `landing_raised_pad` land on the two pads of `pads`, which carry the same
marker. The mission's waypoints count from the takeoff point, not from the arena's origin.

The optional arena field `landing_pad` names a pad with a marker for the
[round-trip judge](verification.md#pad-landing-and-return-home). It goes in the same
evaluation file as the objects. Name it when several pads have markers, even if they have
the same ID. With just one matching marked pad the judge can infer its name.
For ArUco scenarios the marker must match the configured dictionary and ID. The field does not
select a detector target or change a waypoint.

A `target_map` block in a scenario runs the [target map](target-map.md) and holds its numbers.

### True positions

The run record that the `core` container reads, `.runtime/scenario.json`, holds only the arena's
name and the takeoff point. `tools/demo` writes the objects to `.runtime/evaluation/arena.json`,
which the simulator and checks read (`/run/reference/evaluation/arena.json` in both containers).
Nothing passes it to a mission or a perception node, no ROS topic carries it, and `tools/demo check`
refuses this path and `scenarios/arenas` in `src/` (`EDRA002`). This prevents accidents; it does
not hide the file from code that sets out to read it.

A scenario with an arena may set only `evaluation.ground_truth`. `tools/demo evaluate-aruco` then
takes the target from the arena and needs exactly one object with the detector's marker. It has no
check for an absent marker there; `aruco_absent` covers that. To see
where Gazebo has the drone or an object, for example after a landing:

```bash
sim=$(docker ps -q --filter label=reference.stack=edra-reference --filter label=com.docker.compose.service=sim)
docker exec "$sim" bash /opt/reference/tools/inside.sh gz model -m x500_mono_cam_down_0 -p
```

The x500's own origin is 0.013 m below its feet, so on a 0.5 m pad it reports a height of 0.487 m.

## Worlds and the spawn-relative marker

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

The cameras come from the [vehicle](vehicles.md#cameras). `tools/prepare_sim.py` works out from the model where Gazebo publishes each of them, and `tools/bridge.py` waits for exactly those topics and maps them to ROS. For the camera called `camera` these are `/camera/image_raw`, `/camera/camera_info`, and, for depth, `/camera/depth/image_raw` plus `/camera/depth/camera_info`. Topic presence alone is insufficient; `camera_tools` verifies actual nonempty frames, calibration, frame IDs, and advancing timestamps. Scene content depends on pose and clipping; see the [camera guide](camera.md#what-should-be-visible).

## Graphics profiles and observations

`profiles/normal.yaml` and `profiles/fast.yaml` use their own schema 1. Select with
`--profile normal` or `--profile fast`; explicit CLI flags override the selected settings.
`--camera-resolution stock|720p|360p`, `--shadows on|off`, `--gui-size 1280x720|960x540`
and `--no-rviz` control sensor image size, scene shadows, Gazebo's initial window size
and RViz respectively. They do not change collision, mass, motor or physics-step parameters.
Camera calibration is generated by the sensor for the chosen resolution. Both alternatives
are 16:9 while stock mono is 4:3, so vertical coverage changes as well as pixel count.

`downstream_example` selects a separate mission/plugin package and forwards its custom
`inspection_label: downstream-scenario` blackboard parameter to `ReportExecution`.
All mission parameters live in each mission's `config/<name>.yaml`; scenario overrides are
validated against that mission's declared keys. `tolerance_m` and `timeout_s` are refused:
set the ports `tolerance` and `timeout` of the [flight nodes](mission-framework.md#flight-nodes) instead. Selecting a different mission via `--mission <name>` replaces the
scenario's parameters with the requested mission's own configuration, whereas selecting
the scenario's own mission preserves its overrides. Perception configuration never implicitly
enables observation-driven flight.

## Extension seams and preflight

- In YAML, `world: {package, name}` selects an external ROS package providing
  `gz/worlds/<name>.sdf` (resolved to `world` and `world_package` in
  `.runtime/scenario.json`; project worlds default `world_package` to `reference_sim`,
  stock PX4 `default` sets it to `null`, and a top-level `world_package` key in YAML is
  rejected). `rviz_config: {package, name}` selects `config/<name>.rviz` (defaulting to
  `reference_bringup/mission`, see [RViz](rviz.md)). Both are validated by the `sim` preflight
  (`tools/prepare_sim.py --check`) before restart teardown; external world packages that
  shadow stock PX4 model directories are rejected.
- `mission: {package, name}` selects `config/<name>.yaml` of an installed package. Its `packages`
  lists the other packages whose trees and nodes the mission uses. The `core` preflight lets the
  mission runner load and check all of them before teardown; see
  [mission composition](mission-framework.md#use-trees-and-nodes-of-other-packages).
- Declarative programs use top-level `nodes: [{package, executable, camera?, name?, parameters?}, ...]`.
  Each entry names `camera:` only when it reads a camera (and receives that camera's image,
  calibration, depth topics and `optical_frame` by ROS remapping; its code stays unchanged).
  A program without `camera:` also runs on a vehicle with no camera. Each executable is validated
  via `ExecutableInPackage` before teardown, duplicate critical or ArUco nodes are rejected, and
  nodes launch with independent respawn outside critical `OnProcessExit` shutdown.
  `perception: {kind: aruco, ...}` stays as the short form for the marker detector and resolves
  into the same `nodes` list in `.runtime/scenario.json`. When a scenario has a `target_map:`
  block, `target_map.detections` must be stated explicitly.
- `evaluation.targets` lists expected `<include>` target names. When
  `ground_truth: true` and either `expect_target: true` or `targets` is non-empty,
  preflight validates those entries against the world SDF and local model files before
  teardown, and requires `reference_marker` when ArUco evaluation has
  `expect_target: true`.
