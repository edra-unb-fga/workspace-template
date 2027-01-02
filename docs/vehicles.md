# Vehicles

A vehicle is one file, `vehicles/<name>.yaml`, plus a Gazebo model. Any scenario can fly it:

```bash
tools/demo up x500_down --vehicle x500_depth_down
```

| Vehicle | Model | Cameras |
| --- | --- | --- |
| `x500` | PX4's `x500` | none |
| `x500_front` | PX4's `x500_mono_cam` | forward RGB |
| `x500_down` | PX4's `x500_mono_cam_down` | downward RGB |
| `x500_depth` | PX4's `x500_depth` | forward RGB and depth |
| `x500_depth_down` | [`x500_depth_down`](../src/reference_sim/gz/models/x500_depth_down/model.sdf), PX4's x500 with its depth camera turned down | downward RGB and depth |
| `x500_vision` | PX4's `x500_vision` (GPS off, Gazebo vision odometry fused in PX4) | none |
| `x500_vision_down` | [`x500_vision_down`](../src/reference_sim/gz/models/x500_vision_down/model.sdf), PX4's `x500_vision` with its `mono_cam` turned down (no GPS, as `x500_vision`) | downward RGB |

Without a position, `x500_vision` drifts during EKF2 dead-reckoning (~4 s before PX4 drops the position) and PX4's unbraked Descend mode (measured up to 14.8 m from 1.94 m/s, and further at higher speeds); see [losing the position](localization.md#losing-the-position).

## The file

[`vehicles/x500.yaml`](../vehicles/x500.yaml) states everything. The others are based on it and
say only what differs:

```yaml
schema: 2
name: x500_depth_down        # the file's name
based_on: x500
simulation:
  model: x500_depth_down
  cameras:
    camera: {image: IMX214, depth: StereoOV7251}  # the sensors' names in the model
cameras:
  camera: {depth: true}
```

| Entry | Meaning |
| --- | --- |
| `based_on` | Another vehicle file. Entries that are missing here come from there. `limits`, `allowed_space`, `shape`, `flight` and `simulation` are filled up key by key; every other entry is replaced as a whole |
| `supervisor` | Who can take over from the mission. Only `nobody` exists |
| `position` | Optional. `sources:` lists which position sources PX4 fuses: `[gps]` (default when omitted) or `[sim_truth]` (GPS off, Gazebo's exact position only; see [localization](localization.md)). Any source that startup cannot check is refused |
| `simulation` | Everything that only Gazebo and SITL need; leave it out (or set `simulation: null`) on a real drone. Holds `model` (name for PX4/platform models, or `{package, name}` for one in your own ROS package), `airframe` (PX4's startup settings number, e.g. 4001 for x500, 4002 for x500_depth), and `cameras` (mapping each camera name to its sensor name or `{image, depth}`) |
| `limits` | Speeds, accelerations, jerk, tilt and turning, in m/s, m/s², m/s³ and degrees. Written to PX4 and [checked at every start](px4-settings.md). They act on the [goals and modes](px4-settings.md#change-a-value) that PX4 applies them to. The speeds are also the highest ones that a goal may ask for |
| `braking` | Where the drone stops when it brakes, see [below](#braking-numbers) |
| `allowed_space` | Goal radius and heights from the start (`radius_m`, `min_height_m`, `max_height_m`). If either end is below `low_height_m`, the horizontal target distance is limited by `low_sideways_m`. To end low, any current target must also be within that distance, braking must be over and horizontal speed must be at most `low_speed_m_s`. Only the vehicle sets these three limits. With `low_height_m` below `min_height_m`, no allowed target ends low |
| `shape` | `radius_m`: from the centre to the ends of the propellers. `feet_m`: sideways to the ends of the feet. The two decide where the drone can [start](scenarios.md) in an arena. `body_height_m`: how far `base_link` is above the origin of the model, 0 if it is the origin. The flight report and the ArUco evaluation need it, because Gazebo gives the position of the origin |
| `flight` | How the drone flies and how long the programs wait for something, see [below](#numbers-for-flying). Optional: what is missing is as in `x500.yaml` |
| `cameras` | Each camera's name, optional `depth: true` and optional [mount](#cameras). `{}` for none |

Vehicle files with `schema: 1` (using `localization`, top-level `model`/`airframe`, and `image_sensor`/`depth_sensor`) are still translated at read time with a one-line warning through v0.3.x; mixing schema 1 and schema 2 fields in one file is refused.

These are settings: change the file and start again, nothing is rebuilt in a source checkout with
`--dev`. `.runtime/scenario.json`, the record of the run, holds the complete vehicle that was used.

## Numbers for flying

A number can be given in three places, and none may go beyond the one before:

1. **The vehicle file** says what the drone can do, and what holds when nobody asks for anything else. All
   safety numbers are here and nowhere else, such as how old a position may be.
2. **A mission** can fly slower and in a smaller space: `BeginMission` takes stricter limits.
3. **One goal** can ask for less than that, such as a lower speed. Its `tolerance` may be looser than the default, up
   to the vehicle's `max_tolerance_m`. Its `settle_time` and `timeout` have no limit.

`limits`, `braking`, `allowed_space` and `flight` go to the flight node. The mission program gets
`flight.adapter_silence_s`, and for its [check before takeoff](mission-framework.md#what-is-checked-before-takeoff)
`flight.min_takeoff_height_m` and both height limits from `allowed_space`. Its flight steps also follow
`low_height_m` and `low_speed_m_s`.
[`vehicles/x500.yaml`](../vehicles/x500.yaml) lists every entry of `flight` with a short
explanation. The most useful ones:

| Entry | x500 | Meaning |
| --- | --- | --- |
| `default_horizontal_speed_m_s`, `default_vertical_speed_m_s`, `default_yaw_rate_deg_s` | 2, 1, 45 | The speeds of a goal that names none. If one is above the limit, the limit counts |
| `tolerance_m`, `settle_time_s` | 0.4, 1 | How close a goal has to be, and for how long, to have arrived |
| `max_tolerance_m` | 1 | The loosest tolerance that a goal may ask for. One above it is refused |
| `position_max_age_s` | 0.5 | Without a newer position from PX4 the flight ends |
| `mission_dead_after_s`, `hover_limit_s` | 5, 30 | The two [waiting limits](flight-behaviour.md#6-waiting-limits). 0 turns one off; without `mission_dead_after_s`, `tools/demo mission` may wait for the whole mission time after the mission program has died. `hover_warning_s`, 20, must not be above `hover_limit_s` |
| `adapter_silence_s` | 3 | The mission ends when it hears nothing from the flight node for this long, in real time |

Most of the others belong to the [flight behaviour](flight-behaviour.md#7-numbers) contract. Change one only if you know
what it is for. The names are those of the [flight node](flight-node.md#numbers-of-a-vehicle), with the unit added.

**No mission starts before the numbers are right.** Startup asks the flight node which numbers it has and compares them.
Only then does it start the mission program. If one differs, or there is no answer within a minute, everything ends and
`tools/demo up` shows the reason. Both programs refuse a number they do not know. `tools/demo logs core` has them all:

```text
flight_node runs with: supervisor nobody, max_horizontal_speed 5, ...
the flight node has all 45 numbers of the vehicle x500_down
[mission_executor]: runs with: adapter_silence_s 3
```

Two waiting times do not follow the vehicle. For one that brakes for more than 5 s, or needs more than 25 s to land from
where it flies, raise `RECOVERY_BRAKING_S` in `tools/scenario.py` and the launch argument `landing_timeout_s`.

## Cameras

A camera's name is the first part of its topics and of its frame:

| Camera | Topics | Frame |
| --- | --- | --- |
| `camera` | `/camera/image_raw`, `/camera/camera_info`; with a depth sensor also `/camera/depth/image_raw`, `/camera/depth/camera_info` | `camera_optical_frame` |
| `front` | `/front/image_raw`, `/front/camera_info`, and so on | `front_optical_frame` |

A vehicle can have several. RViz and the `perception: {kind: aruco}` short form default to the one called `camera`,
so give that name to the main camera. Any [detector](detections.md) listed under `nodes:` can use any camera via
`camera: <name>` in the [scenario](scenarios.md), which remaps its topics and optical frame. `tools/demo camera` and
`tools/demo verify` check all cameras.

By default a camera stays where the Gazebo model puts it. [On a drone](first-real-flight.md#the-camera) there is no model, so there every camera needs a `mount`. To move it, give the sensor a
`mount` relative to `base_link`. For example, on a vehicle based on `x500_down`:

```yaml
cameras:
  camera:
    mount:
      position_m: [0.25, 0, -0.14]  # forward, left, up in metres
      rpy_deg: [0, 90, 0]           # roll, pitch, yaw in degrees
```

`[0, 0, 0]` looks forward with the top of the picture up. `[0, 90, 0]` looks straight down with the top forward.
Rotations follow the right-hand rule about the fixed forward, left and up axes, in that order.
Give both lists, each with three finite numbers. As with every `cameras` entry, repeat all cameras
when replacing the list from a parent vehicle; `simulation.cameras` is inherited unless you override it too.

Startup moves the sensor and its paired depth sensor in a copy of the model for this run.
The housing, mass and joints stay put. Check the view for obstructions. The lens belongs to
the model. With a 4:3 image and a straight lens, a 130° diagonal view takes
`<horizontal_fov>2.086</horizontal_fov>` in radians. Use `--camera-resolution stock` to keep
that shape. [720p and 360p](scenarios.md#graphics-profiles-and-observations) keep the horizontal view but cut the
vertical view to 16:9, so a downward camera like this sees less ahead and behind.

For an ideal fisheye, set the sensor type to `wideanglecamera` in the model. Inside
`<camera>`, use `<lens><type>equidistant</type><scale_to_hfov>true</scale_to_hfov></lens>`.
Leave out distortion, intrinsics and projection. Set `horizontal_fov` in radians.
For a 130° diagonal view at 4:3, use 104° (1.81514242 radians) and keep the stock resolution.
The [fisheye survey drone](../example_workspace/vehicles/x500_survey_fisheye.yaml) changes
only the [model](../example_workspace/src/pad_sim/gz/models/x500_survey_fisheye/model.sdf)
and inherits the camera names and mount.

Startup reads the transform from `base_link` to the optical frame from the resulting model,
publishes it and records it as `vehicle.cameras.<name>.extrinsics`. Gazebo topics also come from the model.
If two parts of the model have a sensor of the same name, write the part in front of it:
`nose::camera_link::camera`.

`simulation.cameras.<name>.depth` belongs to an image sensor in the same place, because one camera has one frame. A
depth sensor elsewhere needs an image sensor of its own beside it.

On `x500_depth_down`, the middle of the depth picture gives the height above whatever is below, once the
tilt is taken out. In one flight up to 2 m over the ground and a 0.5 m pad (`landing_raised_pad`), it was within
2 mm of Gazebo's true height above both. The simulated camera has no noise and sees nothing closer than
0.2 m, so it goes blind just before touchdown.

A camera must be fixed to `base_link`, directly or through other parts, by joints of type `fixed`. One on a
gimbal is refused, because its position is read once.

## Make a vehicle

1. **Model.** Write a short SDF model that includes PX4's x500 and adds parts to it. Start from
   [`x500_depth_down`](../src/reference_sim/gz/models/x500_depth_down/model.sdf). Its folder,
   `gz/models/<name>/`, holds `model.sdf` and `model.config`. Do not copy PX4's files.
    - Include the x500 with `merge='true'`, so that its body stays called `base_link`.
    - Give two cameras of the same kind different names: `<include><name>nose</name>...`, without `merge`.
     A joint must not have the same name as such a part.
    - A sensor with a `<topic>` needs a folder in it, such as `front/image`. Gazebo puts the calibration into the
     same folder, so `front` and `belly` would both send theirs to `/camera_info`.
    - PX4's depth camera, `OakD-Lite`, has a fixed topic for depth. A vehicle can use the depth of one only if it has
     no second one.
2. **File.** Write `vehicles/<name>.yaml` with `based_on`.
3. **Check.** `tools/demo up <scenario> --vehicle <name>` checks both before it touches a running session.

A [separate workspace](building.md#a-separate-workspace-on-a-local-build) puts the file into its own `vehicles/` folder, beside
`scenarios/`, and the model into one of its packages under `gz/models/`, with
`simulation: {model: {package: my_robots, name: my_drone}}`. The platform's vehicles stay available there. A name
that both have is refused, unless the two files are the same, and so is a package model with the name of one of PX4's.

A drone of another size also needs its own `shape`.

## Braking numbers

The drone brakes by flying to a stopping point: its position plus its velocity times
(speed / `divisor_m_s2` + `lead_s`). If that point is too close, the drone flies past it and swings
back. If it is too far, the drone takes longer to stop than it has to.

The right numbers depend on how hard PX4 may accelerate and tilt, so `measured_with` repeats the
four limits they were measured with. Startup refuses a vehicle

- whose `limits` differ from `measured_with`, or
- that is `based_on` another one, changes any limit, and has no `braking` of its own.

To measure them for new limits, in simulation and without wind:

1. Write the new limits, `measured_with` and first guesses into the file, or startup refuses it:
   `divisor_m_s2` twice the sideways acceleration and `lead_s` 0.6.
2. Fly level at 3 m/s, then send the stopping point as a `GotoSetpoint` without a speed. Do the same at the
   highest sideways speed. Repeat each three times, and record Gazebo's true position.
3. If the drone comes back by more than 0.5 m, move the point away: a smaller divisor if it happens at
   high speed, a larger lead if it happens at 3 m/s.
4. Replace the guesses with what you measured.

The [measurements for the x500](flight-behaviour-measurements.md#braking-detail-3-runs-each-ranges)
show what to expect: 3.4 m from 3 m/s and 7.2 m from 5 m/s, coming back less than 0.5 m.

## Common mistakes

Each stops the start with one line that names the file.

| Mistake | Message |
| --- | --- |
| `based_on: x5000` | `based_on: Unknown vehicle 'x5000' (did you mean x500?); available: ...` |
| File copied, `name` forgotten | `schema must be 2 and name must be mine` |
| `camera:` for `cameras:` | `camera: unknown field (did you mean cameras?)` |
| No `simulation.airframe` and no `based_on` | `simulation.airframe: missing` |
| `simulation.airframe: x500` | `simulation.airframe: must be the number of one of PX4's airframes, such as 4001` |
| `tilt_deg: 30°` | `limits.tilt_deg must be a number above 0, not '30°'` |
| `sideways_speed_m_s: 8` and nothing else | `braking: no numbers that were measured with this sideways_speed_m_s. Measure where the drone stops from 3 m/s and from its highest speed with these limits, and write divisor_m_s2, lead_s and measured_with into this file (docs/vehicles.md#braking-numbers)` |
| `min_height_m` above `max_height_m` | `allowed_space.max_height_m: must be above min_height_m` |
| `tolerance` for `tolerance_m` | `flight.tolerance: unknown field (did you mean tolerance_m?)` |
| `slow_m_s: 0` | `flight.slow_m_s must be a number above 0, not 0` |
| No `shape` and no `based_on` | `shape: missing` |
| `tolerance_m` above `max_tolerance_m` | `vehicle: vehicles/mine.yaml: the flight node refuses it: tolerance is 1.2: it must not be above max_tolerance, which is 1` |
| `supervisor: radio` | `supervisor: radio cannot take over yet. Only nobody is supported` |
| `position: {sources: [lidar]}` | `position.sources: 'lidar' is not supported yet; only gps, sim_truth can be checked` |
| A camera called `Front` | `cameras.Front: a camera name has small letters, digits and single underscores` |
| A sensor that the model does not have | `simulation.cameras.front.image: two_eyes has no sensor eye of type camera; use one of: nose::camera_link::camera, belly::camera_link::camera` |
| Two cameras with the same sensor name | `simulation.cameras.front.image: two_eyes has several sensors camera of type camera; use one of: ...` |
| One sensor for two cameras | `simulation.cameras.front.image: camera_link::camera is already used by simulation.cameras.camera.image` |
| A camera without a `fixed` joint | `simulation.cameras.front.image: nose::camera_link is not fixed to base_link; connect them with joints of type fixed, because the position of a camera is read once, at the start` |
| A package that is not built | `simulation.model: there is no package my_robots; is it built?` |
| A model that does not exist | `simulation.model: no Gazebo model two_eyes in ...` |
| A joint named like a part | `simulation.model: Gazebo cannot load two_eyes: Joint with name [nose] in model with name [two_eyes] has a name collision. Please rename this joint.` |
| `camera:` left in a scenario | `camera: comes from the vehicle now; remove it` |
| `vehicle: gz_x500_depth` in a scenario | `vehicle: Unknown vehicle 'gz_x500_depth' (did you mean x500_depth?); available: ...` |
