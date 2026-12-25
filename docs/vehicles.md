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

## The file

[`vehicles/x500.yaml`](../vehicles/x500.yaml) states everything. The others are based on it and
say only what differs:

```yaml
schema: 1
name: x500_depth_down        # the file's name
based_on: x500
model: x500_depth_down
cameras:
  camera:
    image_sensor: IMX214     # the sensors' names in the model
    depth_sensor: StereoOV7251
```

| Entry | Meaning | Acts today |
| --- | --- | --- |
| `based_on` | Another vehicle file. Entries that are missing here come from there. `limits` and `allowed_space` are filled up number by number, every other entry is replaced as a whole | yes |
| `model` | The Gazebo model: a name for PX4's models and those in `reference_sim`, or `{package, name}` for one in a ROS package of your own | yes |
| `airframe` | The number of PX4's startup settings for this drone, such as motors and controller gains: 4001 for the x500, 4002 for PX4's x500 with a depth camera | yes |
| `supervisor` | Who can take over from the mission. Only `nobody` exists | yes |
| `limits` | Speeds, accelerations, jerk, tilt and turning, in m/s, m/s², m/s³ and degrees. Written to PX4 and [checked at every start](px4-settings.md) | yes, for the [goals and modes](px4-settings.md#change-a-value) that PX4 applies them to |
| `braking` | Where the drone stops when it brakes, see [below](#braking-numbers) | **not yet**. The flight adapter does not read it |
| `allowed_space` | How far from the takeoff point a goal may be (`radius_m`), and how high above it (`min_height_m`, `max_height_m`) | **not yet**. The flight adapter does not read it |
| `cameras` | Each camera's name, and its sensors in the model. `{}` for none | yes |

These are settings: change the file and start again, nothing is rebuilt in a source checkout with
`--dev`. `.runtime/scenario.json`, the record of the run, holds the complete vehicle that was used.

## Cameras

A camera's name is the first part of its topics and of its frame:

| Camera | Topics | Frame |
| --- | --- | --- |
| `camera` | `/camera/image_raw`, `/camera/camera_info`; with a depth sensor also `/camera/depth/image_raw`, `/camera/depth/camera_info` | `camera_optical_frame` |
| `front` | `/front/image_raw`, `/front/camera_info`, and so on | `front_optical_frame` |

A vehicle can have several. The ArUco observer, RViz and the benchmark use the one called `camera`,
so give that name to the main camera. So does every [detector](detections.md), because the topic constants in
`camera_tools.topics` exist only for that camera. `tools/demo camera` and `tools/demo verify` check all cameras.

**Nobody writes down where a camera sits.** Startup reads it from the model, publishes it as the
transform from `base_link` to the camera's frame, and records it as
`vehicle.cameras.<name>.extrinsics`. The camera's topics in Gazebo come from the model as well.
If two parts of the model have a sensor of the same name, write the part in front of it:
`nose::camera_link::camera`.

`depth_sensor` belongs to an image sensor in the same place, because one camera has one frame. A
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

A workspace that uses the published images puts the file into its own `vehicles/` folder, beside
`scenarios/`, and the model into one of its packages under `gz/models/`, with
`model: {package: my_robots, name: my_drone}`. The platform's vehicles stay available there. A name
that both have is refused, and so is a package model with the name of one of PX4's.

Some checks still assume the x500's shape: where its feet and its `base_link` are (`tools/scenario.py`,
`tools/evaluate_aruco.py`, `tools/flight_report.py`). A drone of another size needs those changed too.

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
   `divisor_m_s2` twice the sideways acceleration and `lead_s` 0.4.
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
| File copied, `name` forgotten | `schema must be 1 and name must be mine` |
| `camera:` for `cameras:` | `camera: unknown field (did you mean cameras?)` |
| No `airframe` and no `based_on` | `airframe: missing` |
| `airframe: x500` | `airframe: must be the number of one of PX4's airframes, such as 4001` |
| `tilt_deg: 30°` | `limits.tilt_deg must be a number above 0, not '30°'` |
| `sideways_speed_m_s: 8` and nothing else | `braking: no numbers that were measured with this sideways_speed_m_s. Measure where the drone stops from 3 m/s and from its highest speed with these limits, and write divisor_m_s2, lead_s and measured_with into this file (docs/vehicles.md#braking-numbers)` |
| `min_height_m` above `max_height_m` | `allowed_space.max_height_m: must be above min_height_m` |
| `supervisor: radio` | `supervisor: radio cannot take over yet. Only nobody is supported` |
| A camera called `Front` | `cameras.Front: a camera name has small letters, digits and single underscores` |
| A sensor that the model does not have | `cameras.front.image_sensor: two_eyes has no sensor eye of type camera; use one of: nose::camera_link::camera, belly::camera_link::camera` |
| Two cameras with the same sensor name | `cameras.front.image_sensor: two_eyes has several sensors camera of type camera; use one of: ...` |
| One sensor for two cameras | `cameras.front.image_sensor: camera_link::camera is already used by cameras.camera.image_sensor` |
| A camera without a `fixed` joint | `cameras.front.image_sensor: nose::camera_link is not fixed to base_link; connect them with joints of type fixed, because the position of a camera is read once, at the start` |
| A package that is not built | `model: there is no package my_robots; is it built?` |
| A model that does not exist | `model: no Gazebo model two_eyes in ...` |
| A joint named like a part | `model: Gazebo cannot load two_eyes: Joint with name [nose] in model with name [two_eyes] has a name collision. Please rename this joint.` |
| `camera:` left in a scenario | `camera: comes from the vehicle now; remove it` |
| `vehicle: gz_x500_depth` in a scenario | `vehicle: Unknown vehicle 'gz_x500_depth' (did you mean x500_depth?); available: ...` |
