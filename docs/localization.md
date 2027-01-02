# Localization and flying without GPS

PX4 keeps the **only** estimate of where the drone is. The [flight behaviour](flight-behaviour.md#position-from-our-own-localization) contract defines two ways for a workspace to bring its own localization, and neither changes `flight_node`:

| What your localization knows | Where it goes | Effect on flight |
| --- | --- | --- |
| Continuous motion or pose, many times a second (visual odometry, VIO, motion capture, optical flow, rangefinder) | Into PX4 as a measurement | PX4 fuses it in EKF2 with the IMU and other sensors. `flight_node` does not care which sensor supplies the local position |
| Occasional place references (markers, landmarks, a known map) | A TF frame of its own beside `mission`, or targets converted into `mission` | Does not trigger resets inside PX4. The next `GoTo` goal simply has a better target |

## What works today and what needs a platform change

- **`position: {sources: [sim_truth]}` works with Gazebo's own position only (`x500_vision`, `x500_vision_down`).** A localization source over ROS cannot start with `sim_truth` today, because startup verifies that PX4 is already fusing vision *before* `MicroXRCEAgent` connects ROS to PX4. With `position: {sources: [gps]}`, startup sets `SYS_HAS_GPS=1`, `EKF2_GPS_CTRL=7` and `EKF2_EV_CTRL=0` and checks that PX4 is fusing GPS with no external vision.
- **The vehicle file supports only the two checkable sources `gps` and `sim_truth`.** Any other source or `EKF2_*` setting (for example position-only vision without velocity, optical flow, custom delays, lever arms, or GPS + vision together) is refused until the platform (`tools/scenario.py` and `tools/px4_settings.py`) can configure and check it.
- **Only `src/px4_flight_adapter` may publish to `/fmu/in/...`.** Static rule `EDRA001` forbids `/fmu/in/` topics and `px4_msgs` imports outside `src/px4_flight_adapter`.

Section 1 below therefore describes **what a ROS-to-PX4 measurement source must provide and which parts of the platform have to change to host it**. It is not a recipe that works out of the box on the current repository.

## 1. Feeding PX4 as a measurement

To feed visual odometry or external pose estimates into PX4 over XRCE-DDS, a bridge inside `src/px4_flight_adapter` (or an explicit extension of `EDRA001`) must publish `px4_msgs/msg/VehicleOdometry` to `/fmu/in/vehicle_visual_odometry` (resolved with `px4_flight_adapter.topics.versioned_px4_topic`; in PX4 v1.18 `MESSAGE_VERSION` is 0). Optical flow and rangefinders use `/fmu/in/sensor_optical_flow` and `/fmu/in/distance_sensor`.

Every field below matters because EKF2 rejects or mis-fuses silent defaults:

- **Frames:** PX4 uses NED/FRD, not ROS ENU/FLU.
    - **NED means that x points to true north**, y east and z down. Many visual odometry programs choose their own direction at start: turn that data to true north first. If you call it NED without turning it while GPS or a compass is in use, PX4 gets a wrong heading and the drone can fly away. Only without GPS and compass, as in the `vision` preset, may x be another fixed direction; then PX4's north, and with it `map`, points that way too.
    - Set `pose_frame` to **`POSE_FRAME_NED`**. Do **not** use `POSE_FRAME_FRD` when external vision provides heading: in PX4 v1.18.0 (`src/modules/ekf2/EKF/aid_sources/external_vision/ev_yaw_control.cpp`), `LOCAL_FRAME_FRD` explicitly sets `_control_status.flags.yaw_align = false`, and `flight_node` requires `cs_yaw_align` to be `true` before the drone can be prepared, so the drone never becomes ready.
    - Express `position` in metres in `POSE_FRAME_NED`, and `q` as a Hamiltonian quaternion `(w, x, y, z)` rotating from body FRD to `POSE_FRAME_NED`.
    - Set `velocity_frame` to `VELOCITY_FRAME_NED` or `VELOCITY_FRAME_BODY_FRD`, and `velocity` in m/s in that frame.
    - Set the sensor lever arm from the vehicle's centre of gravity to the visual-inertial focal point in body FRD with `EKF2_EV_POS_X`, `EKF2_EV_POS_Y`, and `EKF2_EV_POS_Z` (requires platform support in `tools/px4_settings.py`).
- **Rate:** send clearly more than 5 measurements a second, better 30. PX4 v1.18.0 starts to use vision only when they come less than 0.2 s apart, and drops it after about 0.4 s of silence (`external_vision/ev_control.cpp`).
- **Time:** In simulation, startup sets `UXRCE_DDS_SYNCT=0`. On a real drone, the operator [loads](first-real-flight.md#px4s-settings) `UXRCE_DDS_SYNCT=0` into PX4 before flight and restarts PX4 so it takes effect ([px4-settings.md](px4-settings.md), [flight-node.md](flight-node.md#time)). With `UXRCE_DDS_SYNCT=0`, PX4 stamps every topic on its own clock (microseconds since PX4 boot on hardware, or Gazebo's clock in simulation). Unlike flight commands—where `flight_node` sends `timestamp = 0` so PX4 stamps arrival—a localization measurement **must** convert its capture time to PX4's own clock (for example by tracking the offset between `CLOCK_MONOTONIC_RAW` and incoming PX4 timestamps as `flight_node`'s `ComputerTime` does in [flight-node.md](flight-node.md#time), or via hardware time sync) and fill both `timestamp` and `timestamp_sample` in microseconds. If pipeline latency is not already removed from `timestamp_sample`, set `EKF2_EV_DELAY` (ms) relative to the IMU.
- **Uncertainty, `NaN`, and velocity:** Report honest variances in `position_variance` (m²), `orientation_variance` (rad², in body frame), and `velocity_variance` (m²/s²). Set any unmeasured field (such as `angular_velocity` or `velocity`) to `NaN`, never `0`. Note that although PX4 accepts `NaN` velocity in `VehicleOdometry`, the current `position: {sources: [sim_truth]}` preset enables 3D velocity fusion (`EKF2_EV_CTRL=15`) and the startup and in-flight checks require `cs_ev_vel == True`, so a source without velocity fails those checks unless the platform adds a preset without velocity fusion. With `EKF2_EV_NOISE_MD=0` (default), PX4 uses the message variances lower-bounded by `EKF2_EVP_NOISE`, `EKF2_EVV_NOISE`, and `EKF2_EVA_NOISE`; `EKF2_EV_NOISE_MD=1` ignores message variances and uses those parameters directly. Optional `quality` (`0`–`100`) can gate fusion with `EKF2_EV_QMIN`.
- **Reset counter:** Increment `reset_counter` (`uint8`, wraps modulo 256) whenever your estimator re-initialises, shifts its map origin, or steps its heading.
    - Without GPS, PX4 resets its local estimate when external vision starts, when `reset_counter` increments, or after rejecting vision for more than about 1 s. `flight_node` follows PX4's reset counters by shifting `mission`, `takeoff`, and active goals and restarting PX4's smoother ([Position jumps](flight-behaviour.md#position-jumps)). Start your vision source on the ground so the initial reset happens before takeoff.
    - With GPS on and external vision fused at the same time (`EKF2_GPS_CTRL=7`, `EKF2_EV_CTRL=15`), a 1.5 m sideways jump in external vision with `reset_counter` incremented did **not** reset PX4's horizontal position in simulation: `xy_reset_counter` did not change, PX4's local position moved at most 0.009 m, true pose moved at most 0.010 m, `Hold` did not fail, and both `cs_gnss_pos` and `cs_ev_pos` remained active (PX4 adjusted its vision offset instead; `VehicleState.estimate_epoch` incremented by 1 from a non-horizontal reset counter on the same `reset_counter` bump).
    - **Known limit during landing:** while PX4 is in Land mode, PX4 keeps flying to its pre-jump landing setpoint ([flight-behaviour.md](flight-behaviour.md#position-jumps)). A mission that requires an exact landing should align by sight during descent and command `Land` only for the final touch-down.
    - If your localization legitimately corrects in larger steps than the default x500 limits (1.0 m sideways, 0.3 m height), raise `flight.small_jump_sideways_m` and `flight.small_jump_height_m` in your [vehicle file](vehicles.md).
- **PX4 settings (and platform changes needed):** `EKF2_EV_CTRL` (bitmask: `1` horizontal position, `2` vertical position, `4` 3D velocity, `8` yaw), `EKF2_HGT_REF` (`0` barometer, `1` GPS, `2` rangefinder, `3` vision), `EKF2_GPS_CTRL`, `SYS_HAS_GPS`, `EKF2_MAG_TYPE`, and `EKF2_OF_CTRL` for optical flow. Never feed the same sensor to PX4 twice as if it were two independent sources. Supporting a ROS localization source also requires changing `docker/entrypoint-sim.sh` and `tools/px4_settings.py` so the startup vision-aiding check runs after `MicroXRCEAgent` and the ROS source are up, extending `tools/scenario.py` and `tools/px4_settings.py` for the needed `EKF2_*` settings, and placing the `/fmu/in/` publisher under `src/px4_flight_adapter` (or updating `EDRA001`).
- **What does not fit:**
    - Publishing a second `map` → `base_link` transform beside `flight_node`.
    - Sending your own pose estimate directly to `flight_node` instead of PX4.
    - Feeding PX4's own `/fmu/out/vehicle_odometry` back into `/fmu/in/vehicle_visual_odometry`.

Before flying hardware, test losing, regaining, and restarting each localization source alone and together.

## 2. Adding a frame of its own in TF

When a workspace localizes only occasionally—for example against ArUco markers, landing pads, or a fixed arena map—keep PX4's estimate untouched and publish a separate TF frame beside `mission`, or convert each sighting into `mission` using `ImagePose` at the image's capture timestamp ([flight-node.md](flight-node.md#where-was-the-drone-when-this-image-was-taken), [detections.md](detections.md)).

Convert the target into `mission` right before sending `GoTo`. Because this path does not feed position corrections into PX4, it does not trigger new resets inside PX4; the next goal simply aims more accurately. PX4's own `map` frame can still reset independently from its own sensors, so watch `VehicleState.estimate_epoch` and `last_jump`: drop detections taken within 0.1 s of a jump, and re-verify stored positions after an epoch change.

## Flying without GPS in the simulator (`x500_vision`)

The shipped vehicle [`vehicles/x500_vision.yaml`](../vehicles/x500_vision.yaml) uses PX4's `x500_vision` Gazebo model and airframe `4005` with `position: {sources: [sim_truth]}`. Any scenario can fly it:

```bash
tools/demo up x500 --vehicle x500_vision
tools/demo verify
tools/demo down
```

Repeated missions (`tools/demo mission` twice), multi-flight missions (`tools/demo up mission_multi_flight --vehicle x500_vision`), and the flight behaviour trials (`tools/demo up flight_report --vehicle x500_vision`) work the same way as with GPS.

Because PX4 ignores external vision by default, an unconfigured `x500_vision` would quietly fly on GPS and still pass. Startup and verification therefore check **what PX4 itself reports**, not just the parameters written to it:

- **At every start** ([`tools/px4_settings.py`](../tools/px4_settings.py)), before `MicroXRCEAgent` connects ROS to PX4, startup reads back all agreed settings (`SYS_HAS_GPS=0`, `EKF2_GPS_CTRL=0`, `EKF2_EV_CTRL=15`, `EKF2_HGT_REF=3`, `EKF2_MAG_TYPE=5`, plus simulation `SIM_GZ_EN_GPS=0` and `SIM_GZ_EN_ODOM=1`) and then queries PX4's own uORB topics via `px4-listener`:
    - `estimator_status_flags`: `cs_ev_pos`, `cs_ev_hgt`, `cs_ev_vel`, and `cs_ev_yaw` are all `True`; `cs_gnss_pos`, `cs_gnss_vel`, `cs_gps_hgt`, `cs_gnss_yaw`, and `cs_aux_gpos` are all `False`.
    - `vehicle_local_position`: `xy_valid`, `z_valid`, `v_xy_valid`, and `v_z_valid` are `True`; `xy_global` and `z_global` are `False`.
    - `failsafe_flags`: `global_position_invalid` and `global_position_invalid_relaxed` are `True`, and local position/altitude/velocity are valid.
    - `sensor_gps` and `vehicle_gps_position`: never published.
    - `vehicle_global_position`: never published, or both `lat_lon_valid` and `alt_valid` are `False`.
- **During every verified flight** (`tools/demo verify` via [`tools/run_mission.py`](../tools/run_mission.py) and every `tools/demo flight-report` case via [`tools/record_flight.py`](../tools/record_flight.py) and [`tools/flight_report.py`](../tools/flight_report.py)), both tools apply the same shared check in `tools/px4_settings.py` against PX4's `/fmu/out/estimator_status_flags`, `/fmu/out/vehicle_local_position`, and `/fmu/out/failsafe_flags`: from takeoff to landing, no stream may have a gap by message time, also not at the start and the end: at most 3.5 s for `estimator_status_flags`, which PX4 sends once a second and at each change, and 2.5 s for the other two, and every sample must report vision fusion active, no GNSS fusion, and no global position.

### With a camera: `x500_vision_down`

[`x500_vision_down`](../vehicles/x500_vision_down.yaml) is `x500_vision` with the downward camera of `x500_down`, for missions that need both a picture and flight without GPS:

```bash
tools/demo up target_map --vehicle x500_vision_down
```

**The position is not computed from the camera.** Gazebo publishes the drone's true position, velocity and attitude, with no added noise and no modelled delay, and PX4 fuses that. A real visual-inertial program would be worse. A trial added errors to this position on the way into PX4, in a mission that searched about 30 m, landed on a marked pad and flew home without seeing it. The script that added them is not part of this repository.

| Error | Fine | Not fine |
| --- | --- | --- |
| Drift, as a share of the distance flown | 0.5 % | 2 %: home was missed by about 0.6 m |
| Delay, with the capture time stamped correctly | 150 ms | 300 ms: PX4 does not use it, so nothing takes off |
| Silence in flight | 2 s | 5 s: PX4 loses the position and lands |

## Losing the position

When PX4 loses its local position estimate in flight, `flight_node` stops sending commands and PX4 brings the drone down by itself. Without a position it cannot hold a point, so it drifts with its velocity and any wind. With GPS lost we saw PX4's Descend mode; in the two flights without GPS the mode was not recorded.

Measured in simulation (calm, software rendering, 3 m altitude, 1 run each):

| Vehicle and condition | Position cut | Flight node silent after (s) | Commands after silence | Disarmed after (s) | Horizontal drift to touchdown (m) | Max horizontal excursion (m) | Touchdown down / sideways (m/s) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| `x500_vision`, hovering (0.00 m/s) | `EKF2_EV_CTRL=0` | 4.21 | 0 | 11.59 | 0.094 | 0.096 | 0.736 / 0.036 |
| `x500_vision`, moving (1.94 m/s) | `EKF2_EV_CTRL=0` | 4.12 | 0 | 11.64 | 14.761 | 15.063 | 0.735 / 1.234 |
| `x500`, hovering (0.01 m/s) | `EKF2_GPS_CTRL=0` | 4.26 | 0 | 11.66 | 0.068 | 0.068 | 0.730 / 0.004 |

While hovering in calm air, losing position drifted under 0.10 m. While cruising at 1.94 m/s, **about 8 m of the 14.8 m drift belong to the 4.1 s before PX4 gave up on the position** (calculated from speed and time; dead-reckoning while `vehicle_local_position` stayed valid), and the rest to the time when PX4 descended without horizontal braking, touching down at 1.23 m/s sideways. **Faster flight drifts further** during both dead-reckoning and descent.

**Recovery after > 1 min without position was measured for GPS (`x500`) only:** keeping `EKF2_GPS_CTRL=0` for 65.0 s through landing and on the ground did not block the next mission; local position became valid 4.2 s after restoring `EKF2_GPS_CTRL=7`, and the next mission flew normally. Long-outage recovery on `x500_vision` was not measured separately.

## What this proves and what it does not

- **This proves:** our software—startup checks, `flight_node`, behaviour-tree missions, repeated missions, multi-flight missions, `core` restarts on the ground, and flight verification—flies without GPS and without a global position when PX4 has a local position source.
- **This does not prove:** that camera-based positioning (visual odometry, VIO, SLAM, or optical flow) works. In `x500_vision` and `x500_vision_down`, Gazebo's `OdometryPublisher` feeds exact simulator odometry directly into PX4's Gazebo bridge, without using a camera: there is no feature tracking, noise model, or companion-computer latency. Real camera-based localization must still be built, calibrated, time-aligned, and verified separately.
