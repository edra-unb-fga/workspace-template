# Localization and flying without GPS

PX4 keeps the **only** estimate of where the drone is. The [flight behaviour](flight-behaviour.md#position-from-our-own-localization) contract defines two ways for a workspace to bring its own localization, and neither changes `flight_node`:

| What your localization knows | Where it goes | Effect on flight |
| --- | --- | --- |
| Continuous motion or pose, many times a second (visual odometry, VIO, motion capture, optical flow, rangefinder) | Into PX4 as a measurement | PX4 fuses it in EKF2 with the IMU and other sensors. `flight_node` does not care which sensor supplies the local position |
| Occasional place references (markers, landmarks, a known map) | A TF frame of its own beside `mission`, or targets converted into `mission` | Nothing jumps inside PX4. The next `GoTo` goal simply has a better target |

## 1. Feeding PX4 as a measurement

Send visual odometry or external pose estimates directly to PX4 over XRCE-DDS on `/fmu/in/vehicle_visual_odometry` using `px4_msgs/msg/VehicleOdometry` (resolve the topic name with `px4_flight_adapter.topics.versioned_px4_topic` so message-version suffixes stay right across PX4 updates; in PX4 v1.18 `MESSAGE_VERSION` is 0). Optical flow and rangefinders use `/fmu/in/sensor_optical_flow` and `/fmu/in/distance_sensor`.

Every field below matters because EKF2 rejects or mis-fuses silent defaults:

- **Frames:** PX4 uses NED/FRD, not ROS ENU/FLU.
  - Set `pose_frame` to `POSE_FRAME_NED` (aligned with True North, z down) or `POSE_FRAME_FRD` (constant arbitrary heading offset from True North, z down).
  - Express `position` in metres in `pose_frame`, and `q` as a Hamiltonian quaternion `(w, x, y, z)` rotating from body FRD to `pose_frame`.
  - Set `velocity_frame` to `VELOCITY_FRAME_NED`, `VELOCITY_FRAME_FRD`, or `VELOCITY_FRAME_BODY_FRD`, and `velocity` in m/s in that frame.
  - Set the sensor lever arm from the vehicle's centre of gravity to the visual-inertial focal point in body FRD with `EKF2_EV_POS_X`, `EKF2_EV_POS_Y`, and `EKF2_EV_POS_Z`.
- **Time:** Startup sets `UXRCE_DDS_SYNCT=0` so PX4 stamps everything on its own clock (microseconds since PX4 boot on hardware, or Gazebo's clock in simulation; see [flight-node.md](flight-node.md#time)). Unlike flight commands—where `flight_node` sends `timestamp = 0` so PX4 stamps arrival—a localization measurement **must** convert its capture time to PX4's clock and fill both `timestamp` and `timestamp_sample` in microseconds. If pipeline latency is not already removed from `timestamp_sample`, set `EKF2_EV_DELAY` (ms) relative to the IMU.
- **Uncertainty and quality:** Report honest variances in `position_variance` (m²), `orientation_variance` (rad², in body frame), and `velocity_variance` (m²/s²). Set any unmeasured field (for example `angular_velocity` or `velocity`) to `NaN`, never `0`. With `EKF2_EV_NOISE_MD=0` (default), PX4 uses the message variances lower-bounded by `EKF2_EVP_NOISE`, `EKF2_EVV_NOISE`, and `EKF2_EVA_NOISE`; `EKF2_EV_NOISE_MD=1` ignores message variances and uses those parameters directly. Optional `quality` (`0`–`100`) can gate fusion with `EKF2_EV_QMIN`.
- **Reset counter:** Increment `reset_counter` (`uint8`, wraps modulo 256) whenever your estimator re-initialises, shifts its map origin, or steps its heading.
  - Without GPS, PX4 resets its local estimate when external vision starts, when `reset_counter` increments, or after rejecting vision for more than about 1 s. `flight_node` follows PX4's reset counters by shifting `mission`, `takeoff`, and active goals and restarting PX4's smoother ([Position jumps](flight-behaviour.md#position-jumps)). Start your vision source on the ground so the initial reset happens before takeoff.
  - With GPS on and external vision fused at the same time (`EKF2_GPS_CTRL=7`, `EKF2_EV_CTRL=15`), a 1.5 m sideways jump in external vision with `reset_counter` incremented did **not** reset PX4's horizontal position in simulation: `xy_reset_counter` did not change, PX4's local position moved at most 0.009 m, true pose moved at most 0.010 m, `Hold` did not fail, and both `cs_gnss_pos` and `cs_ev_pos` remained active (PX4 adjusted its vision offset instead; `VehicleState.estimate_epoch` incremented by 1 from a non-horizontal reset counter on the same `reset_counter` bump).
  - **Known limit during landing:** while PX4 is in Land mode, PX4 keeps flying to its pre-jump landing setpoint ([flight-behaviour.md](flight-behaviour.md#position-jumps)). A mission that requires an exact landing should align by sight during descent and command `Land` only for the final touch-down.
  - If your localization legitimately corrects in larger steps than the default x500 limits (1.0 m sideways, 0.3 m height), raise `flight.small_jump_sideways_m` and `flight.small_jump_height_m` in your [vehicle file](vehicles.md).
- **PX4 settings:** Select which sources PX4 trusts in the [vehicle file](vehicles.md) and [PX4 settings](px4-settings.md): `EKF2_EV_CTRL` (bitmask: `1` horizontal position, `2` vertical position, `4` 3D velocity, `8` yaw), `EKF2_HGT_REF` (`0` barometer, `1` GPS, `2` rangefinder, `3` vision), `EKF2_GPS_CTRL`, `SYS_HAS_GPS`, `EKF2_MAG_TYPE`, and `EKF2_OF_CTRL` for optical flow. Never feed the same sensor to PX4 twice as if it were two independent sources.
- **What does not fit:**
  - Publishing a second `map` → `base_link` transform beside `flight_node`.
  - Sending your own pose estimate directly to `flight_node` instead of PX4.
  - Feeding PX4's own `/fmu/out/vehicle_odometry` back into `/fmu/in/vehicle_visual_odometry`.

Before flying hardware, test losing, regaining, and restarting each localization source alone and together.

## 2. Adding a frame of its own in TF

When a workspace localizes only occasionally—for example against ArUco markers, landing pads, or a fixed arena map—keep PX4's estimate untouched and publish a separate TF frame beside `mission`, or convert each sighting into `mission` using `ImagePose` at the image's capture timestamp ([flight-node.md](flight-node.md#where-was-the-drone-when-this-image-was-taken), [detections.md](detections.md)).

Convert the target into `mission` right before sending `GoTo`. Because PX4's own local frame does not reset, nothing jumps in flight; the next goal simply aims more accurately. Watch `VehicleState.estimate_epoch` and `last_jump`: drop detections taken within 0.1 s of a jump, and re-verify stored positions after an epoch change.

## Flying without GPS in the simulator (`x500_vision`)

The shipped vehicle [`vehicles/x500_vision.yaml`](../vehicles/x500_vision.yaml) uses PX4's `x500_vision` Gazebo model and airframe `4005` with `localization: vision`. Any scenario can fly it:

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
  - `failsafe_flags`: `global_position_invalid` is `True` and local position/altitude/velocity are valid.
  - `sensor_gps` and `vehicle_gps_position`: never published.
  - `vehicle_global_position`: never published, or both `lat_lon_valid` and `alt_valid` are `False`.
- **During every verified flight** (`tools/demo verify` via [`tools/run_mission.py`](../tools/run_mission.py) and [`tools/flight_report.py`](../tools/flight_report.py)), the verifier subscribes to PX4's `/fmu/out/estimator_status_flags`, `/fmu/out/vehicle_local_position`, and `/fmu/out/failsafe_flags` and confirms that every sample while airborne reports vision fusion active, no GNSS fusion, and no global position.

## Losing the position

When PX4 loses its local position estimate in flight, `flight_node` stops sending commands and PX4 enters Descend mode (without a position PX4 cannot hold a point, so it descends while drifting with its velocity and any wind). Once position returns on the ground and the drone is landed and disarmed, the next mission starts normally.

Measured in simulation (calm, software rendering, 3 m altitude, 1 run each):

| Vehicle and condition | Position cut | Flight node silent after (s) | Commands after silence | Disarmed after (s) | Horizontal drift to touchdown (m) | Max horizontal excursion (m) | Touchdown down / sideways (m/s) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| `x500_vision`, hovering (0.00 m/s) | `EKF2_EV_CTRL=0` | 4.21 | 0 | 11.59 | 0.094 | 0.096 | 0.736 / 0.036 |
| `x500_vision`, moving (1.94 m/s) | `EKF2_EV_CTRL=0` | 4.12 | 0 | 11.64 | 14.761 | 15.063 | 0.735 / 1.234 |
| `x500`, hovering (0.01 m/s) | `EKF2_GPS_CTRL=0` | 4.26 | 0 | 11.66 | 0.068 | 0.068 | 0.730 / 0.004 |

While hovering in calm air, losing position drifted under 0.10 m. While cruising at 1.94 m/s, EKF2 continued dead-reckoning for 4.1 s before marking the position invalid, and PX4 then descended without horizontal velocity braking, drifting 14.8 m horizontally and touching down at 1.23 m/s sideways. On `x500`, keeping GPS off for 65.0 s through landing and on the ground did not block recovery: position became valid 4.2 s after restoring `EKF2_GPS_CTRL=7`, and the next mission flew normally.

## What this proves and what it does not

- **This proves:** our software—startup checks, `flight_node`, behaviour-tree missions, repeated missions, multi-flight missions, `core` restarts on the ground, and flight verification—flies without GPS and without a global position when PX4 has a local position source.
- **This does not prove:** that camera-based positioning (visual odometry, VIO, SLAM, or optical flow) works. In `x500_vision`, Gazebo's `OdometryPublisher` feeds exact simulator odometry directly into PX4's Gazebo bridge with no camera, feature tracking, noise model, or companion-computer latency. Real camera-based localization must still be built, calibrated, time-aligned, and verified separately.
