# PX4 settings

PX4 decides what the drone does when a link or the battery fails, and how hard it
accelerates, tilts and turns. In simulation, startup writes the agreed settings to PX4,
reads them back from the running PX4, and stops if one differs. The reasons for each value
are in the [flight behaviour](flight-behaviour.md) contract.

## Where the values are

| What | Where |
| --- | --- |
| Speeds, accelerations, jerk, tilt and turning, in m/s, m/s² and degrees, who can take over, and position sources | `limits`, `supervisor` and `position.sources` of the [vehicle file](vehicles.md). All shipped vehicles share the limits of [`vehicles/x500.yaml`](../vehicles/x500.yaml); [`vehicles/x500_vision.yaml`](../vehicles/x500_vision.yaml) sets `position: {sources: [sim_truth]}` |
| Failsafes, the same for every vehicle: [section 5](flight-behaviour.md#5-px4-settings-this-depends-on) of the contract | [`tools/px4_settings.py`](../tools/px4_settings.py) |
| PX4's names and units for all of them | only `tools/px4_settings.py` |

`UXRCE_DDS_SYNCT` 0 is one of them and is needed on every drone. With PX4's default, 1, PX4 mixes a guess of our
computer's clock into its time stamps, and the [flight node](flight-node.md#time) never becomes ready.

In simulation only, startup also writes `SENS_GPS0_DELAY` 0 for `position: {sources: [gps]}`: PX4 expects GPS to be 110 ms late, but
Gazebo's arrives without delay, so PX4's speed would read too high at the end of speeding up and too
low at the end of braking. A real drone keeps the value of its own GPS receiver.

Also in simulation only, startup writes `SDLOG_ROTATE` 100. PX4 begins a new log at every takeoff. With its
default, 90, it first deletes the logs of the earlier flights of the same run unless a tenth of the
disk and 1 GiB more are free. With 100 it does so only when less than 1 GiB is free.

Two more are for simulation only, because nobody holds a radio there: `COM_FAIL_ACT_T` 0 and `COM_ARM_WO_GPS` 1. A real
drone keeps [its own values](flight-behaviour.md#5-px4-settings-this-depends-on).

For a vehicle with `position: {sources: [gps]}` (such as `x500`), startup writes and reads back
`SYS_HAS_GPS=1`, `EKF2_GPS_CTRL=7` and `EKF2_EV_CTRL=0`, PX4's own defaults, in simulation only. It then checks
PX4's uORB topics (`estimator_status_flags`, `vehicle_local_position` and `failsafe_flags`) before
starting `MicroXRCEAgent`: GPS position and velocity aiding must be active (`cs_gnss_pos`,
`cs_gnss_vel`), external vision flags must be false, and local and global position must be valid.

For a vehicle with `position: {sources: [sim_truth]}` (such as `x500_vision`), startup writes and reads back the
following settings so PX4 fuses Gazebo's exact position without GPS (see [localization](localization.md)):

| Setting | Value | Why |
| --- | --- | --- |
| `SYS_HAS_GPS` | 0 | Tells PX4 the vehicle has no GPS receiver so the sensors hub does not accept GPS data |
| `EKF2_GPS_CTRL` | 0 | Disables GNSS position, altitude, velocity and heading fusion in EKF2 |
| `EKF2_EV_CTRL` | 15 | Fuses horizontal position (1), vertical position (2), 3D velocity (4) and yaw (8) from external vision |
| `EKF2_HGT_REF` | 3 | Uses external vision as the EKF2 height reference instead of GPS (default 1) |
| `EKF2_MAG_TYPE` | 5 | Turns off magnetometer fusion so compass heading does not fight external vision yaw |
| `SIM_GZ_EN_GPS` | 0 (simulation only) | Disables Gazebo's simulated GPS bridge so PX4 receives no GPS messages |
| `SIM_GZ_EN_ODOM` | 1 (simulation only) | Keeps Gazebo's simulated odometry bridge enabled so `x500_vision` feeds `vehicle_visual_odometry` |

After reading back all settings on a `position: {sources: [sim_truth]}` vehicle, startup also checks PX4's own
uORB topics (`estimator_status_flags`, `vehicle_local_position`, `failsafe_flags`, `sensor_gps`,
`vehicle_gps_position`, and `vehicle_global_position`) before starting `MicroXRCEAgent`. Startup
stops if PX4 is fusing GPS, reports any GPS data or valid global position, or has not activated
vision aiding.

`supervisor` names who can take over from the mission. Only `nobody` exists so far, and any
other value is refused.

## On a real drone

`tools/px4_settings.py file <vehicle>` prints these settings, without those for simulation only, as a file for QGroundControl. A person loads it; no
program writes to the drone. See [first flight of a real drone](first-real-flight.md#px4s-settings).

## Change a value

1. Edit the vehicle's file. A missing, misspelled or zero value is refused, by name, before a
   running session is touched. So is a new limit without new
   [braking numbers](vehicles.md#braking-numbers).
2. Start again with `tools/demo up <scenario> --dev --restart`, or rebuild both images. The
   [build guide](building.md#incremental-source-development) explains `--dev`.

Startup drops `PX4_PARAM_*` variables that are already in the container's environment, and names
them in the log.

Nothing changes a setting after startup: no mission, no goal and no program in this repository.
A ROS program could still make PX4 reset all of them, see the
[contract](flight-behaviour.md#acceleration-tilt-and-turning), so yours must not.

These limits act on `GotoSetpoint`, which the flight node sends for goals, and on PX4's own modes
such as Land. PX4 follows a `TrajectorySetpoint` without the limits on speed for goals,
acceleration, jerk and turning, so the node sends it only while PX4 starts
again after a position jump. Only the largest tilt holds there too.

## When startup stops

```text
PX4 does not have the agreed settings, so nothing may fly:
  reaction to a critical battery (COM_LOW_BAT_ACT): asked for 2 (Land), but PX4 has 3
```

Each line gives the setting in plain words, PX4's name, what was asked and what PX4 has. The
usual reasons:

- **PX4 changed the value itself.** It lowers a speed that is above its own maximum
  (`MPC_XY_VEL_MAX`, `MPC_Z_VEL_MAX_UP`, `MPC_Z_VEL_MAX_DN`), and it replaces many values at once
  when `SYS_VEHICLE_RESP`, `MPC_XY_VEL_ALL` or `MPC_Z_VEL_ALL` is zero or more.
- **`PX4 does not know this setting`**: another PX4 version renamed or removed it.
- **Any other message about PX4**, such as `cannot read` or `gave no answer`: PX4 stopped, still
  changes its settings, or gave no usable answer. Nothing was compared, so startup stops as well.

`tools/demo` also shows it in the same place when PX4, Gazebo or a bridge stops during startup, or
when PX4 does not connect to ROS.

## How the check works

PX4's startup script writes the values before it starts any flight code, so the drone is
disarmed. The check waits until that script has ended. After that only PX4's position
controller changes any of these settings by itself, and it looks at them at the start of
each round. The check reads all settings, waits until the controller has finished two more rounds,
and reads again until two readings are the same.

The program that connects PX4 to ROS starts only after the check has passed, so no flight over ROS
can begin before it. The result is never stored: each start of the `sim` container removes the
sign of an earlier one and checks again, and `core` starts only when `sim` is ready.
