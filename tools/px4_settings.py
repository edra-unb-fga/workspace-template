#!/usr/bin/env python3
"""The PX4 settings a flight depends on. Only this file knows PX4's names and units for them.

`env` prints them for PX4's startup script, which writes them before any flight code runs.
`check` reads them back from the running simulator's PX4 and fails if one differs.
`file` prints them for a real drone, in the form QGroundControl loads. A person loads and compares it there.
"""

import argparse
import itertools
import json
import math
import re
import subprocess
import time
from pathlib import Path
from typing import NamedTuple

PX4_VERSION = 'v1.18.0'  # as in docker/pins.json, which the core image does not use to run
PX4_BIN = Path('/opt/px4/build/px4_sitl_default/bin')
# tools/demo shows the lines with this label when startup fails.
ERROR_LABEL = 'edra-startup-error: '
SETTLE_TIMEOUT_S = 30.0
# PX4 prints four decimals.
TOLERANCE = 1e-4

NOTHING, LAND = 0, 3  # NAV_DLL_ACT and NAV_RCL_ACT
LIMITS = {
    'sideways_speed_m_s': ('MPC_XY_CRUISE', 'sideways speed', 'm/s'),
    'climb_speed_m_s': ('MPC_Z_V_AUTO_UP', 'climb speed', 'm/s'),
    'descent_speed_m_s': ('MPC_Z_V_AUTO_DN', 'descent speed', 'm/s'),
    'sideways_acceleration_m_s2': ('MPC_ACC_HOR', 'sideways acceleration', 'm/s²'),
    'upward_acceleration_m_s2': ('MPC_ACC_UP_MAX', 'upward acceleration', 'm/s²'),
    'downward_acceleration_m_s2': ('MPC_ACC_DOWN_MAX', 'downward acceleration', 'm/s²'),
    'jerk_m_s3': ('MPC_JERK_AUTO', 'smoothness (jerk)', 'm/s³'),
    'tilt_deg': ('MPC_TILTMAX_AIR', 'largest tilt', '°'),
    'turn_speed_deg_s': ('MPC_YAWRAUTO_MAX', 'turn speed', '°/s'),
    'turn_acceleration_deg_s2': ('MPC_YAWRAUTO_ACC', 'turn acceleration', '°/s²'),
}


class SettingsError(ValueError):
    """The drone must not fly. The text says why."""


class Setting(NamedTuple):
    name: str  # PX4's name
    value: int | float
    what: str
    meaning: str  # a unit, or what the number stands for


POSITION_SOURCES = ('gps', 'sim_truth')


def position_sources(vehicle):
    position = vehicle.get('position')
    if not isinstance(position, dict) or not isinstance(position.get('sources'), list):
        raise SettingsError(f'no PX4 settings are agreed for position {position!r}')
    sources = tuple(position['sources'])
    if sources not in (('gps',), ('sim_truth',)):
        raise SettingsError(f'no PX4 settings are agreed for position.sources {list(sources)!r}')
    return sources


def px4_settings(vehicle):
    """Translate a vehicle. The limits are its own; the failsafes are the same rules for every vehicle."""
    supervisor = vehicle['supervisor']
    if supervisor not in ('nobody', 'radio', 'ground_station'):
        raise SettingsError(f'no PX4 settings are agreed for {supervisor} as the one who can take over')
    sources = position_sources(vehicle)
    settings = [
        Setting(name, float(vehicle['limits'][field]), what, unit) for field, (name, what, unit) in LIMITS.items()
    ]
    ground_station = LAND if supervisor == 'ground_station' else NOTHING
    settings += [
        Setting('COM_OBL_RC_ACT', 4, 'reaction to losing Offboard control', 'Land'),
        Setting('COM_OF_LOSS_T', 1.0, 'time until Offboard control counts as lost', 's'),
        Setting('COM_LOW_BAT_ACT', 2, 'reaction to a critical battery', 'Land'),
        Setting('COM_DISARM_LAND', 2.0, 'time from landing to disarming', 's'),
        Setting('COM_DISARM_PRFLT', 10.0, 'time armed without taking off', 's'),
        # Without a radio, as in simulation, these two do nothing. With one, PX4's default is to fly home.
        Setting('NAV_RCL_ACT', LAND, 'reaction to losing the radio', 'Land'),
        Setting('COM_RCL_EXCEPT', 0, 'modes that ignore losing the radio', 'none'),
        # The flight node measures every age with PX4's own clock. With PX4's default, 1, PX4 mixes its guess of our
        # wall clock into its stamps, and the node never becomes ready. In simulation, Gazebo's clock is also the
        # common one, so there is nothing to correct.
        Setting('UXRCE_DDS_SYNCT', 0, 'clock correction by the ROS link', 'off'),
        Setting(
            'NAV_DLL_ACT', ground_station, 'reaction to losing the ground station', 'Land' if ground_station else 'none'
        ),
    ]
    if supervisor == 'ground_station':
        settings.append(Setting('COM_DLL_EXCEPT', 0, 'modes that ignore losing the ground station', 'none'))
    if sources == ('sim_truth',):
        settings += [
            # No GPS on this vehicle: stop the sensors hub from accepting GPS data and disable GNSS aiding in EKF2.
            Setting('SYS_HAS_GPS', 0, 'GPS receiver', 'none'),
            Setting('EKF2_GPS_CTRL', 0, 'GPS fusion in EKF2', 'off'),
            # Fuse horizontal position (1), vertical position (2), 3D velocity (4) and yaw (8) from external vision.
            Setting('EKF2_EV_CTRL', 15, 'external vision fusion in EKF2', 'position, height, velocity and yaw'),
            # Use external vision as the height reference instead of GPS (PX4 default 1).
            Setting('EKF2_HGT_REF', 3, 'height reference in EKF2', 'vision'),
            # Turn off magnetometer fusion so compass heading does not fight external vision yaw.
            Setting('EKF2_MAG_TYPE', 5, 'magnetometer fusion in EKF2', 'off'),
        ]
    return settings


# PX4 begins a new log at every takeoff. With its default, 90, it first deletes the logs of the earlier flights of the
# same run, unless a tenth of the disk and 1 GiB more are free. With 100 it needs only the 1 GiB. px4_logs.py removes
# old runs.
KEEP_LOGS = Setting('SDLOG_ROTATE', 100, 'share of the disk that logs may fill', '%')
EVERY_SIMULATION = (
    KEEP_LOGS,
    # PX4 waits 5 s in Hold before it lands, so that a pilot can take over. Nobody holds a radio here. A real drone
    # keeps its own value of both: with 0 s, the sticks could not take over while PX4 lands by itself.
    Setting('COM_FAIL_ACT_T', 0.0, 'wait before a failsafe acts', 's'),
    Setting('COM_ARM_WO_GPS', 1, 'arming without GPS', 'allowed'),
)
SIMULATION = (
    *EVERY_SIMULATION,
    # PX4 expects GPS to be late, but Gazebo's arrives with the present time. The simulated drone has one GPS.
    Setting('SENS_GPS0_DELAY', 0, 'expected GPS delay', 'ms'),
    # PX4's defaults. On a real drone the pilot may have chosen others, for example a heading from two antennas.
    Setting('SYS_HAS_GPS', 1, 'GPS receiver', 'present'),
    Setting('EKF2_GPS_CTRL', 7, 'GPS fusion in EKF2', 'position, height and velocity'),
    Setting('EKF2_EV_CTRL', 0, 'external vision fusion in EKF2', 'off'),
)
SIM_TRUTH_ON_A_DRONE = (
    "position.sources: sim_truth is the simulator's exact position, which a real drone does not have. "
    'Write position: {sources: [gps]} into the vehicle file (docs/localization.md)'
)
SIMULATION_SIM_TRUTH = (
    *EVERY_SIMULATION,
    # Stop Gazebo's bridge from feeding simulated GPS into PX4, and keep its odometry bridge on.
    Setting('SIM_GZ_EN_GPS', 0, 'simulated GPS bridge', 'off'),
    Setting('SIM_GZ_EN_ODOM', 1, 'simulated odometry bridge', 'on'),
)

DRONE = (
    # In simulation the link needs no port, and nobody holds a radio.
    Setting('UXRCE_DDS_CFG', 102, 'port of the ROS link', 'TELEM 2'),
    Setting('SER_TEL2_BAUD', 921600, 'speed of that port', 'baud'),
    Setting('MAN_OVERRIDE_SPD', 1.0, 'how fast a stick must move to take over', 'half its travel in half a second'),
)

VISION_REQUIRED_ESTIMATOR = ('cs_ev_pos', 'cs_ev_hgt', 'cs_ev_vel', 'cs_ev_yaw')
VISION_FORBIDDEN_ESTIMATOR = ('cs_gnss_pos', 'cs_gnss_vel', 'cs_gps_hgt', 'cs_gnss_yaw', 'cs_aux_gpos')
VISION_REQUIRED_LOCAL = ('xy_valid', 'z_valid', 'v_xy_valid', 'v_z_valid')
VISION_FORBIDDEN_LOCAL = ('xy_global', 'z_global')
VISION_REQUIRED_FAILSAFE = ('global_position_invalid', 'global_position_invalid_relaxed')
GPS_REQUIRED_ESTIMATOR = ('cs_gnss_pos', 'cs_gnss_vel')
GPS_FORBIDDEN_ESTIMATOR = VISION_REQUIRED_ESTIMATOR
GPS_REQUIRED_LOCAL = (*VISION_REQUIRED_LOCAL, 'xy_global', 'z_global')
GPS_REQUIRED_FALSE_FAILSAFE = (
    'global_position_invalid',
    'local_position_invalid',
    'local_altitude_invalid',
    'local_velocity_invalid',
)
VISION_MAX_GAP_S = 2.5
VISION_MAX_GAP_ESTIMATOR_S = 3.5  # PX4 sends this one once a second and at each change; two may get lost


def _vision_stream_window(rows, start, end, max_gap, label):
    """Return samples in [start, end] and a gap/missing error message, if any."""
    if not (
        isinstance(start, int | float)
        and not isinstance(start, bool)
        and isinstance(end, int | float)
        and not isinstance(end, bool)
        and math.isfinite(start)
        and math.isfinite(end)
        and end > start
    ):
        return [], f'{label}: invalid flight window'
    in_window = []
    for row in rows:
        t = row.get('t')
        if not isinstance(t, int | float) or isinstance(t, bool) or not math.isfinite(t):
            return [], f'{label}: non-finite timestamp'
        if start <= t <= end:
            in_window.append(row)
    if not in_window:
        return [], f'{label}: no samples during flight'
    stamps = [row['t'] for row in in_window]
    if stamps[0] - start > max_gap + 1e-9:
        return in_window, f'{label}: {stamps[0] - start:.2f} s gap at start (limit {max_gap:g} s)'
    for a, b in itertools.pairwise(stamps):
        if b < a:
            return in_window, f'{label}: timestamps moved backwards'
        if b - a > max_gap + 1e-9:
            return in_window, f'{label}: {b - a:.2f} s gap during flight (limit {max_gap:g} s)'
    if end - stamps[-1] > max_gap + 1e-9:
        return in_window, f'{label}: {end - stamps[-1]:.2f} s gap at end (limit {max_gap:g} s)'
    return in_window, None


def check_vision_flight(estimator, position, failsafe, start, end):
    """Verify continuous PX4 vision aiding without GPS or global position across [start, end]."""
    failures = []
    est, err = _vision_stream_window(estimator, start, end, VISION_MAX_GAP_ESTIMATOR_S, 'estimator_status_flags')
    if err:
        failures.append(err)
    if est and any(row.get(flag) is not True for row in est for flag in VISION_REQUIRED_ESTIMATOR):
        failures.append('vision aiding')
    if est and any(row.get(flag) is not False for row in est for flag in VISION_FORBIDDEN_ESTIMATOR):
        failures.append('no GPS')

    pos, err = _vision_stream_window(position, start, end, VISION_MAX_GAP_S, 'vehicle_local_position')
    if err:
        failures.append(err)
    flags, err = _vision_stream_window(failsafe, start, end, VISION_MAX_GAP_S, 'failsafe_flags')
    if err:
        failures.append(err)
    if (pos and any(row.get(flag) is not False for row in pos for flag in VISION_FORBIDDEN_LOCAL)) or (
        flags and any(row.get(flag) is not True for row in flags for flag in VISION_REQUIRED_FAILSAFE)
    ):
        failures.append('no global position')
    return failures


def simulation_settings(vehicle):
    return SIMULATION_SIM_TRUTH if position_sources(vehicle) == ('sim_truth',) else SIMULATION


def settings_file(vehicle):
    """The settings of a real drone as QGroundControl saves and loads them. It skips lines that start with #."""
    lines = [
        f'# PX4 {PX4_VERSION} settings for the vehicle {vehicle["name"]}. Load this file with QGroundControl, restart the',
        '# flight controller and load it again: every setting must then match. docs/first-real-flight.md says how.',
        '# Not in here: calibration, radio and motor setup, and the tuning of the frame.',
        '#',
        '# Vehicle-Id Component-Id Name Value Type',
    ]
    for name, value, what, meaning in [*DRONE, *px4_settings(vehicle)]:
        kind = 6 if isinstance(value, int) else 9  # MAV_PARAM_TYPE_INT32 and _REAL32
        lines += [f'# {what}: {value:.10g} ({meaning})', f'1\t1\t{name}\t{value:.10g}\t{kind}']
    return '\n'.join(lines) + '\n'


def check(settings, reported):
    """Raise unless PX4 has every setting. `reported` maps PX4's names to its values, from any source."""
    problems = []
    for name, value, what, meaning in settings:
        has = reported.get(name)
        if has is None:
            problems.append(f'{what} ({name}): asked for {value:g} ({meaning}), but PX4 does not know this setting')
        elif not math.isclose(has, value, rel_tol=0.0, abs_tol=TOLERANCE):
            problems.append(f'{what} ({name}): asked for {value:g} ({meaning}), but PX4 has {has:g}')
    if problems:
        raise SettingsError('\n  '.join(['PX4 does not have the agreed settings, so nothing may fly:', *problems]))


def px4(module, *args):
    """Ask the running PX4 and return its answer."""
    command = [str(PX4_BIN / f'px4-{module}'), *args]
    try:
        result = subprocess.run(command, capture_output=True, text=True, timeout=10, check=False)
    except (OSError, subprocess.TimeoutExpired) as exc:
        raise SettingsError(f'cannot ask PX4 for its settings: {exc}') from exc
    return result.returncode, result.stdout + result.stderr


def read(settings):
    reported = {}
    for setting in settings:
        code, answer = px4('param', 'show', '-q', setting.name)
        if code == 1 and not answer.strip():  # how PX4's quiet mode says it does not know a name
            continue
        try:
            if code:
                raise ValueError
            value = float(answer)
            if not math.isfinite(value):
                raise ValueError
            reported[setting.name] = value
        except ValueError:
            raise SettingsError(f'cannot read {setting.what} ({setting.name}) from PX4: {answer.strip()!r}') from None
    return reported


def controller_rounds():
    code, answer = px4('perf')
    if code:
        raise SettingsError(f'PX4 gave no answer about its position controller: {answer.strip()!r}')
    match = re.search(r'mc_pos_control: cycle time: (\d+) events', answer)
    if not match:
        raise SettingsError("PX4's position controller is not running, so its settings cannot be checked")
    return int(match[1])


def read_settled(settings, timeout=SETTLE_TIMEOUT_S):
    """Read the settings once PX4 has stopped changing them itself.

    After startup only PX4's position controller does that. It looks at all settings at the start of a
    round. The round running now may have looked too early, but the next one has seen what we read, so if
    our reading is still the same after both, PX4 leaves it as it is.
    """
    deadline = time.monotonic() + timeout
    reported = read(settings)
    while True:
        rounds = controller_rounds()
        while controller_rounds() < rounds + 2:
            if time.monotonic() > deadline:
                raise SettingsError("PX4's position controller stands still, so its settings cannot be checked")
            time.sleep(0.05)
        previous, reported = reported, read(settings)
        if reported == previous:
            return reported
        if time.monotonic() > deadline:
            raise SettingsError(f'PX4 still changes its settings after {timeout:g} s')


def parse_listener(topic, answer):
    """Parse key: value lines from `px4-listener <topic> -n 1`. Returns None if the topic was never published."""
    if 'never published' in answer.lower():
        return None
    fields = {}
    for line in answer.splitlines():
        match = re.match(r'^\s*([a-z0-9_]+):\s*(.+?)\s*$', line)
        if not match:
            continue
        key, raw = match[1], match[2]
        fields[key] = True if raw == 'True' else False if raw == 'False' else raw
    if not fields:
        raise SettingsError(f'cannot read {topic} from PX4: {answer.strip()!r}')
    return fields


def listen(topic):
    code, answer = px4('listener', topic, '-n', '1')
    if 'never published' in answer.lower():
        return None
    if code:
        raise SettingsError(f'cannot read {topic} from PX4: {answer.strip()!r}')
    return parse_listener(topic, answer)


def check_vision_aiding(timeout=SETTLE_TIMEOUT_S):
    """Verify from PX4's own uORB reports that vision is fused, GPS is absent, and there is no global position."""
    deadline = time.monotonic() + timeout
    waiting = []
    while True:
        est = listen('estimator_status_flags')
        local = listen('vehicle_local_position')
        failsafe = listen('failsafe_flags')
        for gps_topic in ('sensor_gps', 'vehicle_gps_position'):
            if listen(gps_topic) is not None:
                raise SettingsError(f'PX4 published {gps_topic}, but this vehicle must have no GPS')
        gpos = listen('vehicle_global_position')
        if gpos is not None and (gpos.get('lat_lon_valid') is True or gpos.get('alt_valid') is True):
            raise SettingsError('PX4 reports a valid vehicle_global_position, but this vehicle must have no GPS')
        if gpos is not None and any(gpos.get(flag) is not False for flag in ('lat_lon_valid', 'alt_valid')):
            raise SettingsError('vehicle_global_position lat_lon_valid/alt_valid missing or not False')
        if est is not None:
            forbidden = [flag for flag in VISION_FORBIDDEN_ESTIMATOR if est.get(flag) is True]
            if forbidden:
                raise SettingsError(
                    f'PX4 is fusing GPS or global position ({", ".join(forbidden)}), not vision without GPS'
                )
        if local is not None and any(local.get(flag) is True for flag in VISION_FORBIDDEN_LOCAL):
            raise SettingsError('PX4 reports a global local-position reference (xy_global/z_global)')
        if failsafe is not None and any(failsafe.get(flag) is False for flag in VISION_REQUIRED_FAILSAFE):
            raise SettingsError('PX4 failsafe_flags reports a valid global position, but this vehicle must have no GPS')

        waiting = []
        if est is None:
            waiting.append('estimator_status_flags not yet published')
        else:
            missing = [flag for flag in VISION_REQUIRED_ESTIMATOR if est.get(flag) is not True]
            if missing:
                waiting.append(f'vision aiding not active ({", ".join(missing)})')
            unknown = [flag for flag in VISION_FORBIDDEN_ESTIMATOR if est.get(flag) is not False]
            if unknown:
                waiting.append(f'GNSS flags missing or not False ({", ".join(unknown)})')
        if local is None:
            waiting.append('vehicle_local_position not yet published')
        else:
            missing = [flag for flag in VISION_REQUIRED_LOCAL if local.get(flag) is not True]
            if missing:
                waiting.append(f'local position not valid ({", ".join(missing)})')
            if any(local.get(flag) is not False for flag in VISION_FORBIDDEN_LOCAL):
                waiting.append('xy_global/z_global missing or not False')
        if failsafe is None:
            waiting.append('failsafe_flags not yet published')
        elif any(failsafe.get(flag) is not True for flag in VISION_REQUIRED_FAILSAFE):
            waiting.append('failsafe_flags.global_position_invalid(_relaxed) not True')
        elif any(
            failsafe.get(flag) is not False
            for flag in ('local_position_invalid', 'local_altitude_invalid', 'local_velocity_invalid')
        ):
            waiting.append('failsafe_flags still reports invalid local position/altitude/velocity')

        if not waiting:
            return
        if time.monotonic() > deadline:
            raise SettingsError(
                f'PX4 did not report vision aiding without GPS within {timeout:g} s: {"; ".join(waiting)}'
            )
        time.sleep(0.2)


def check_gps_aiding(timeout=SETTLE_TIMEOUT_S):
    """Verify from PX4's own uORB reports that GPS is fused, external vision is absent, and global position is valid."""
    deadline = time.monotonic() + timeout
    waiting = []
    while True:
        est = listen('estimator_status_flags')
        local = listen('vehicle_local_position')
        failsafe = listen('failsafe_flags')
        if est is not None:
            forbidden = [flag for flag in GPS_FORBIDDEN_ESTIMATOR if est.get(flag) is True]
            if forbidden:
                raise SettingsError(f'PX4 is fusing external vision ({", ".join(forbidden)}), not GPS')

        waiting = []
        if est is None:
            waiting.append('estimator_status_flags not yet published')
        else:
            missing = [flag for flag in GPS_REQUIRED_ESTIMATOR if est.get(flag) is not True]
            if missing:
                waiting.append(f'GPS aiding not active ({", ".join(missing)})')
            unknown = [flag for flag in GPS_FORBIDDEN_ESTIMATOR if est.get(flag) is not False]
            if unknown:
                waiting.append(f'vision flags missing or not False ({", ".join(unknown)})')
        if local is None:
            waiting.append('vehicle_local_position not yet published')
        else:
            missing = [flag for flag in GPS_REQUIRED_LOCAL if local.get(flag) is not True]
            if missing:
                waiting.append(f'local/global position not valid ({", ".join(missing)})')
        if failsafe is None:
            waiting.append('failsafe_flags not yet published')
        else:
            bad = [flag for flag in GPS_REQUIRED_FALSE_FAILSAFE if failsafe.get(flag) is not False]
            if bad:
                waiting.append(f'failsafe_flags still reports invalid position ({", ".join(bad)})')

        if not waiting:
            return
        if time.monotonic() > deadline:
            raise SettingsError(f'PX4 did not report GPS aiding within {timeout:g} s: {"; ".join(waiting)}')
        time.sleep(0.2)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('command', choices=('env', 'check', 'file'))
    parser.add_argument('source', help='the run record, which holds the vehicle; for file, the name of a vehicle')
    args = parser.parse_args(argv)
    if args.command == 'file':
        import scenario  # it needs LIMITS from here

        try:
            vehicle = scenario.load_vehicle(args.source, simulated=False)
            if 'sim_truth' in vehicle['position']['sources']:
                raise scenario.ScenarioError(SIM_TRUTH_ON_A_DRONE)
            print(settings_file(vehicle), end='')
        except scenario.ScenarioError as exc:
            parser.exit(2, f'{exc}\n')
        return
    try:
        vehicle = json.loads(Path(args.source).read_text())['vehicle']
        settings = [*px4_settings(vehicle), *simulation_settings(vehicle)]
        if args.command == 'env':
            print(*(f'PX4_PARAM_{setting.name}={setting.value}' for setting in settings), sep='\n')
        else:
            check(settings, read_settled(settings))
            print(f'PX4 has all {len(settings)} agreed settings')
            sources = position_sources(vehicle)
            if sources == ('sim_truth',):
                check_vision_aiding()
                print('PX4 reports vision aiding active, no GPS and no global position')
            elif sources == ('gps',):
                check_gps_aiding()
                print('PX4 reports GPS aiding active and global position valid')
    except SettingsError as exc:
        parser.exit(1, ''.join(f'{ERROR_LABEL}{line}\n' for line in str(exc).splitlines()))


if __name__ == '__main__':
    main()
