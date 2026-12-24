#!/usr/bin/env python3
"""The PX4 settings a flight depends on. Only this file knows PX4's names and units for them.

`env` prints them for PX4's startup script, which writes them before any flight code runs.
`check` reads them back from the running simulator's PX4 and fails if one differs.
"""

import argparse
import math
import re
import subprocess
import time
from pathlib import Path
from typing import NamedTuple

import yaml

import yamlio

# Every simulated model is this airframe, with or without a camera.
VEHICLE = Path(__file__).resolve().parents[1] / 'vehicles/x500.yaml'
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


def load_vehicle(path=VEHICLE):
    label = f'vehicles/{path.name}'
    try:
        vehicle = yamlio.load_unique(path.read_text())
    except (OSError, yaml.YAMLError) as exc:
        raise SettingsError(f'{label}: cannot read it: {" ".join(str(exc).split())}') from exc

    def same_fields(mapping, fields, where=''):
        if not isinstance(mapping, dict):
            raise SettingsError(f'{label}: {where or "the file"} must be a mapping')
        for field in [*fields, *mapping]:
            if field not in mapping or field not in fields:
                raise SettingsError(f'{label}: {where}{field}: {"missing" if field in fields else "unknown field"}')

    same_fields(vehicle, ('schema', 'name', 'supervisor', 'limits'))
    if vehicle['schema'] != 1 or vehicle['name'] != path.stem:
        raise SettingsError(f'{label}: schema must be 1 and name must be {path.stem}')
    if vehicle['supervisor'] != 'nobody':
        raise SettingsError(
            f'{label}: supervisor: {vehicle["supervisor"]} cannot take over yet. Only nobody is supported'
        )
    same_fields(vehicle['limits'], LIMITS, 'limits.')
    for field, value in vehicle['limits'].items():
        if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
            raise SettingsError(f'{label}: limits.{field} must be a number above 0, not {value!r}')
    return vehicle


def px4_settings(vehicle):
    """Translate a vehicle. The limits are its own; the failsafes are the same rules for every vehicle."""
    supervisor = vehicle['supervisor']
    if supervisor not in ('nobody', 'radio', 'ground_station'):
        raise SettingsError(f'no PX4 settings are agreed for {supervisor} as the one who can take over')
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
        Setting('COM_ARM_WO_GPS', 1, 'arming without GPS', 'allowed'),
        Setting(
            'NAV_DLL_ACT', ground_station, 'reaction to losing the ground station', 'Land' if ground_station else 'none'
        ),
    ]
    if supervisor == 'nobody':
        settings.append(Setting('COM_FAIL_ACT_T', 0.0, 'wait before a failsafe acts', 's'))
    elif supervisor == 'radio':
        settings.append(Setting('NAV_RCL_ACT', LAND, 'reaction to losing the radio', 'Land'))
        settings.append(Setting('COM_RCL_EXCEPT', 0, 'modes that ignore losing the radio', 'none'))
    else:
        settings.append(Setting('COM_DLL_EXCEPT', 0, 'modes that ignore losing the ground station', 'none'))
    return settings


SIMULATION = (
    # Gazebo's clock is the common one, so the ROS link must not correct PX4's time.
    Setting('UXRCE_DDS_SYNCT', 0, 'clock correction by the ROS link', 'off'),
    # PX4 expects GPS to be late, but Gazebo's arrives with the present time. The simulated drone has one GPS.
    Setting('SENS_GPS0_DELAY', 0, 'expected GPS delay', 'ms'),
)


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


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('command', choices=('env', 'check'))
    args = parser.parse_args(argv)
    try:
        settings = [*px4_settings(load_vehicle()), *SIMULATION]
        if args.command == 'env':
            print(*(f'PX4_PARAM_{setting.name}={setting.value}' for setting in settings), sep='\n')
        else:
            check(settings, read_settled(settings))
            print(f'PX4 has all {len(settings)} agreed settings')
    except SettingsError as exc:
        parser.exit(1, ''.join(f'{ERROR_LABEL}{line}\n' for line in str(exc).splitlines()))


if __name__ == '__main__':
    main()
