#!/usr/bin/env python3
"""One bounded headless scenario test: world, mission, and actual sensor frames."""

import argparse
import contextlib
import json
import os
import re
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from scenario import verify_mission_timeout_s

# What tools/demo verify flies on the scenario flight_report, in place of its mission: the test leg with the heading
# kept and set, and a cancel at speed. See flight_trial.py and flight_report.py, which know the limits.
TRIALS = ('tour', 'leg', 'cancel')


def interrupted(token):
    return token is not None and not (Path('/run/reference') / token).exists()


def verify_sim(data, deadline):
    topics = ''
    model = data['vehicle'].removeprefix('gz_')
    model_path = re.compile(rf'/model/{re.escape(model)}(?:_\d+)?/')
    while time.monotonic() < deadline:
        with contextlib.suppress(subprocess.CalledProcessError, subprocess.TimeoutExpired):
            topics = subprocess.run(
                ['gz', 'topic', '-l'], capture_output=True, text=True, check=True, timeout=10
            ).stdout
        if f'/world/{data["world"]}/' in topics and any(
            model_path.search(topic) and '/sensor/imu_sensor/imu' in topic for topic in topics.splitlines()
        ):
            break
        time.sleep(2)
    else:
        raise SystemExit(f'project world {data["world"]} or stock vehicle {model} is not ready')
    print(f'world {data["world"]} and vehicle {model} ready', flush=True)
    if data['camera']['kind'] == 'none' and any(
        model_path.search(topic) and '/sensor/' in topic and '/image' in topic for topic in topics.splitlines()
    ):
        raise SystemExit('base x500 unexpectedly exposes a camera image')


def verify_core(data, deadline, token=None):
    camera = data['camera']
    probe = None
    required_actions = {'/flight/takeoff', '/flight/go_to', '/flight/hold', '/flight/land'}
    required_topics = {'/clock'}
    if camera['kind'] != 'none':
        required_topics.update((camera['image_topic'], camera['info_topic']))
        if camera['kind'] == 'depth':
            required_topics.add(camera['depth_topic'])
            required_topics.add(camera['depth_info_topic'])
    while time.monotonic() < deadline:
        if interrupted(token):
            raise SystemExit('Interrupted before dispatch. Mission not sent.')
        try:
            actions = set(
                subprocess.run(
                    ['ros2', 'action', 'list'], capture_output=True, text=True, check=True, timeout=10
                ).stdout.splitlines()
            )
            ros_topics = set(
                subprocess.run(
                    ['ros2', 'topic', 'list', '--no-daemon', '--spin-time', '0.5'],
                    capture_output=True,
                    text=True,
                    check=True,
                    timeout=10,
                ).stdout.splitlines()
            )
        except (subprocess.CalledProcessError, subprocess.TimeoutExpired):
            actions, ros_topics = set(), set()
        if required_actions <= actions and required_topics <= ros_topics:
            break
        time.sleep(2)
    else:
        raise SystemExit('flight actions or expected camera bridge topics unavailable')
    print('flight actions and expected camera topics ready', flush=True)
    if data.get('name') == 'flight_report':
        fly_trials(token)
        return
    command = [
        sys.executable,
        str(Path(os.environ.get('REFERENCE_PLATFORM_ROOT') or '/opt/reference') / 'tools/run_mission.py'),
    ]
    if token is not None:
        command += ['--launcher-token', token]
    verification = data.get('verification', {'expect_flight': True})
    if verification['expect_flight']:
        command.append('--verify-flight')
    else:
        print(f'ground-only verification: {verification["reason"]}', flush=True)
    try:
        if camera['kind'] != 'none':
            args = [
                'ros2',
                'run',
                'camera_tools',
                'camera_probe',
                '--frame',
                camera['expected_frame'],
                '--seconds',
                '30',
            ]
            if camera['kind'] == 'depth':
                args.append('--depth')
            probe = subprocess.Popen(args)
        mission = subprocess.run(
            command,
            timeout=verify_mission_timeout_s(data['mission']['parameters'], data.get('max_rtf', 1.0)),
            check=False,
        )
        if interrupted(token):
            raise SystemExit(130)
        camera_code = probe.wait(timeout=45) if probe is not None else 0
    finally:
        if probe is not None and probe.poll() is None:
            probe.terminate()
            try:
                probe.wait(timeout=5)
            except subprocess.TimeoutExpired:
                probe.kill()
                probe.wait()
    if mission.returncode != 0 or camera_code != 0:
        raise SystemExit(1)


def fly_trials(token):
    tools = Path(__file__).resolve().parent
    for case in TRIALS:
        print(f'flight trial {case}', flush=True)
        trial = subprocess.Popen([sys.executable, '-u', str(tools / 'record_flight.py'), case])
        while trial.poll() is None:
            if interrupted(token):
                trial.terminate()
                trial.wait()
                subprocess.run([sys.executable, str(tools / 'land_now.py')], check=False)
                raise SystemExit(130)
            time.sleep(0.2)
        if trial.returncode != 0:
            raise SystemExit(f'flight trial {case} failed')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument(
        '--sim-only', action='store_true', help='verify only Gazebo world, vehicle IMU, and no-camera invariant'
    )
    mode.add_argument(
        '--core-only', action='store_true', help='verify only ROS flight actions, camera topics, probe, and mission'
    )
    parser.add_argument('--launcher-token', help=argparse.SUPPRESS)
    args = parser.parse_args()

    data = json.loads(Path('/run/reference/scenario.json').read_text())
    deadline = time.monotonic() + 180
    if not args.core_only:
        verify_sim(data, deadline)
    if not args.sim_only:
        verify_core(data, deadline, args.launcher_token)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
