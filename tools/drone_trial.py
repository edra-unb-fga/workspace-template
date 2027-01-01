#!/usr/bin/env python3
"""Fly the start files of a drone's computer (drone/) against the simulator, over a simulated serial cable.

First run `tools/demo up first_hover --max-rtf 1.1`. This takes PX4 away from the simulator's own ROS side and joins
it to drone/compose.yaml by a cable of 921600 baud: no simulator clock, no simulator files. It says nothing about
real hardware, a real serial port or a camera. The 1.1 lets a slow simulator catch up with `core`, which goes by the
computer's clock here. Afterwards run `tools/demo down`.
"""

import argparse
import contextlib
import inspect
import json
import os
import pty
import re
import subprocess
import sys
import tempfile
import threading
import time
import tty
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
BAUD = 921600
RECORD = '/run/reference/scenario.json'
PX4 = ['/opt/reference/tools/bin/gz-env']
PX4_BIN = '/opt/px4/build/px4_sitl_default/bin/px4-'


def carry(source, sink, baud, connected=lambda: True):
    """Copy bytes no faster than a serial cable does: ten bits for each byte. What is sent while it is cut is lost."""
    import os
    import time

    free_at = time.monotonic()
    while data := os.read(source, 256):
        if connected():
            view = memoryview(data)
            while view:
                view = view[os.write(sink, view) :]
        free_at = max(free_at + len(data) * 10 / baud, time.monotonic() - 0.005)
        time.sleep(max(0.0, free_at - time.monotonic()))


# PX4's end of the cable. It runs in the simulator's container, whose serial ports nobody else can open.
PX4_END = f"""
import os, pty, threading, tty
{inspect.getsource(carry)}
port, name = pty.openpty()
tty.setraw(name)
if os.path.lexists('/tmp/ttyPX4'):
    os.remove('/tmp/ttyPX4')
os.symlink(os.ttyname(name), '/tmp/ttyPX4')
os.write(2, b'ready\\n')
threading.Thread(target=carry, args=(port, 1, {BAUD}), daemon=True).start()
while data := os.read(0, 4096):
    os.write(port, data)
"""


def run(command, timeout=60, **options):
    return subprocess.run(command, text=True, check=True, timeout=timeout, **options)


def say(text):
    print(f'{time.strftime("%H:%M:%S")} {text}', flush=True)


class Simulator:
    def __init__(self):
        self.project = json.loads((ROOT / '.runtime/launch.json').read_text())['project_name']
        self.sim, self.core = (self._container(service) for service in ('sim', 'core'))

    def _container(self, service):
        labels = (f'project={self.project}', f'service={service}')
        filters = [part for label in labels for part in ('--filter', f'label=com.docker.compose.{label}')]
        found = run(['docker', 'ps', '-q', *filters], capture_output=True).stdout.split()
        if len(found) != 1:
            raise SystemExit(f'no running {service} of {self.project}; first run tools/demo up as in --help')
        return found[0]

    def px4(self, module, *args):
        command = ['docker', 'exec', self.sim, *PX4, PX4_BIN + module, *args]
        return run(command, capture_output=True).stdout

    def on_the_ground(self):
        """What PX4 itself says, not what any part under test believes."""
        landed = re.search(r'^\s*landed: (\w+)', self.px4('listener', 'vehicle_land_detected', '-n', '1'), re.M)
        armed = re.search(r'^\s*armed: (\w+)', self.px4('listener', 'actuator_armed', '-n', '1'), re.M)
        if not (landed and armed):
            raise SystemExit('PX4 does not say whether it has landed')
        return landed[1] == 'True' and armed[1] == 'False'

    def wait_until(self, on_the_ground, limit):
        started = time.monotonic()
        while self.on_the_ground() != on_the_ground:
            if time.monotonic() - started > limit:
                raise SystemExit(f'PX4 is not {"on the ground" if on_the_ground else "in the air"} after {limit} s')
            time.sleep(0.3)
        return time.monotonic() - started


class Cable:
    def __init__(self, simulator):
        self.joined = True
        self.drone_side, port = pty.openpty()
        tty.setraw(port)
        self.port = os.ttyname(port)
        self.px4_end = subprocess.Popen(
            ['docker', 'exec', '-i', simulator.sim, 'python3', '-u', '-c', PX4_END],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
        )
        if self.px4_end.stderr.readline() != b'ready\n':
            raise SystemExit('the simulated cable did not start')
        to_px4, from_px4 = self.px4_end.stdin.fileno(), self.px4_end.stdout.fileno()
        for source, sink in ((self.drone_side, to_px4), (from_px4, self.drone_side)):
            threading.Thread(target=carry, args=(source, sink, BAUD, lambda: self.joined), daemon=True).start()

    def cut(self, seconds):
        self.joined = False
        time.sleep(seconds)
        self.joined = True


class Drone:
    """drone/compose.yaml as it is, except for what a real drone has: a serial port and its own link image."""

    def __init__(self, simulator, cable, build):
        self.folder = tempfile.TemporaryDirectory()
        link = {'devices': '!reset []', 'volumes': [f'{cable.port}:/dev/ttyPX4']}
        if not build:  # the simulator's image has the same program
            image = run(['docker', 'inspect', '-f', '{{.Config.Image}}', simulator.sim], capture_output=True).stdout
            link |= {'image': image.strip(), 'entrypoint': ['/usr/local/bin/MicroXRCEAgent']}
        override = Path(self.folder.name) / 'cable.yaml'
        # JSON is YAML, except that a tag must not have quotes.
        override.write_text(json.dumps({'services': {'link': link}}).replace('"!reset []"', '!reset []'))
        self.compose = ['docker', 'compose', '-p', f'{simulator.project}-drone', '--env-file', '/dev/null']
        self.compose += ['-f', str(ROOT / 'drone/compose.yaml'), '-f', str(override)]
        self.build = build

    def start(self):
        if self.build:
            run([*self.compose, 'build', 'link'], timeout=1800)
        run([*self.compose, 'up', '-d', '--no-build', '--pull', 'never', 'link', 'core'])
        deadline = time.monotonic() + 60
        while subprocess.run([*self.compose, 'exec', '-T', 'core', 'test', '-e', RECORD], check=False).returncode:
            if time.monotonic() > deadline:
                raise SystemExit('core did not make its run record; see artifacts/drone_trial.log')
            time.sleep(1)

    def tool(self, *command):
        return [*self.compose, 'exec', '-T', 'core', 'tools/inside.sh', 'python3', *command]

    def stop(self):
        with contextlib.suppress(subprocess.SubprocessError):
            run([*self.compose, 'logs', '--no-color'], stdout=(ROOT / 'artifacts/drone_trial.log').open('w'))
        run([*self.compose, 'down', '-t', '5'])


def fly(drone):
    run(drone.tool('tools/verify.py', '--core-only'), timeout=240)


def fly_with_cut(simulator, cable, drone, seconds):
    mission = subprocess.Popen(drone.tool('tools/run_mission.py'))
    simulator.wait_until(on_the_ground=False, limit=90)
    time.sleep(8)  # it hovers from about 5 s to 15 s after it has left the ground
    say(f'cable cut for {seconds:g} s')
    started = time.monotonic()
    threading.Thread(target=cable.cut, args=(seconds,), daemon=True).start()
    simulator.wait_until(on_the_ground=True, limit=60)
    say(f'PX4 is landed and disarmed {time.monotonic() - started:.1f} s after the cut')
    if mission.wait(timeout=90) == 0:
        raise SystemExit('the mission says that it succeeded, but the cable was cut')
    say(f'the mission ended with exit code {mission.returncode}')


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--cut', type=float, action='append', default=[], metavar='SECONDS')
    parser.add_argument('--build', action='store_true', help="build and use the drone's own link image")
    args = parser.parse_args()
    simulator = Simulator()
    run(['docker', 'stop', '-t', '5', simulator.core], stdout=subprocess.DEVNULL)
    cable = Cable(simulator)
    simulator.px4('uxrce_dds_client', 'stop')
    simulator.px4('uxrce_dds_client', 'start', '-t', 'serial', '-d', '/tmp/ttyPX4', '-b', str(BAUD))
    (ROOT / 'artifacts').mkdir(exist_ok=True)
    drone = Drone(simulator, cable, args.build)
    try:
        drone.start()
        say('flight over the simulated cable')
        fly(drone)
        for seconds in args.cut:
            fly_with_cut(simulator, cable, drone, seconds)
            say('and once more, without starting anything again')
            fly(drone)
    finally:
        drone.stop()
        cable.px4_end.kill()
    say('passed')


if __name__ == '__main__':
    sys.exit(main())
