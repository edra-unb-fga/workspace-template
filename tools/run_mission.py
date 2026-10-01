#!/usr/bin/env python3
"""Execute the explicit waypoint tree with parameters from the selected scenario."""
import json
import subprocess
from pathlib import Path

d = json.loads(Path('/run/reference/scenario.json').read_text())
m = d['mission']
x, y, z = m['waypoint_enu_m']
args = ['ros2', 'run', 'mission_executor', 'mission_runner', '--ros-args',
        '-p', 'tree_file:=/opt/reference/src/mission_executor/trees/waypoint.xml',
        '-p', 'use_sim_time:=true']
for key, value in [('takeoff_m', m['takeoff_m']), ('x', x), ('y', y), ('z', z),
                   ('tolerance_m', m['tolerance_m']), ('hold_s', m['hold_s']),
                   ('timeout_s', m['timeout_s'])]:
    args += ['-p', f'{key}:={value}']
raise SystemExit(subprocess.run(args, check=False).returncode)
