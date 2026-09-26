#!/usr/bin/env python3
"""One bounded headless scenario test: world, mission, and actual sensor frames."""
import json
import subprocess
import sys
import time
from pathlib import Path

data = json.loads(Path('/run/edra/scenario.json').read_text())
topics = ''
deadline = time.monotonic() + 90
while time.monotonic() < deadline:
    try:
        topics = subprocess.run(['gz', 'topic', '-l'], capture_output=True, text=True, check=True, timeout=10).stdout
    except (subprocess.CalledProcessError, subprocess.TimeoutExpired):
        pass
    if f"/world/{data['world']}/" in topics:
        break
    time.sleep(1)
else:
    raise SystemExit(f"project world {data['world']} is not loaded")
camera = data['camera']
probe = None
if camera['kind'] == 'none':
    model = data['vehicle'].removeprefix('gz_')
    if any(f'/model/{model}/' in topic and '/sensor/' in topic and '/image' in topic
           for topic in topics.splitlines()):
        raise SystemExit('base x500 unexpectedly exposes a camera image')
if camera['kind'] != 'none':
    args = ['ros2', 'run', 'edra_camera', 'camera_probe', '--frame', camera['expected_frame'], '--seconds', '30']
    if camera['kind'] == 'depth':
        args.append('--depth')
    probe = subprocess.Popen(args)
mission = subprocess.run([sys.executable, '/opt/edra/tools/run_mission.py'], timeout=300, check=False)
if probe is not None:
    camera_code = probe.wait(timeout=40)
else:
    camera_code = 0
raise SystemExit(0 if mission.returncode == 0 and camera_code == 0 else 1)
