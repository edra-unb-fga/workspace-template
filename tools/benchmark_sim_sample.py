#!/usr/bin/env python3
"""Collect Gazebo RTF and camera source rate evidence inside the sim container."""
import argparse
from contextlib import ExitStack, contextmanager
import json
import math
from pathlib import Path
import re
import subprocess
import sys
import threading
import time
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
from benchmark_sample import distribution, write_signal


def wait_for_camera_source_topic(bridge_file, timeout_s=120.0):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if bridge_file.is_file():
            try:
                bridge = yaml.safe_load(bridge_file.read_text()) or []
                for item in bridge:
                    if isinstance(item, dict) and item.get('ros_topic_name') == '/camera/image_raw':
                        gz_topic = item.get('gz_topic_name')
                        if gz_topic:
                            return gz_topic
            except (OSError, yaml.YAMLError):
                pass
        time.sleep(.2)
    raise RuntimeError('camera bridge mapping never became ready')


def read_window_state(window_file):
    try:
        return json.loads(window_file.read_text()).get('state')
    except (FileNotFoundError, OSError, ValueError, TypeError):
        return None


@contextmanager
def gazebo_reader(measuring_event, option, topic, field):
    values = []
    pattern = re.compile(field + r':\s*([\d.eE+-]+)')
    proc = subprocess.Popen(
        ['gz', 'topic', option, '-t', topic],
        stdout=subprocess.PIPE,
        stderr=subprocess.DEVNULL,
        text=True,
    )

    def read():
        for line in proc.stdout:
            match = pattern.search(line)
            if match and measuring_event.is_set():
                value = float(match[1])
                if math.isfinite(value):
                    values.append(value)

    reader = threading.Thread(target=read, daemon=True)
    reader.start()
    try:
        yield values
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()
        reader.join(timeout=2)


def collect_sim_metrics(args, world, source_topic, measuring_event, factors, source_rates):
    if args.ready_file:
        write_signal(
            args.ready_file,
            {'ready_wall_epoch_s': time.time(), 'world': world, 'gazebo_topic': source_topic},
        )
    deadline = time.monotonic() + args.timeout
    while time.monotonic() < deadline:
        state = read_window_state(args.window_file)
        if state == 'measuring':
            measuring_event.set()
        elif state == 'done':
            measuring_event.clear()
            break
        time.sleep(.05)
    else:
        measuring_event.clear()
        raise RuntimeError('timed out waiting for benchmark measurement window completion')

    if not factors:
        raise RuntimeError('missing Gazebo RTF samples')
    if not source_rates:
        raise RuntimeError('missing Gazebo camera source rate samples')
    return {
        'world': world,
        'gazebo_topic': source_topic,
        'rtf': distribution(factors),
        'gazebo_wall_hz': distribution(source_rates),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--window-file', required=True, type=Path)
    parser.add_argument('--ready-file', type=Path)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--bridge-file', type=Path, default=Path('/tmp/reference-bridge.yaml'))
    parser.add_argument('--scenario-file', type=Path, default=Path('/run/reference/scenario.json'))
    parser.add_argument('--timeout', type=float, default=480.0)
    args = parser.parse_args()
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error('timeout must be finite and positive')

    scenario = json.loads(args.scenario_file.read_text())
    world = scenario['world']
    source_topic = wait_for_camera_source_topic(args.bridge_file)
    measuring_event = threading.Event()
    with ExitStack() as stack:
        factors = stack.enter_context(
            gazebo_reader(measuring_event, '-e', f'/world/{world}/stats', 'real_time_factor')
        )
        rates = stack.enter_context(
            gazebo_reader(measuring_event, '-f', source_topic, 'average rate')
        )
        report = collect_sim_metrics(args, world, source_topic, measuring_event, factors, rates)
        write_signal(args.output, report)
        print(json.dumps(report), flush=True)


if __name__ == '__main__':
    main()
