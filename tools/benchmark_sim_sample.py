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


class GazeboStream:
    """Thread-safe sample accumulator and liveness state for one gz topic subprocess."""

    def __init__(self, proc):
        self.proc = proc
        self.values = []
        self.seen_event = threading.Event()


@contextmanager
def gazebo_reader(measuring_event, option, topic, field):
    pattern = re.compile(field + r':\s*([\d.eE+-]+)')
    proc = subprocess.Popen(
        ['gz', 'topic', option, '-t', topic],
        stdout=subprocess.PIPE,
        stderr=subprocess.DEVNULL,
        text=True,
    )
    stream = GazeboStream(proc)

    def read():
        for line in proc.stdout:
            match = pattern.search(line)
            if match:
                value = float(match[1])
                if math.isfinite(value):
                    stream.seen_event.set()
                    if measuring_event.is_set():
                        stream.values.append(value)

    reader = threading.Thread(target=read, daemon=True)
    reader.start()
    try:
        yield stream
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()
        reader.join(timeout=2)


def _check_stream_alive(stream, label):
    proc = getattr(stream, 'proc', None)
    if proc is not None:
        rc = proc.poll()
        if rc is not None:
            raise RuntimeError(f'{label} reader exited unexpectedly (exit {rc})')


def _wait_for_streams_ready(factors_stream, rates_stream, timeout_s):
    streams = [('Gazebo RTF', factors_stream), ('Gazebo camera source rate', rates_stream)]
    deadline = time.monotonic() + timeout_s
    while True:
        for label, stream in streams:
            _check_stream_alive(stream, label)
        if all(getattr(stream, 'seen_event', None) is None or stream.seen_event.is_set() for _, stream in streams):
            return
        if time.monotonic() >= deadline:
            missing = [label for label, s in streams if getattr(s, 'seen_event', None) and not s.seen_event.is_set()]
            raise RuntimeError(f"timed out waiting for initial {', '.join(missing)} sample(s)")
        time.sleep(.05)


def collect_sim_metrics(args, world, source_topic, measuring_event, factors_stream, rates_stream):
    _wait_for_streams_ready(factors_stream, rates_stream, min(60.0, args.timeout))
    if args.ready_file:
        write_signal(
            args.ready_file,
            {'ready_wall_epoch_s': time.time(), 'world': world, 'gazebo_topic': source_topic},
        )
    deadline = time.monotonic() + args.timeout
    try:
        while time.monotonic() < deadline:
            _check_stream_alive(factors_stream, 'Gazebo RTF')
            _check_stream_alive(rates_stream, 'Gazebo camera source rate')
            state = read_window_state(args.window_file)
            if state == 'measuring':
                measuring_event.set()
            elif state == 'done':
                break
            time.sleep(.05)
        else:
            raise RuntimeError('timed out waiting for benchmark measurement window completion')
    finally:
        measuring_event.clear()

    factors = getattr(factors_stream, 'values', factors_stream)
    source_rates = getattr(rates_stream, 'values', rates_stream)
    seconds = getattr(args, 'seconds', None)
    min_samples = max(1, math.ceil(0.5 * math.floor(seconds))) if seconds is not None and seconds >= 2 else 1
    if len(factors) < min_samples:
        raise RuntimeError(f'missing Gazebo RTF samples (got {len(factors)}, need {min_samples})')
    if len(source_rates) < min_samples:
        raise RuntimeError(f'missing Gazebo camera source rate samples (got {len(source_rates)}, need {min_samples})')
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
    parser.add_argument('--seconds', type=float)
    parser.add_argument('--timeout', type=float, default=480.0)
    args = parser.parse_args()
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error('timeout must be finite and positive')
    if args.seconds is not None and (not math.isfinite(args.seconds) or args.seconds <= 0):
        parser.error('seconds must be finite and positive')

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
