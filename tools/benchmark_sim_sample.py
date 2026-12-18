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
        self.timestamps = []
        self.seen_event = threading.Event()
        self._lock = threading.Lock()

    def record(self, value, timestamp):
        with self._lock:
            self.values.append(value)
            self.timestamps.append(timestamp)

    def snapshot(self):
        with self._lock:
            return list(self.values), list(self.timestamps)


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
                        stream.record(value, time.monotonic())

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


def _extract_stream_samples(stream):
    if hasattr(stream, 'snapshot'):
        return stream.snapshot()
    return list(getattr(stream, 'values', stream)), list(getattr(stream, 'timestamps', []))


def _is_finite_number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def _filter_to_window(values, timestamps, start, end):
    if start is None or end is None or len(values) != len(timestamps):
        return values, timestamps
    kept = [
        (v, t) for v, t in zip(values, timestamps)
        if (not _is_finite_number(t)) or (start <= t <= end)
    ]
    return [v for v, _ in kept], [t for _, t in kept]


def validate_stream_coverage(label, timestamps, seconds, window_started, window_ended):
    elapsed_s = (
        window_ended - window_started
        if _is_finite_number(window_started) and _is_finite_number(window_ended)
        else None
    )
    if seconds is not None:
        if not _is_finite_number(seconds) or seconds <= 0:
            raise RuntimeError(f'invalid requested duration {seconds!r} for {label}')
        if not (_is_finite_number(window_started) and _is_finite_number(window_ended) and _is_finite_number(elapsed_s)):
            raise RuntimeError(f'missing or nonfinite {label} measurement window bounds over {seconds}s')
        tol = min(1.0, 0.1 * seconds)
        min_elapsed = max(0.0, seconds - tol)
        max_elapsed = seconds + max(5.0, 0.25 * seconds)
        if elapsed_s <= 0 or elapsed_s < min_elapsed or elapsed_s > max_elapsed:
            raise RuntimeError(
                f'{label} measurement window elapsed {elapsed_s:.2f}s outside '
                f'[{min_elapsed:.2f}s, {max_elapsed:.2f}s] for requested {seconds}s'
            )
    if not timestamps:
        if seconds is not None:
            raise RuntimeError(f'missing {label} timestamps for temporal coverage over {seconds}s')
        return {'count': 0, 'span_s': 0.0, 'max_gap_s': None, 'last_gap_s': None, 'elapsed_s': elapsed_s}
    if any(not _is_finite_number(t) for t in timestamps):
        raise RuntimeError(f'nonfinite or nonnumeric {label} timestamp(s)')
    ordered = sorted(timestamps)
    if seconds is not None:
        if ordered[0] < window_started or ordered[-1] > window_ended:
            raise RuntimeError(
                f'{label} timestamps [{ordered[0]:.2f}, {ordered[-1]:.2f}] outside '
                f'measurement window [{window_started:.2f}, {window_ended:.2f}]'
            )
    start = window_started if _is_finite_number(window_started) else ordered[0]
    end = window_ended if _is_finite_number(window_ended) else ordered[-1]
    points = [start, *ordered, end]
    gaps = [b - a for a, b in zip(points, points[1:])]
    max_gap_s = max(gaps) if gaps else 0.0
    last_gap_s = end - ordered[-1]
    span_s = ordered[-1] - ordered[0]
    if seconds is not None:
        if max_gap_s < 0 or last_gap_s < 0 or span_s < 0:
            raise RuntimeError(f'invalid negative {label} temporal coverage metric')
        if last_gap_s > max_gap_s + 1e-6 or span_s > elapsed_s + 1e-6 or max_gap_s > elapsed_s + 1e-6:
            raise RuntimeError(
                f'inconsistent {label} temporal coverage: span={span_s:.2f}s '
                f'max_gap={max_gap_s:.2f}s last_gap={last_gap_s:.2f}s elapsed={elapsed_s:.2f}s'
            )
        if seconds >= 2.0:
            max_allowed_gap = max(3.0, min(5.0, 0.25 * seconds))
            min_span = 0.7 * seconds
            if max_gap_s > max_allowed_gap:
                raise RuntimeError(
                    f'{label} stream stalled: max gap {max_gap_s:.2f}s exceeds {max_allowed_gap:.2f}s over {seconds}s'
                )
            if last_gap_s > max_allowed_gap:
                raise RuntimeError(
                    f'{label} stream stalled before window end: trailing gap {last_gap_s:.2f}s exceeds {max_allowed_gap:.2f}s'
                )
            if span_s < min_span:
                raise RuntimeError(
                    f'{label} stream covered only {span_s:.2f}s (need at least {min_span:.2f}s over {seconds}s)'
                )
    return {
        'count': len(ordered),
        'span_s': round(span_s, 4),
        'max_gap_s': round(max_gap_s, 4),
        'last_gap_s': round(last_gap_s, 4),
        'elapsed_s': round(elapsed_s, 4) if elapsed_s is not None else None,
    }


def collect_sim_metrics(args, world, source_topic, measuring_event, factors_stream, rates_stream):
    _wait_for_streams_ready(factors_stream, rates_stream, min(60.0, args.timeout))
    if args.ready_file:
        write_signal(
            args.ready_file,
            {'ready_wall_epoch_s': time.time(), 'world': world, 'gazebo_topic': source_topic},
        )
    deadline = time.monotonic() + args.timeout
    window_started = None
    window_ended = None
    try:
        while time.monotonic() < deadline:
            _check_stream_alive(factors_stream, 'Gazebo RTF')
            _check_stream_alive(rates_stream, 'Gazebo camera source rate')
            state = read_window_state(args.window_file)
            if state == 'measuring':
                if not measuring_event.is_set():
                    window_started = time.monotonic()
                    measuring_event.set()
            elif state == 'done':
                measuring_event.clear()
                window_ended = time.monotonic()
                break
            time.sleep(.05)
        else:
            raise RuntimeError('timed out waiting for benchmark measurement window completion')
    finally:
        measuring_event.clear()
        if window_started is not None and window_ended is None:
            window_ended = time.monotonic()

    factors, factor_ts = _extract_stream_samples(factors_stream)
    source_rates, rate_ts = _extract_stream_samples(rates_stream)
    factors, factor_ts = _filter_to_window(factors, factor_ts, window_started, window_ended)
    source_rates, rate_ts = _filter_to_window(source_rates, rate_ts, window_started, window_ended)
    seconds = getattr(args, 'seconds', None)
    min_samples = max(1, math.ceil(0.5 * math.floor(seconds))) if seconds is not None and seconds >= 2 else 1
    if len(factors) < min_samples:
        raise RuntimeError(f'missing Gazebo RTF samples (got {len(factors)}, need {min_samples})')
    if len(source_rates) < min_samples:
        raise RuntimeError(f'missing Gazebo camera source rate samples (got {len(source_rates)}, need {min_samples})')
    rtf_coverage = validate_stream_coverage('Gazebo RTF', factor_ts, seconds, window_started, window_ended)
    rate_coverage = validate_stream_coverage('Gazebo camera source rate', rate_ts, seconds, window_started, window_ended)
    elapsed_s = (
        round(max(0.0, window_ended - window_started), 4)
        if window_started is not None and window_ended is not None
        else None
    )
    return {
        'world': world,
        'gazebo_topic': source_topic,
        'rtf': distribution(factors),
        'gazebo_wall_hz': distribution(source_rates),
        'coverage': {
            'elapsed_s': elapsed_s,
            'rtf': rtf_coverage,
            'gazebo_wall_hz': rate_coverage,
        },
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
