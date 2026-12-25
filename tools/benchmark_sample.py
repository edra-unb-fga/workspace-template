#!/usr/bin/env python3
"""Collect flight, camera and cgroup v2 evidence inside the core container during a bounded hover."""

import argparse
import json
import math
import time
from bisect import bisect_left
from collections import defaultdict, deque
from contextlib import ExitStack
from itertools import pairwise
from pathlib import Path


def distribution(values):
    values = sorted(x for x in values if math.isfinite(x))
    if not values:
        return {'count': 0, 'p10': None, 'median': None, 'p95': None, 'max': None}

    def quantile(q):
        index = (len(values) - 1) * q
        lo = int(index)
        hi = min(lo + 1, len(values) - 1)
        return values[lo] + (values[hi] - values[lo]) * (index - lo)

    return {
        'count': len(values),
        'p10': quantile(0.1),
        'median': quantile(0.5),
        'p95': quantile(0.95),
        'max': values[-1],
    }


def estimate_wall_time_for_sim_stamp(clock_history, stamp_s):
    """Interpolate /clock receipt times, assuming 1x before the oldest observation."""
    if not clock_history:
        return None
    i = bisect_left(clock_history, stamp_s, key=lambda pair: pair[0])
    if i == len(clock_history):
        return clock_history[-1][1]
    sim, wall = clock_history[i]
    if i == 0 or sim == stamp_s:
        return wall - (sim - stamp_s)
    prev_sim, prev_wall = clock_history[i - 1]
    return prev_wall + (stamp_s - prev_sim) * (wall - prev_wall) / (sim - prev_sim)


class CommandAckTracker:
    def __init__(self):
        self.pending = defaultdict(deque)
        self.pairs = []

    def sent(self, cmd_id, now_wall):
        self.pending[cmd_id].append(now_wall)

    def ack(self, cmd_id, result, now_wall):
        queue = self.pending[cmd_id]
        while queue and now_wall - queue[0] > 10:
            queue.popleft()
        if queue:
            self.pairs.append(
                {'command': int(cmd_id), 'result': int(result), 'latency_wall_s': max(0.0, now_wall - queue.popleft())}
            )


class Sample:
    """Keep telemetry handling independent of ROS initialization for offline tests."""

    def __init__(self, freshness_threshold_s):
        self.freshness_threshold_s = freshness_threshold_s
        self.flight = None
        self.flight_at = self.z_at = 0
        self.z = math.nan
        self.ground_z = None
        self.first_armed_epoch_s = None
        self.clock_history = []
        self.commands = CommandAckTracker()
        self.images = []
        self.arrivals = []
        self.ages = []
        self.dimensions = set()
        self.wall_latencies = []
        self.max_seen_stamp = None
        self.duplicate_stamps = self.out_of_order_stamps = 0
        self.invalid_payload_frames = self.fresh_frames = 0
        self.measuring = False

    def state(self, msg):
        self.flight = msg
        self.flight_at = time.monotonic()
        self.note_ground()
        if msg.armed and self.first_armed_epoch_s is None:
            self.first_armed_epoch_s = time.time()

    def height(self, msg):
        self.z, self.z_at = msg.pose.pose.position.z, time.monotonic()
        self.note_ground()

    def note_ground(self):
        down = self.flight is not None and self.flight.ground != self.flight.GROUND_UNKNOWN
        if down and self.fresh() and math.isfinite(self.z):
            self.ground_z = self.z

    def fresh(self):
        now = time.monotonic()
        return self.flight is not None and now - self.flight_at < 3 and now - self.z_at < 3

    def ready_to_fly(self):
        return (
            self.fresh()
            and self.flight.phase == self.flight.PHASE_IDLE
            and self.flight.ground == self.flight.GROUND_CAN_BE_PREPARED
            and self.ground_z is not None
        )

    def hovering(self):
        return (
            self.fresh()
            and self.flight.armed
            and self.flight.ground == self.flight.GROUND_UNKNOWN
            and self.ground_z is not None
            and abs(self.z - self.ground_z - 2.0) < 0.5
            and self.flight.control == self.flight.CONTROL_ADAPTER
            and not self.flight.mission_ending
        )

    def clock(self, msg):
        sim = msg.clock.sec + msg.clock.nanosec / 1e9
        if self.clock_history and sim < self.clock_history[-1][0]:
            self.clock_history.clear()
        if not self.clock_history or sim > self.clock_history[-1][0]:
            self.clock_history.append((sim, time.monotonic()))
            if len(self.clock_history) > 8192:
                del self.clock_history[:4096]

    def image(self, msg, arrival_wall_s, now_sim_s):
        if not self.measuring:
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        self.arrivals.append(arrival_wall_s)
        self.images.append(stamp)
        self.ages.append(now_sim_s - stamp)
        self.dimensions.add((msg.width, msg.height))
        advancing = self.max_seen_stamp is None or stamp > self.max_seen_stamp
        if advancing:
            self.max_seen_stamp = stamp
        elif stamp == self.max_seen_stamp:
            self.duplicate_stamps += 1
        else:
            self.out_of_order_stamps += 1
        valid = msg.width > 0 and msg.height > 0 and msg.step > 0 and len(msg.data) == msg.step * msg.height
        if not valid:
            self.invalid_payload_frames += 1
        estimated = estimate_wall_time_for_sim_stamp(self.clock_history, stamp)
        if estimated is not None:
            latency = max(0.0, arrival_wall_s - estimated)
            self.wall_latencies.append(latency)
            if advancing and valid and latency <= self.freshness_threshold_s:
                self.fresh_frames += 1

    def camera_report(self, elapsed, source_topic=None, source_rates=None, span=None):
        if span is None:
            span = self.images[-1] - self.images[0]
        report = {
            'frames': len(self.images),
            'wall_hz': len(self.images) / elapsed,
            'simulation_hz': (len(self.images) - 1) / span,
            'age_sim_s': distribution(self.ages),
            'dimensions': sorted(self.dimensions),
            'freshness_threshold_s': self.freshness_threshold_s,
            'fresh_frames': self.fresh_frames,
            'fresh_wall_hz': self.fresh_frames / elapsed,
            'fresh_fraction': self.fresh_frames / len(self.images) if self.images else 0.0,
            'duplicate_stamps': self.duplicate_stamps,
            'out_of_order_stamps': self.out_of_order_stamps,
            'invalid_payload_frames': self.invalid_payload_frames,
            'latency_wall_s': distribution(self.wall_latencies),
            'inter_frame_wall_s': distribution(b - a for a, b in pairwise(self.arrivals)),
            'inter_frame_sim_s': distribution(b - a for a, b in pairwise(self.images)),
        }
        if source_rates is not None:
            report['gazebo_wall_hz'] = distribution(source_rates)
            report['gazebo_topic'] = source_topic
        return report


def subscribe(node, sample):
    from flight_interfaces.msg import VehicleState
    from nav_msgs.msg import Odometry
    from px4_msgs.msg import VehicleCommand, VehicleCommandAck
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import Image

    from camera_tools.topics import CAMERA_IMAGE_TOPIC
    from px4_flight_adapter.topics import VEHICLE_COMMAND_ACK_TOPIC, VEHICLE_COMMAND_TOPIC

    out_qos = QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=10,
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
    )
    node.create_subscription(VehicleState, '/flight/state', sample.state, 10)
    node.create_subscription(Odometry, '/flight/odometry', sample.height, 10)
    node.create_subscription(Clock, '/clock', sample.clock, out_qos)
    node.create_subscription(
        Image,
        CAMERA_IMAGE_TOPIC,
        lambda msg: sample.image(msg, time.monotonic(), node.get_clock().now().nanoseconds / 1e9),
        qos_profile_sensor_data,
    )
    node.create_subscription(
        VehicleCommand,
        VEHICLE_COMMAND_TOPIC,
        lambda msg: sample.commands.sent(msg.command, time.monotonic()),
        out_qos,
    )
    node.create_subscription(
        VehicleCommandAck,
        VEHICLE_COMMAND_ACK_TOPIC,
        lambda msg: sample.commands.ack(msg.command, msg.result, time.monotonic()),
        out_qos,
    )


def write_signal(path, data):
    if path:
        tmp = path.with_suffix('.tmp')
        tmp.write_text(json.dumps(data, allow_nan=False))
        tmp.replace(path)


def validate_core_samples(cpu, images, elapsed):
    if not cpu or len(images) < 2 or images[-1] <= images[0] or elapsed <= 0:
        raise RuntimeError('missing actual resource or advancing camera samples')
    return images[-1] - images[0]


def validate_samples(factors, source_rates, cpu, images, elapsed):
    if not source_rates:
        raise RuntimeError('missing Gazebo camera source rate samples')
    if not factors:
        raise RuntimeError('missing actual RTF, resource or advancing camera samples')
    return validate_core_samples(cpu, images, elapsed)


def collect(args, sample, spin, sim_now, scenario):
    deadline = time.monotonic() + 150
    while not sample.ready_to_fly():
        if time.monotonic() >= deadline:
            raise RuntimeError('benchmark flight state never became ready')
        spin()
    ready = {'ready_wall_epoch_s': time.time(), 'ground_z_m': float(sample.ground_z)}
    write_signal(args.ready_file, ready)
    deadline = time.monotonic() + 150
    stable_since = None
    while time.monotonic() < deadline:
        spin()
        if sample.hovering():
            if stable_since is None:
                stable_since = time.monotonic()
            if time.monotonic() - stable_since >= 5:
                break
        else:
            stable_since = None
    else:
        raise RuntimeError('benchmark hover never became ready')
    hover_ready = time.time()
    warm_start = time.monotonic()
    while time.monotonic() - warm_start < args.warmup:
        spin()
        if not sample.hovering():
            raise RuntimeError(f'hover lost during warmup: {sample.flight}')

    cpu, memory = [], []
    cgroup = Path('/sys/fs/cgroup')

    def usage():
        return int(dict(line.split() for line in (cgroup / 'cpu.stat').read_text().splitlines())['usage_usec'])

    previous_cpu = usage()
    start = previous_at = time.monotonic()
    sim_start = sim_now()
    window = {'state': 'measuring', 'started_epoch_s': time.time()}
    write_signal(args.window_file, window)
    sample.measuring = True
    try:
        while time.monotonic() - start < args.seconds:
            spin()
            now = time.monotonic()
            if now - previous_at >= 1:
                current = usage()
                cpu.append((current - previous_cpu) / 1e6 / (now - previous_at) * 100)
                memory.append(int((cgroup / 'memory.current').read_text()) / 1024**2)
                previous_at, previous_cpu = now, current
            if not sample.hovering():
                raise RuntimeError(f'hover lost during measurement: {sample.flight}')
        elapsed = time.monotonic() - start
        sim_elapsed = sim_now() - sim_start
    finally:
        sample.measuring = False
        window.update(state='done', ended_epoch_s=time.time())
        write_signal(args.window_file, window)

    span = validate_core_samples(cpu, sample.images, elapsed)
    pairs = sample.commands.pairs
    return {
        'schema': 2,
        'scenario': scenario,
        'warmup_s': args.warmup,
        'elapsed_wall_s': elapsed,
        'elapsed_sim_s': sim_elapsed,
        'clock_rtf': sim_elapsed / elapsed,
        'cpu_percent': distribution(cpu),
        'memory_mib': distribution(memory),
        'camera': sample.camera_report(elapsed, span=span),
        'command_ack': {'pairs': pairs, 'latency_wall_s': distribution(p['latency_wall_s'] for p in pairs)},
        'timing': {
            **ready,
            'first_armed_epoch_s': sample.first_armed_epoch_s,
            'hover_ready_epoch_s': hover_ready,
            'measurement_window': window,
        },
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--warmup', type=float, default=30)
    parser.add_argument('--seconds', type=float, default=120)
    parser.add_argument('--freshness-threshold-s', type=float, default=0.25)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--ready-file', type=Path)
    parser.add_argument('--window-file', type=Path)
    args = parser.parse_args()
    if (
        not all(map(math.isfinite, (args.warmup, args.seconds, args.freshness_threshold_s)))
        or args.warmup < 0
        or args.seconds <= 0
        or args.freshness_threshold_s <= 0
    ):
        parser.error('use finite nonnegative warmup and finite positive seconds and freshness threshold')

    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.parameter import Parameter

    scenario = json.loads(Path('/run/reference/scenario.json').read_text())
    sample = Sample(args.freshness_threshold_s)
    with ExitStack() as stack:
        rclpy.init()
        stack.callback(rclpy.shutdown)
        node = rclpy.create_node('benchmark_sample', parameter_overrides=[Parameter('use_sim_time', value=True)])
        stack.callback(node.destroy_node)
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        stack.callback(executor.shutdown)
        subscribe(node, sample)
        report = collect(
            args,
            sample,
            lambda: executor.spin_once(timeout_sec=0.1),
            lambda: node.get_clock().now().nanoseconds / 1e9,
            scenario,
        )
        write_signal(args.output, report)
        print(json.dumps(report), flush=True)


if __name__ == '__main__':
    main()
