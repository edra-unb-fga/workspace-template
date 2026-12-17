#!/usr/bin/env python3
"""Wall-time bounded sample inside the container; cgroup v2 measures all its processes."""
import argparse
import json
import math
import re
import subprocess
import threading
import time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from flight_interfaces.msg import FlightState


def distribution(values):
    values = sorted(x for x in values if math.isfinite(x))
    if not values:
        return {'count': 0, 'p10': None, 'median': None, 'p95': None, 'max': None}
    def quantile(q):
        index = (len(values)-1)*q
        lo = int(index); hi = min(lo+1, len(values)-1)
        return values[lo] + (values[hi]-values[lo])*(index-lo)
    return {'count': len(values), 'p10': quantile(.1), 'median': quantile(.5),
            'p95': quantile(.95), 'max': values[-1]}


class Sample(Node):
    def __init__(self):
        super().__init__('benchmark_sample', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
        self.flight = None
        self.flight_at = 0
        self.ground_z = None
        self.images = []
        self.ages = []
        self.dimensions = set()
        self.measuring = False
        self.create_subscription(FlightState, '/flight/state', self.state, 10)
        self.create_subscription(Image, '/camera/image_raw', self.image, qos_profile_sensor_data)

    def state(self, msg):
        self.flight = msg
        self.flight_at = time.monotonic()
        if msg.landed and not msg.armed:
            self.ground_z = msg.position_enu_m.z

    def image(self, msg):
        if not self.measuring:
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec/1e9
        self.images.append(stamp)
        self.ages.append(self.get_clock().now().nanoseconds/1e9-stamp)
        self.dimensions.add((msg.width, msg.height))

    def hovering(self):
        return (self.flight is not None and time.monotonic()-self.flight_at < 3
                and self.flight.armed and not self.flight.landed
                and self.ground_z is not None
                and abs(self.flight.position_enu_m.z-self.ground_z-2.) < .5
                and not self.flight.fault and not self.flight.recovering)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--warmup', type=float, default=30)
    parser.add_argument('--seconds', type=float, default=120)
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    if args.warmup < 0 or args.seconds <= 0:
        parser.error('warmup must be nonnegative and seconds positive')
    scenario = json.loads(Path('/run/reference/scenario.json').read_text())
    bridge_file = Path('/tmp/reference-bridge.yaml')
    bridge_deadline = time.monotonic()+120
    while not bridge_file.is_file() and time.monotonic() < bridge_deadline:
        time.sleep(.2)
    if not bridge_file.is_file():
        raise RuntimeError('camera bridge mapping never became ready')
    rclpy.init(); node = Sample()
    stats = subprocess.Popen(['gz', 'topic', '-e', '-t', f"/world/{scenario['world']}/stats"],
                             stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
    factors = []
    source_rates = []
    def read_stats():
        for line in stats.stdout:
            match = re.search(r'real_time_factor:\s*([\d.eE+-]+)', line)
            if match and node.measuring:
                factors.append(float(match[1]))
    reader = threading.Thread(target=read_stats, daemon=True); reader.start()
    bridge = __import__('yaml').safe_load(bridge_file.read_text())
    source_topic = next(item['gz_topic_name'] for item in bridge if item['ros_topic_name']=='/camera/image_raw')
    frequency = subprocess.Popen(['gz','topic','-f','-t',source_topic], stdout=subprocess.PIPE,
                                 stderr=subprocess.DEVNULL, text=True)
    def read_frequency():
        for line in frequency.stdout:
            match = re.search(r'average rate:\s*([\d.eE+-]+)', line)
            if match and node.measuring:
                source_rates.append(float(match[1]))
    frequency_reader = threading.Thread(target=read_frequency, daemon=True); frequency_reader.start()
    cpu, memory = [], []
    cgroup = Path('/sys/fs/cgroup')
    def usage():
        return int(dict(line.split() for line in (cgroup/'cpu.stat').read_text().splitlines())['usage_usec'])
    try:
        deadline = time.monotonic()+150
        stable_since = None
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
            if node.hovering():
                if stable_since is None: stable_since = time.monotonic()
                if time.monotonic()-stable_since >= 5: break
            else:
                stable_since = None
        if stable_since is None or time.monotonic()-stable_since < 5:
            raise RuntimeError('benchmark hover never became ready')
        warm_start = time.monotonic()
        while time.monotonic()-warm_start < args.warmup:
            rclpy.spin_once(node, timeout_sec=.1)
            if not node.hovering():
                raise RuntimeError(f'hover lost during warmup: {node.flight}')
        start = previous_at = time.monotonic(); previous_cpu = usage()
        sim_start = node.get_clock().now().nanoseconds/1e9
        node.measuring = True
        while time.monotonic()-start < args.seconds:
            rclpy.spin_once(node, timeout_sec=.1)
            now = time.monotonic()
            if now-previous_at >= 1:
                current = usage()
                cpu.append((current-previous_cpu)/1e6/(now-previous_at)*100)
                memory.append(int((cgroup/'memory.current').read_text())/1024**2)
                previous_at, previous_cpu = now, current
            if not node.hovering():
                raise RuntimeError(f'hover lost during measurement: {node.flight}')
        elapsed = time.monotonic()-start
        sim_elapsed = node.get_clock().now().nanoseconds/1e9-sim_start
        node.measuring = False
        span = node.images[-1]-node.images[0] if len(node.images)>1 else 0
        report = {'schema': 1, 'scenario': scenario, 'warmup_s': args.warmup,
                  'elapsed_wall_s': elapsed, 'elapsed_sim_s': sim_elapsed,
                  'clock_rtf': sim_elapsed/elapsed, 'rtf': distribution(factors),
                  'cpu_percent': distribution(cpu), 'memory_mib': distribution(memory),
                  'camera': {'frames': len(node.images), 'wall_hz': len(node.images)/elapsed,
                             'gazebo_wall_hz': distribution(source_rates), 'gazebo_topic': source_topic,
                             'simulation_hz': (len(node.images)-1)/span if span>0 else 0,
                             'age_sim_s': distribution(node.ages), 'dimensions': sorted(node.dimensions)}}
        if not factors or not cpu or len(node.images)<2 or span<=0:
            raise RuntimeError('missing actual RTF, resource or advancing camera samples')
        Path(args.output).write_text(json.dumps(report, indent=2, allow_nan=False))
        print(json.dumps(report), flush=True)
    finally:
        stats.terminate(); stats.wait(timeout=5)
        frequency.terminate(); frequency.wait(timeout=5); frequency_reader.join(timeout=2)
        reader.join(timeout=2); node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
