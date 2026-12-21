#!/usr/bin/env python3
"""Compare rclpy serialized reception with Image conversion; not a camera validity gate."""

import argparse
import json
import math
import resource
import time
from pathlib import Path

import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from camera_tools.topics import CAMERA_IMAGE_TOPIC


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--raw', action='store_true', help='receive serialized CDR bytes')
    parser.add_argument('--warmup', type=float, default=10)
    parser.add_argument('--seconds', type=float, default=60)
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    if not all(math.isfinite(x) for x in (args.warmup, args.seconds)) or args.warmup < 0 or args.seconds <= 0:
        parser.error('warmup must be nonnegative and seconds positive')
    rclpy.init()
    node = rclpy.create_node(
        'camera_trace_raw' if args.raw else 'camera_trace_decoded',
        parameter_overrides=[Parameter('use_sim_time', value=True)],
    )
    count = payload = 0
    measuring = False
    stamps = []
    dimensions = set()

    def receive(msg):
        nonlocal count, payload
        if not measuring:
            return
        count += 1
        if args.raw:
            payload += len(msg)
        else:
            payload += len(msg.data)
            stamps.append(msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9)
            dimensions.add((msg.width, msg.height))

    node.create_subscription(Image, CAMERA_IMAGE_TOPIC, receive, qos_profile_sensor_data, raw=args.raw)
    try:
        deadline = time.monotonic() + args.warmup
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        started = time.monotonic()
        sim_start = node.get_clock().now().nanoseconds / 1e9
        cpu_start = resource.getrusage(resource.RUSAGE_SELF)
        measuring = True
        while time.monotonic() - started < args.seconds:
            rclpy.spin_once(node, timeout_sec=0.1)
        elapsed = time.monotonic() - started
        cpu_end = resource.getrusage(resource.RUSAGE_SELF)
        report = {
            'mode': 'serialized_cdr' if args.raw else 'decoded_image',
            'warmup_s': args.warmup,
            'elapsed_wall_s': elapsed,
            'elapsed_sim_s': node.get_clock().now().nanoseconds / 1e9 - sim_start,
            'frames': count,
            'wall_hz': count / elapsed,
            'payload_mib_per_s': payload / elapsed / 1024**2,
            'payload_scope': 'serialized CDR bytes' if args.raw else 'Image.data bytes',
            'process_cpu_percent': 100
            * ((cpu_end.ru_utime + cpu_end.ru_stime) - (cpu_start.ru_utime + cpu_start.ru_stime))
            / elapsed,
            'dimensions': sorted(dimensions),
            'advancing_image_stamps': len(stamps) > 1 and stamps[-1] > stamps[0] if not args.raw else None,
            'scope': 'subscriber reception diagnostic; raw mode does not validate image content or calibration',
        }
        Path(args.output).write_text(json.dumps(report, indent=2))
        print(json.dumps(report, indent=2), flush=True)
        return (
            0 if count >= 10 and report['elapsed_sim_s'] > 0 and (args.raw or report['advancing_image_stamps']) else 1
        )
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
