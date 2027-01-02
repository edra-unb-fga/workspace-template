#!/usr/bin/env python3
"""Observe actual calibrated poses during the explicit ArUco hover mission."""

import argparse
import json
import math
import time
from collections import deque
from pathlib import Path

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from vision_msgs.msg import Detection3DArray

from camera_tools.topics import OPTICAL_FRAME
from node_tools.qos import OBSERVATIONS
from scenario import aruco_node


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--seconds', type=float, default=40)
    parser.add_argument('--output', default='/artifacts/aruco-observations.json')
    args = parser.parse_args()
    scenario = json.loads(Path('/run/reference/scenario.json').read_text())
    aruco = aruco_node(scenario)
    if aruco is None:
        raise SystemExit('scenario must select the ArUco observer')
    params = aruco['parameters']
    dictionary = params.get('dictionary', 'DICT_4X4_50')
    target_class = f'{dictionary}:{params["target_id"]}'
    more_ids = params.get('target_ids', [])
    wanted = {target_class, *(f'{dictionary}:{marker_id}' for marker_id in more_ids)}
    expected_optical_frame = (
        scenario['vehicle']['cameras'].get(aruco.get('camera', 'camera'), {}).get('expected_frame', OPTICAL_FRAME)
    )
    rclpy.init()
    node = rclpy.create_node('aruco_probe')
    samples = {'optical': deque(maxlen=2000), 'body': deque(maxlen=2000)}
    errors, states, visible_ids = [], set(), set()

    def observe(kind, msg):
        expected = expected_optical_frame if kind == 'optical' else 'base_link'
        if msg.header.frame_id != expected:
            errors.append(f'{kind}: unexpected frame {msg.header.frame_id}')
        for detection in msg.detections:
            if not detection.results or detection.results[0].hypothesis.class_id not in wanted:
                errors.append('unexpected class or missing pose')
                continue
            pose = detection.results[0].pose.pose
            covariance = detection.results[0].pose.covariance
            xyz = [pose.position.x, pose.position.y, pose.position.z]
            q = [pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w]
            if not all(math.isfinite(x) for x in xyz + q) or abs(sum(x * x for x in q) - 1) > 1e-3:
                errors.append('invalid metric pose')
            if not all(0 < covariance[axis * 7] < math.inf for axis in range(6)):
                errors.append('missing uncertainty')
            if kind == 'optical' and xyz[2] <= 0:
                errors.append('target behind camera')
            stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            if detection.results[0].hypothesis.class_id == target_class:
                samples[kind].append({'stamp_ns': stamp, 'position_m': xyz, 'quaternion_xyzw': q})

    def diagnostics(msg):
        for status in msg.status:
            if status.name == 'aruco_observer':
                states.add(status.message)
                for value in status.values:
                    if value.key == 'visible_marker_ids':
                        visible_ids.update(int(item) for item in value.value.split(',') if item)

    node.create_subscription(
        Detection3DArray, '/perception/aruco/optical', lambda msg: observe('optical', msg), OBSERVATIONS
    )
    node.create_subscription(Detection3DArray, '/perception/aruco/body', lambda msg: observe('body', msg), OBSERVATIONS)
    node.create_subscription(DiagnosticArray, '/diagnostics', diagnostics, OBSERVATIONS)
    deadline = time.monotonic() + args.seconds
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        matched = len({s['stamp_ns'] for s in samples['optical']} & {s['stamp_ns'] for s in samples['body']})
        report = {
            'matched_observations': matched,
            'states': sorted(states),
            'visible_marker_ids': sorted(visible_ids),
            'errors': errors,
            'samples': {key: list(value) for key, value in samples.items()},
        }
        Path(args.output).write_text(json.dumps(report, indent=2))
        print(f'ArUco paired poses={matched}, states={sorted(states)}, errors={errors}', flush=True)
        return 0 if matched >= 10 and 'observed' in states and not errors else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
