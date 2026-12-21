#!/usr/bin/env python3
"""Evaluation-only truth comparison; flight/perception never subscribe to truth."""

import argparse
import json
import math
import time
from collections import deque
from pathlib import Path

import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection3DArray

from camera_tools.topics import CAMERA_IMAGE_TOPIC


def rotation(q):
    x, y, z, w = np.asarray(q) / np.linalg.norm(q)
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def slerp(a, b, fraction):
    a, b = np.asarray(a), np.asarray(b)
    a, b = a / np.linalg.norm(a), b / np.linalg.norm(b)
    dot = float(a @ b)
    if dot < 0:
        b = -b
        dot = -dot
    if dot > 0.9995:
        q = a + fraction * (b - a)
        return q / np.linalg.norm(q)
    angle = np.arccos(np.clip(dot, -1, 1))
    return (np.sin((1 - fraction) * angle) * a + np.sin(fraction * angle) * b) / np.sin(angle)


def stamp(header):
    return header.stamp.sec * 10**9 + header.stamp.nanosec


def pose_values(pose):
    p, q = pose.position, pose.orientation
    return np.array([p.x, p.y, p.z]), np.array([q.x, q.y, q.z, q.w])


def interpolate(samples, at, max_gap_ns=50_000_000):
    before = next((sample for sample in reversed(samples) if sample[0] <= at), None)
    after = next((sample for sample in samples if sample[0] >= at), None)
    if before is None or after is None or after[0] - before[0] > max_gap_ns:
        return None
    fraction = (at - before[0]) / (after[0] - before[0]) if after[0] != before[0] else 0.0
    return before[1] + fraction * (after[1] - before[1]), slerp(before[2], after[2], fraction)


def distribution(values):
    if not values:
        return None
    a = np.asarray(values)
    return {
        'count': len(values),
        'mean': float(a.mean()),
        'rmse': float(np.sqrt((a * a).mean())),
        'median': float(np.median(a)),
        'p95': float(np.percentile(a, 95)),
        'max': float(a.max()),
    }


def evaluate_report_pass(
    report, *, min_positions=20, max_pos_p95_m=0.15, max_ori_p95_deg=15.0, min_observer_frame_ratio=0.25
) -> bool:
    """Require accurate poses and adequate observer output over the camera stream."""
    positions = report['position_error_m']
    orientations = report['orientation_error_deg']
    return (
        not report['errors']
        and report['camera_frames'] > 0
        and report['observer_frame_ratio'] >= min_observer_frame_ratio
        and positions is not None
        and positions['count'] >= min_positions
        and positions['p95'] < max_pos_p95_m
        and orientations is not None
        and orientations['p95'] < max_ori_p95_deg
    )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--seconds', type=float, default=55)
    parser.add_argument('--output', default='/artifacts/aruco-evaluation.json')
    parser.add_argument(
        '--min-observer-frame-ratio',
        type=float,
        default=0.25,
        help='Minimum observer messages per camera image, including empty messages',
    )
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error('--seconds must be finite and positive')
    if not 0 <= args.min_observer_frame_ratio <= 1:
        parser.error('--min-observer-frame-ratio must be between 0 and 1')
    data = json.loads(Path('/run/reference/scenario.json').read_text())
    if not data.get('evaluation', {}).get('ground_truth'):
        raise SystemExit('scenario must enable evaluation.ground_truth')
    if 'target_id' not in data.get('perception', {}):
        raise SystemExit('scenario must select the ArUco observer')
    target_id = str(data['perception']['target_id'])
    marker = data['marker']
    world_marker = np.asarray(data['spawn_pose_enu'][:3]) + marker['offset_enu_m']
    yaw = marker['yaw_rad']
    world_marker_rotation = rotation([0, 0, np.sin(yaw / 2), np.cos(yaw / 2)])
    rclpy.init()
    node = rclpy.create_node('aruco_evaluator')
    truth = deque(maxlen=3000)
    pending = deque(maxlen=1000)
    positions = []
    angles = []
    unmatched = 0
    frames = 0
    empty = 0
    detected = 0
    errors = []

    camera_frames = 0
    # Last reported process counters. Absence of diagnostics is distinct from zero.
    counters = {'stale_results': None, 'dropped_frames': None}

    def diagnostics(msg):
        for status in msg.status:
            if status.name == 'aruco_observer':
                for value in status.values:
                    if value.key in counters and value.value.isdecimal():
                        counters[value.key] = int(value.value)

    def camera_frame(msg):
        nonlocal camera_frames
        camera_frames += 1

    def truth_pose(msg):
        if msg.header.frame_id != data['world'] or stamp(msg.header) <= 0:
            errors.append('truth frame/timestamp invalid')
            return
        p, q = pose_values(msg.pose)
        truth.append((stamp(msg.header), p, q))

    def observations(msg):
        nonlocal frames, empty, detected
        frames += 1
        if not msg.detections:
            empty += 1
        if msg.header.frame_id != 'base_link':
            errors.append('observation body frame invalid')
            return
        matched = False
        for detection in msg.detections:
            if detection.id == target_id and detection.results:
                pending.append((stamp(msg.header), *pose_values(detection.results[0].pose.pose)))
                matched = True
        if matched:
            detected += 1

    def evaluate():
        nonlocal unmatched
        while pending and truth and pending[0][0] <= truth[-1][0]:
            at, observed_p, observed_q = pending.popleft()
            actual = interpolate(truth, at)
            if actual is None:
                unmatched += 1
                continue
            model_p, model_q = actual
            r = rotation(model_q)
            # Pinned x500_base's merged model pose puts base_link 0.24 m above
            # the root-model origin. Never use PX4 estimator position as truth.
            body_p = model_p + r @ np.array([0.0, 0.0, 0.24])
            estimated_p = body_p + r @ observed_p
            estimated_rotation = r @ rotation(observed_q)
            positions.append(float(np.linalg.norm(estimated_p - world_marker)))
            relative = world_marker_rotation.T @ estimated_rotation
            angles.append(float(np.degrees(np.arccos(np.clip((np.trace(relative) - 1) / 2, -1, 1)))))

    node.create_subscription(PoseStamped, '/evaluation/vehicle_pose', truth_pose, 10)
    node.create_subscription(Detection3DArray, '/perception/aruco/body', observations, 10)
    node.create_subscription(DiagnosticArray, '/diagnostics', diagnostics, 10)
    image_topic = data.get('camera', {}).get('image_topic', CAMERA_IMAGE_TOPIC)
    node.create_subscription(Image, image_topic, camera_frame, qos_profile_sensor_data)
    deadline = time.monotonic() + args.seconds
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            evaluate()
        report = {
            'position_error_m': distribution(positions),
            'orientation_error_deg': distribution(angles),
            'received_frames': frames,
            'empty_frames': empty,
            'camera_frames': camera_frames,
            'observer_frame_ratio': frames / camera_frames if camera_frames else 0.0,
            'detection_coverage': round(detected / frames, 4) if frames else 0.0,
            **counters,
            'unmatched_observations': unmatched + len(pending),
            'truth_samples_retained': len(truth),
            'errors': errors,
            'truth_scope': 'evaluation only; matched simulated timestamps, <=50 ms interpolation gaps',
        }
        Path(args.output).write_text(json.dumps(report, indent=2))
        print(json.dumps(report, indent=2), flush=True)
        return (
            0
            if evaluate_report_pass(
                report,
                min_observer_frame_ratio=args.min_observer_frame_ratio,
            )
            else 1
        )
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
