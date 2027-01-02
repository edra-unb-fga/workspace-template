#!/usr/bin/env python3
"""Evaluation-only truth comparison; flight/perception never subscribe to truth."""

import argparse
import itertools
import json
import math
import time
from collections import deque
from pathlib import Path

import cv2
import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from flight_interfaces.msg import VehicleState
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import CameraInfo, Image
from vision_msgs.msg import Detection3DArray

from camera_tools.probe import CALIBRATION_READY_TIMEOUT_S, wait_for_topic_publishers
from camera_tools.topics import CAMERA_IMAGE_TOPIC, CAMERA_INFO_TOPIC, OPTICAL_FRAME
from node_tools.qos import CAMERA_IMAGE_EVAL_QOS, CAMERA_INFO_QOS, FLIGHT, OBSERVATIONS
from scenario import aruco_node

DEFAULT_MIN_POSITIONS = 20
DEFAULT_MAX_POS_P95_M = 0.15
DEFAULT_MAX_ORI_P95_DEG = 15.0
DEFAULT_MIN_OBSERVER_FRAME_RATIO = 0.25
DEFAULT_MIN_TRUTH_COVERAGE = 0.8
DEFAULT_MIN_ELIGIBLE_FRAMES = 20
# Per camera mount; the measurements behind both values are in docs/camera.md.
DEFAULT_MIN_VISIBLE_RECALL = 0.95  # downward, and any mount that is not forward-looking
FRONT_MIN_VISIBLE_RECALL = 0.95  # looking along body +X
DEFAULT_MIN_CAMERA_FRAMES = 20
DEFAULT_MIN_OBSERVER_FRAMES = 20
DEFAULT_MAX_FALSE_POSITIVE_FRAMES = 0

CAMERA_INFO_MAX_DELTA_NS = 50_000_000
TRUTH_MAX_GAP_NS = 50_000_000
FRAME_MATCH_TOLERANCE_NS = 1_000_000
FLIGHT_STATE_MAX_GAP_NS = 1_000_000_000
FLIGHT_STATE_EDGE_GAP_NS = 500_000_000
OFF_GROUND_M = 0.05
DRAIN_DIAGNOSTICS_S = 0.35
# The same defaults as the observer, for a run record that leaves them out.
DEFAULT_DICTIONARY = 'DICT_4X4_50'
# 95 % of the errors in three directions lie within this squared distance, counted in reported deviations.
CHI2_95 = 7.815
DISTANCE_BINS_M = (0, 2, 4, 6, math.inf)
ANGLE_BINS_DEG = (0, 15, 40, 60, 90)


def arena_target(arena, perception):
    """The one object of the arena that carries the detector's marker."""
    if 'objects' not in arena:
        arena = json.loads(Path('/run/reference/evaluation/arena.json').read_text())
    wanted = perception['dictionary'], perception['target_id']
    found = [
        item
        for item in arena['objects']
        if 'marker' in item and (item['marker']['dictionary'], item['marker']['id']) == wanted
    ]
    if len(found) != 1:
        raise SystemExit(f'evaluation needs one object with marker {wanted[1]}; arena {arena["name"]} has {len(found)}')
    half_yaw = found[0]['yaw_rad'] / 2.0
    pose = {
        'translation': [*found[0]['position_enu_m'], found[0]['height_m'] + (0.001 if 'pad_size_m' in found[0] else 0)],
        'rotation_xyzw': [0.0, 0.0, math.sin(half_yaw), math.cos(half_yaw)],
    }
    return {'size_m': found[0]['marker']['size_m'], 'world_pose_enu': pose}


def rotation(q):
    arr = np.asarray(q, dtype=np.float64)
    norm = float(np.linalg.norm(arr))
    if not np.isfinite(norm) or norm <= 0.0:
        raise ValueError('invalid quaternion')
    x, y, z, w = arr / norm
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def slerp(a, b, fraction):
    a, b = np.asarray(a, dtype=np.float64), np.asarray(b, dtype=np.float64)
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
    return np.array([p.x, p.y, p.z], dtype=np.float64), np.array([q.x, q.y, q.z, q.w], dtype=np.float64)


def interpolate(samples, at, max_gap_ns=TRUTH_MAX_GAP_NS):
    before = next((sample for sample in reversed(samples) if sample[0] <= at), None)
    after = next((sample for sample in samples if sample[0] >= at), None)
    if before is None or after is None or after[0] - before[0] > max_gap_ns:
        return None
    fraction = (at - before[0]) / (after[0] - before[0]) if after[0] != before[0] else 0.0
    return before[1] + fraction * (after[1] - before[1]), slerp(before[2], after[2], fraction)


def distribution(values):
    if not values:
        return None
    a = np.asarray(values, dtype=np.float64)
    return {
        'count': len(values),
        'mean': float(a.mean()),
        'rmse': float(np.sqrt((a * a).mean())),
        'median': float(np.median(a)),
        'p95': float(np.percentile(a, 95)),
        'max': float(a.max()),
    }


def within_reported(error, covariance):
    """Return whether the reported 95 % region holds the error, or None without a usable uncertainty."""
    if not np.isfinite(covariance).all() or np.linalg.eigvalsh(covariance)[0] <= 0.0:
        return None
    return bool(error @ np.linalg.solve(covariance, error) <= CHI2_95)


def in_body(position, orientation, body_position, body_rotation):
    """Express a world position and rotation matrix in the frame of the vehicle's body."""
    return body_rotation.T @ (position - body_position), body_rotation.T @ orientation


def compare_with_truth(actual, observed_position, observed_rotation, covariance, camera_offset):
    """Return the sample for reported_uncertainty(), all in the body frame like the covariance."""
    position, orientation = actual
    to_camera = camera_offset - position
    distance = float(np.linalg.norm(to_camera))
    cosine = np.clip(orientation[:, 2] @ to_camera / distance, -1.0, 1.0)
    turn = cv2.Rodrigues(orientation @ observed_rotation.T)[0].reshape(3)
    return (
        distance,
        float(np.degrees(np.arccos(cosine))),
        within_reported(position - observed_position, covariance[:3, :3]),
        within_reported(turn, covariance[3:, 3:]),
    )


def reported_uncertainty(samples):
    """Fraction of true errors inside the reported 95 % region, overall and per distance and angle.

    A sample is (distance_m, angle_deg, position_within, orientation_within). A good detector
    gets about 0.95. Less means that it claims to know more than it does.
    """
    groups = {'all': samples}
    for column, name, unit, bins in ((0, 'distance', 'm', DISTANCE_BINS_M), (1, 'angle', 'deg', ANGLE_BINS_DEG)):
        for low, high in itertools.pairwise(bins):
            groups[f'{name} {low}-{high} {unit}'] = [item for item in samples if low <= item[column] < high]
    summary = {}
    for name, members in groups.items():
        entry = {'count': len(members)}
        for column, key in ((2, 'position'), (3, 'orientation')):
            judged = [item[column] for item in members if item[column] is not None]
            entry[f'{key}_unknown'] = len(members) - len(judged)
            entry[f'{key}_within_95'] = round(sum(judged) / len(judged), 4) if judged else None
        if members or name == 'all':
            summary[name] = entry
    return summary


def _finite_number(value):
    return not isinstance(value, bool) and isinstance(value, (int, float)) and math.isfinite(value)


def _nonneg_int(value):
    return not isinstance(value, bool) and isinstance(value, int) and value >= 0


def is_valid_camera_info(width, height, k, d=()):
    """Validate pinhole intrinsics and image dimensions without ROS types."""
    if (
        isinstance(width, bool)
        or isinstance(height, bool)
        or not isinstance(width, int)
        or not isinstance(height, int)
        or width <= 0
        or height <= 0
    ):
        return False
    try:
        k_vals = [float(x) for x in k]
        d_vals = [float(x) for x in d]
    except (TypeError, ValueError):
        return False
    return (
        len(k_vals) == 9
        and all(math.isfinite(x) for x in (*k_vals, *d_vals))
        and k_vals[0] > 0.0
        and k_vals[4] > 0.0
        and 0.0 <= k_vals[2] <= width
        and 0.0 <= k_vals[5] <= height
        and k_vals[6] == 0.0
        and k_vals[7] == 0.0
        and k_vals[8] == 1.0
    )


def marker_world_corners(world_marker, world_marker_rotation, size_m):
    """Return the 4 coded-square corners in world ENU frame in cyclic order."""
    half = float(size_m) / 2.0
    local = np.array(
        [[-half, half, 0.0], [half, half, 0.0], [half, -half, 0.0], [-half, -half, 0.0]],
        dtype=np.float64,
    )
    origin = np.asarray(world_marker, dtype=np.float64).reshape(3)
    rot = np.asarray(world_marker_rotation, dtype=np.float64).reshape(3, 3)
    return origin + (rot @ local.T).T


def is_airborne_at(
    flight_states,
    at_ns,
    *,
    max_gap_ns=FLIGHT_STATE_MAX_GAP_NS,
    max_edge_gap_ns=FLIGHT_STATE_EDGE_GAP_NS,
):
    """Return True iff timestamped /flight/state samples verify armed and not landed at at_ns."""
    before = next((sample for sample in reversed(flight_states) if sample[0] <= at_ns), None)
    after = next((sample for sample in flight_states if sample[0] >= at_ns), None)
    if before is not None and after is not None:
        if after[0] - before[0] > max_gap_ns:
            return False
        return bool(before[1] and not before[2] and after[1] and not after[2])
    if before is not None and at_ns - before[0] <= max_edge_gap_ns:
        return bool(before[1] and not before[2])
    if after is not None and after[0] - at_ns <= max_edge_gap_ns:
        return bool(after[1] and not after[2])
    return False


def evaluate_marker_visibility(
    model_p,
    model_q,
    extrinsics,
    camera_info,
    world_marker,
    world_marker_rotation,
    marker_size_m,
    *,
    airborne,
    body_height_m,
    min_depth_m=0.4,
    max_incidence_deg=60.0,
    min_edge_px=24.0,
    min_margin_px=12.0,
    min_margin_ratio=0.04,
):
    """Determine whether the known square marker is cleanly visible in a camera frame."""
    if not airborne:
        return False, 'not_airborne'
    if not isinstance(camera_info, dict) or not is_valid_camera_info(
        camera_info.get('width'),
        camera_info.get('height'),
        camera_info.get('k', ()),
        camera_info.get('d', ()),
    ):
        return False, 'invalid_camera_info'
    if not _finite_number(marker_size_m) or marker_size_m <= 0.0:
        return False, 'invalid_marker_size'
    if not isinstance(extrinsics, dict):
        return False, 'invalid_extrinsics'
    try:
        r_wb = rotation(model_q)
        t_bo = np.asarray(extrinsics['translation'], dtype=np.float64).reshape(3)
        r_bo = rotation(extrinsics['rotation_xyzw'])
        model_pos = np.asarray(model_p, dtype=np.float64).reshape(3)
        marker_pos = np.asarray(world_marker, dtype=np.float64).reshape(3)
        marker_rot = np.asarray(world_marker_rotation, dtype=np.float64).reshape(3, 3)
    except (KeyError, TypeError, ValueError):
        return False, 'invalid_geometry'
    if not (
        np.isfinite(model_pos).all()
        and np.isfinite(t_bo).all()
        and np.isfinite(marker_pos).all()
        and np.isfinite(marker_rot).all()
    ):
        return False, 'invalid_geometry'

    # Gazebo gives the pose of the model's origin, which is where the vehicle stands.
    # The run record has base_link -> camera_optical_frame (p_body = t_bo + R_bo @ p_opt).
    body_p = model_pos + r_wb @ np.array([0.0, 0.0, body_height_m], dtype=np.float64)
    cam_p_w = body_p + r_wb @ t_bo
    r_wo = r_wb @ r_bo

    corners_w = marker_world_corners(marker_pos, marker_rot, marker_size_m)
    corners_o = (r_wo.T @ (corners_w - cam_p_w).T).T
    if np.any(corners_o[:, 2] <= 0.0):
        return False, 'behind_camera'
    if np.any(corners_o[:, 2] < min_depth_m):
        return False, 'too_close'

    marker_normal_w = marker_rot @ np.array([0.0, 0.0, 1.0], dtype=np.float64)
    to_cam = cam_p_w - marker_pos
    dist = float(np.linalg.norm(to_cam))
    if dist <= 1e-9:
        return False, 'too_close'
    cos_incidence = float(marker_normal_w @ (to_cam / dist))
    incidence_deg = float(np.degrees(np.arccos(np.clip(cos_incidence, -1.0, 1.0))))
    if incidence_deg > max_incidence_deg:
        return False, 'steep_incidence'

    k_mat = np.asarray(camera_info['k'], dtype=np.float64).reshape(3, 3)
    d = np.asarray(camera_info.get('d', ()), dtype=np.float64)
    fisheye = camera_info.get('distortion_model') == 'equidistant'
    if len(d) not in ((4,) if fisheye else (0, 4, 5, 8, 12, 14)):
        return False, 'invalid_camera_info'
    # Where the lens of this camera puts the corners in the picture, as the detector reads them.
    if fisheye:
        uv = cv2.fisheye.distortPoints((corners_o[:, :2] / corners_o[:, 2:3]).reshape(-1, 1, 2), k_mat, d)
    else:
        uv = cv2.projectPoints(corners_o, np.zeros(3), np.zeros(3), k_mat, d)[0]
    uv = uv.reshape(-1, 2)
    if not np.isfinite(uv).all():
        return False, 'nonfinite_projection'

    width = float(camera_info['width'])
    height = float(camera_info['height'])
    margin = max(float(min_margin_px), float(min_margin_ratio) * min(width, height))
    if (
        np.any(uv[:, 0] < margin)
        or np.any(uv[:, 0] > width - margin)
        or np.any(uv[:, 1] < margin)
        or np.any(uv[:, 1] > height - margin)
    ):
        return False, 'out_of_margin'

    edges = [float(np.linalg.norm(uv[(i + 1) % 4] - uv[i])) for i in range(4)]
    if min(edges) < min_edge_px:
        return False, 'too_small'
    return True, 'eligible'


def deduplicate_stamps(stamps):
    """Return (sorted_unique_stamps, duplicate_count) for integer nanosecond stamps."""
    seen = set()
    duplicates = 0
    for value in stamps:
        if value in seen:
            duplicates += 1
        else:
            seen.add(value)
    return sorted(seen), duplicates


def default_min_visible_recall(extrinsics):
    """Recall gate for the camera mount: the front value when the optical axis is within 60 degrees of body +X."""
    forward = bool(extrinsics) and rotation(extrinsics['rotation_xyzw'])[0, 2] > 0.5
    return FRONT_MIN_VISIBLE_RECALL if forward else DEFAULT_MIN_VISIBLE_RECALL


def match_unique_frames(eligible_stamps, observed_stamps, *, tolerance_ns=FRAME_MATCH_TOLERANCE_NS):
    """Perform 1-to-1 unique-timestamp matching within tolerance_ns (zero duplicate credit)."""
    unique_eligible, _ = deduplicate_stamps(eligible_stamps)
    unique_observed, duplicate_observed = deduplicate_stamps(observed_stamps)
    i = j = matched = 0
    while i < len(unique_eligible) and j < len(unique_observed):
        diff = unique_observed[j] - unique_eligible[i]
        if abs(diff) <= tolerance_ns:
            matched += 1
            i += 1
            j += 1
        elif diff < 0:
            j += 1
        else:
            i += 1
    eligible_count = len(unique_eligible)
    recall = matched / eligible_count if eligible_count > 0 else 0.0
    return {
        'eligible_frames': eligible_count,
        'matched_eligible_frames': matched,
        'visible_target_recall': recall,
        'duplicate_observed_stamps': duplicate_observed,
    }


def parse_decode_counts(raw: str) -> dict[int, int]:
    """Parse cumulative 'id:count,...' observer diagnostics strictly."""
    text = raw.strip()
    if not text:
        return {}
    counts: dict[int, int] = {}
    for entry in text.split(','):
        if entry.count(':') != 1:
            raise ValueError(f'invalid decoded_marker_counts entry: {entry!r}')
        raw_id, raw_count = (part.strip() for part in entry.split(':', 1))
        if not raw_id.isdecimal() or not raw_count.isdecimal() or len(raw_id) > 10 or len(raw_count) > 10:
            raise ValueError(f'invalid decoded_marker_counts values: {entry!r}')
        marker_id = int(raw_id)
        count = int(raw_count)
        if marker_id in counts:
            raise ValueError(f'duplicate marker id in decoded_marker_counts: {marker_id}')
        counts[marker_id] = count
    return counts


def accumulate_decode_counts(
    prev: dict[int, int], current: dict[int, int], cumulative: dict[int, int]
) -> dict[int, int]:
    """Accumulate per-marker decode counters across observer publications and restarts."""
    restarted = any(marker_id not in current or current[marker_id] < count for marker_id, count in prev.items())
    if restarted:
        for marker_id, count in current.items():
            cumulative[marker_id] = cumulative.get(marker_id, 0) + count
    else:
        for marker_id, count in current.items():
            delta = count - prev.get(marker_id, 0)
            if delta > 0:
                cumulative[marker_id] = cumulative.get(marker_id, 0) + delta
    return dict(current)


def evaluate_report_pass(
    report,
    *,
    min_positions=DEFAULT_MIN_POSITIONS,
    max_pos_p95_m=DEFAULT_MAX_POS_P95_M,
    max_ori_p95_deg=DEFAULT_MAX_ORI_P95_DEG,
    min_observer_frame_ratio=DEFAULT_MIN_OBSERVER_FRAME_RATIO,
    min_truth_coverage=DEFAULT_MIN_TRUTH_COVERAGE,
    min_eligible_frames=DEFAULT_MIN_ELIGIBLE_FRAMES,
    min_visible_recall=DEFAULT_MIN_VISIBLE_RECALL,
    min_camera_frames=DEFAULT_MIN_CAMERA_FRAMES,
    min_observer_frames=DEFAULT_MIN_OBSERVER_FRAMES,
    max_false_positive_frames=DEFAULT_MAX_FALSE_POSITIVE_FRAMES,
) -> bool:
    """Apply explicit positive-control recall/accuracy or negative-control false-positive gates."""
    if not isinstance(report, dict) or report.get('errors'):
        return False
    expect_target = report.get('expect_target')
    if not isinstance(expect_target, bool):
        return False
    camera_frames = report.get('camera_frames')
    observer_frame_ratio = report.get('observer_frame_ratio')
    if not _nonneg_int(camera_frames) or not _finite_number(observer_frame_ratio):
        return False

    if expect_target:
        truth_coverage = report.get('truth_coverage')
        eligible_frames = report.get('eligible_frames')
        visible_target_recall = report.get('visible_target_recall')
        positions = report.get('position_error_m')
        orientations = report.get('orientation_error_deg')
        return (
            camera_frames > 0
            and _finite_number(truth_coverage)
            and truth_coverage >= min_truth_coverage
            and observer_frame_ratio >= min_observer_frame_ratio
            and _nonneg_int(eligible_frames)
            and eligible_frames >= min_eligible_frames
            and _finite_number(visible_target_recall)
            and visible_target_recall >= min_visible_recall
            and isinstance(positions, dict)
            and _nonneg_int(positions.get('count'))
            and positions['count'] >= min_positions
            and _finite_number(positions.get('p95'))
            and positions['p95'] < max_pos_p95_m
            and isinstance(orientations, dict)
            and _finite_number(orientations.get('p95'))
            and orientations['p95'] < max_ori_p95_deg
        )

    received_frames = report.get('received_frames')
    aligned_observer_frames = report.get('aligned_observer_frames')
    target_detection_frames = report.get('target_detection_frames')
    raw_target_decode_frames = report.get('raw_target_decode_frames')
    decode_counts = report.get('decoded_marker_counts')
    observed_ids = report.get('observed_visible_marker_ids')
    expected_distractors = report.get('expected_distractor_ids', [])
    target_id = report.get('target_id')
    if (
        report.get('diagnostics_decode_counts_seen') is not True
        or not isinstance(decode_counts, dict)
        or not all(isinstance(key, str) and key.isdecimal() and _nonneg_int(val) for key, val in decode_counts.items())
        or not _nonneg_int(raw_target_decode_frames)
        or not isinstance(observed_ids, list)
        or not all(_nonneg_int(item) for item in observed_ids)
        or not isinstance(expected_distractors, list)
        or not all(_nonneg_int(item) for item in expected_distractors)
        or not _nonneg_int(target_id)
    ):
        return False
    if expected_distractors and not all(
        decode_counts.get(str(distractor), 0) > 0 and distractor in observed_ids for distractor in expected_distractors
    ):
        return False
    if max_false_positive_frames == 0 and target_id in observed_ids:
        return False
    return (
        camera_frames >= min_camera_frames
        and observer_frame_ratio >= min_observer_frame_ratio
        and _nonneg_int(received_frames)
        and _nonneg_int(aligned_observer_frames)
        and aligned_observer_frames >= min_observer_frames
        and _nonneg_int(target_detection_frames)
        and target_detection_frames <= max_false_positive_frames
        and raw_target_decode_frames <= max_false_positive_frames
    )


def _match_camera_info(infos, at_ns, width, height, frame_id, expected_frame):
    matching = [
        info
        for info in infos
        if abs(info[0] - at_ns) <= CAMERA_INFO_MAX_DELTA_NS
        and info[1] == width
        and info[2] == height
        and bool(frame_id)
        and info[3] == frame_id
        and (not expected_frame or info[3] == expected_frame)
    ]
    if not matching:
        return None
    return min(matching, key=lambda item: abs(item[0] - at_ns))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--seconds', type=float, default=55)
    parser.add_argument('--output', default='/artifacts/aruco-evaluation.json')
    parser.add_argument(
        '--min-observer-frame-ratio',
        type=float,
        default=DEFAULT_MIN_OBSERVER_FRAME_RATIO,
        help='Minimum observer messages per camera image, including empty messages',
    )
    parser.add_argument(
        '--min-truth-coverage',
        type=float,
        default=DEFAULT_MIN_TRUTH_COVERAGE,
        help='Minimum fraction of camera frames matched to interpolated ground truth',
    )
    parser.add_argument(
        '--min-eligible-frames',
        type=int,
        default=DEFAULT_MIN_ELIGIBLE_FRAMES,
        help='Minimum visible eligible camera frames required in positive-control mode',
    )
    parser.add_argument(
        '--min-visible-recall',
        type=float,
        default=None,
        help='Minimum unique-frame recall over eligible visible camera frames (default depends on the camera mount)',
    )
    parser.add_argument('--min-positions', type=int, default=DEFAULT_MIN_POSITIONS)
    parser.add_argument('--max-pos-p95-m', type=float, default=DEFAULT_MAX_POS_P95_M)
    parser.add_argument('--max-ori-p95-deg', type=float, default=DEFAULT_MAX_ORI_P95_DEG)
    parser.add_argument('--min-camera-frames', type=int, default=DEFAULT_MIN_CAMERA_FRAMES)
    parser.add_argument('--min-observer-frames', type=int, default=DEFAULT_MIN_OBSERVER_FRAMES)
    parser.add_argument('--max-false-positive-frames', type=int, default=DEFAULT_MAX_FALSE_POSITIVE_FRAMES)
    args = parser.parse_args()

    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error('--seconds must be finite and positive')
    for flag, value in (
        ('--min-observer-frame-ratio', args.min_observer_frame_ratio),
        ('--min-truth-coverage', args.min_truth_coverage),
        ('--min-visible-recall', args.min_visible_recall),
    ):
        if value is not None and (not math.isfinite(value) or not 0.0 <= value <= 1.0):
            parser.error(f'{flag} must be finite and between 0 and 1')
    for flag, value in (
        ('--max-pos-p95-m', args.max_pos_p95_m),
        ('--max-ori-p95-deg', args.max_ori_p95_deg),
    ):
        if not math.isfinite(value) or value <= 0.0:
            parser.error(f'{flag} must be finite and positive')
    for flag, value in (
        ('--min-eligible-frames', args.min_eligible_frames),
        ('--min-positions', args.min_positions),
        ('--min-camera-frames', args.min_camera_frames),
        ('--min-observer-frames', args.min_observer_frames),
        ('--max-false-positive-frames', args.max_false_positive_frames),
    ):
        if value < 0:
            parser.error(f'{flag} must be non-negative')

    data = json.loads(Path('/run/reference/scenario.json').read_text())
    evaluation = data.get('evaluation', {})
    if not evaluation.get('ground_truth'):
        raise SystemExit('scenario must enable evaluation.ground_truth')
    aruco = aruco_node(data)
    if aruco is None:
        raise SystemExit('scenario must select the ArUco observer')
    aruco_params = aruco['parameters']
    expect_target = evaluation.get('expect_target', True)
    if not isinstance(expect_target, bool):
        raise SystemExit('evaluation.expect_target must be a boolean')

    target_id_int = int(aruco_params['target_id'])
    target_dict = aruco_params.get('dictionary')
    target_class = f'{target_dict or DEFAULT_DICTIONARY}:{target_id_int}'
    expected_distractor_ids = sorted(
        {
            int(item['id'])
            for item in data.get('distractors', [])
            if target_dict is None or item.get('dictionary') == target_dict
        }
    )
    marker = data.get('marker', {})
    if 'arena' in data:
        marker, expect_target = arena_target(data['arena'], aruco_params), True
    world_marker = None
    world_marker_rotation = None
    marker_size_m = None
    if expect_target:
        pose = marker.get('world_pose_enu')
        if pose is None:
            if 'offset_enu_m' not in marker:
                raise SystemExit('run record has no marker position; start the scenario with tools/demo')
            half_yaw = float(marker.get('yaw_rad', 0.0)) / 2.0
            pose = {
                'translation': np.add(data['spawn_pose_enu'][:3], marker['offset_enu_m']),
                'rotation_xyzw': [0.0, 0.0, math.sin(half_yaw), math.cos(half_yaw)],
            }
        world_marker = np.asarray(pose['translation'], dtype=np.float64)
        world_marker_rotation = rotation(pose['rotation_xyzw'])
        marker_size_m = float(marker.get('size_m', aruco_params.get('marker_size_m', 0.5)))

    camera_cfg = data['vehicle']['cameras'].get(aruco.get('camera', 'camera'), {})
    body_height_m = data['vehicle']['shape']['body_height_m']
    extrinsics = camera_cfg.get('extrinsics')
    camera_offset = np.asarray((extrinsics or {}).get('translation', [0.0] * 3), dtype=np.float64)
    min_visible_recall = args.min_visible_recall
    if min_visible_recall is None:
        min_visible_recall = default_min_visible_recall(extrinsics)
    expected_frame = camera_cfg.get('expected_frame', OPTICAL_FRAME) if 'expected_frame' in camera_cfg else None

    rclpy.init()
    node = rclpy.create_node('aruco_evaluator')
    truth = deque(maxlen=6000)
    flight_states = deque(maxlen=2000)
    camera_infos = deque(maxlen=1024)
    pending_images = deque()
    pending_poses = deque(maxlen=2000)
    seen_camera_stamps = set()
    seen_observer_stamps = set()
    seen_target_stamps = set()
    seen_pose_stamps = set()
    eligible_stamps = []
    ineligible_reasons = {}
    ground_z = None  # of the simulated drone when it last stood on the ground, disarmed
    positions = []
    angles = []
    uncertainty_samples = []
    unmatched = 0
    frames = 0
    empty = 0
    detected = 0
    raw_camera_frames = 0
    unstamped_camera_frames = 0
    duplicate_camera_frames = 0
    unstamped_observer_frames = 0
    duplicate_observer_frames = 0
    truth_matched_camera_frames = 0
    unstamped_target_observations = 0
    duplicate_target_observations = 0
    duplicate_pose_observations = 0
    draining = False
    errors = []

    # Last reported process counters. Absence of diagnostics is distinct from zero.
    counters = {'stale_results': None, 'dropped_frames': None}
    observed_visible_marker_ids = set()
    prev_decode_counts: dict[int, int] | None = None
    cumulative_decode_counts: dict[int, int] = {}
    diagnostics_decode_counts_seen = False

    def diagnostics(msg):
        nonlocal diagnostics_decode_counts_seen, prev_decode_counts
        for status in msg.status:
            if status.name == 'aruco_observer':
                for value in status.values:
                    if value.key in counters and value.value.isdecimal():
                        counters[value.key] = int(value.value)
                    elif value.key == 'decoded_marker_counts':
                        try:
                            parsed = parse_decode_counts(value.value)
                        except ValueError:
                            errors.append('malformed decoded_marker_counts diagnostic')
                        else:
                            # The first snapshot includes every image since the observer started.
                            if prev_decode_counts is None:
                                prev_decode_counts = parsed
                                continue
                            diagnostics_decode_counts_seen = True
                            prev_decode_counts = accumulate_decode_counts(
                                prev_decode_counts, parsed, cumulative_decode_counts
                            )
                            for marker_id, count in cumulative_decode_counts.items():
                                if count > 0:
                                    observed_visible_marker_ids.add(marker_id)

    def camera_frame(msg):
        nonlocal raw_camera_frames, unstamped_camera_frames, duplicate_camera_frames
        if draining:
            return
        raw_camera_frames += 1
        t_img = stamp(msg.header)
        if t_img <= 0:
            unstamped_camera_frames += 1
            return
        if t_img in seen_camera_stamps:
            duplicate_camera_frames += 1
            return
        seen_camera_stamps.add(t_img)
        pending_images.append((t_img, int(msg.width), int(msg.height), msg.header.frame_id))

    def camera_info_cb(msg):
        t_info = stamp(msg.header)
        if t_info <= 0:
            return
        size, lens = (int(msg.width), int(msg.height)), (tuple(msg.k), tuple(msg.d), msg.distortion_model)
        camera_infos.append((t_info, *size, msg.header.frame_id, *lens))

    def flight_state_cb(msg):
        t_state = stamp(msg.header)
        if t_state <= 0:
            return
        nonlocal ground_z
        down = msg.ground != msg.GROUND_UNKNOWN
        if down and truth:
            ground_z = truth[-1][1][2]
        flight_states.append((t_state, bool(msg.armed), down))

    def truth_pose(msg):
        if msg.header.frame_id != data['world'] or stamp(msg.header) <= 0:
            errors.append('truth frame/timestamp invalid')
            return
        p, q = pose_values(msg.pose)
        truth.append((stamp(msg.header), p, q))

    def observations(msg):
        nonlocal frames, empty, detected, unstamped_observer_frames, duplicate_observer_frames
        nonlocal unstamped_target_observations, duplicate_target_observations, duplicate_pose_observations
        if draining:
            return
        frames += 1
        if not msg.detections:
            empty += 1
        if msg.header.frame_id != 'base_link':
            errors.append('observation body frame invalid')
            return
        t_obs = stamp(msg.header)
        if t_obs <= 0:
            unstamped_observer_frames += 1
        elif t_obs in seen_observer_stamps:
            duplicate_observer_frames += 1
        else:
            seen_observer_stamps.add(t_obs)
        pose_matches = target_matches = [
            detection
            for detection in msg.detections
            if detection.results and detection.results[0].hypothesis.class_id == target_class
        ]
        if target_matches:
            if t_obs <= 0:
                errors.append('observation timestamp invalid')
                unstamped_target_observations += 1
                duplicate_target_observations += len(target_matches) - 1
            elif t_obs in seen_target_stamps:
                duplicate_target_observations += len(target_matches)
            else:
                seen_target_stamps.add(t_obs)
                duplicate_target_observations += len(target_matches) - 1
        if pose_matches:
            detected += 1
            if t_obs <= 0:
                duplicate_pose_observations += len(pose_matches) - 1
            elif t_obs in seen_pose_stamps:
                duplicate_pose_observations += len(pose_matches)
            else:
                seen_pose_stamps.add(t_obs)
                duplicate_pose_observations += len(pose_matches) - 1
                if expect_target:
                    observed = pose_matches[0].results[0].pose
                    covariance = np.reshape(observed.covariance, (6, 6))
                    pending_poses.append((t_obs, *pose_values(observed.pose), covariance))

    def _record_ineligible(reason):
        ineligible_reasons[reason] = ineligible_reasons.get(reason, 0) + 1

    def evaluate(*, flush=False):
        nonlocal unmatched, truth_matched_camera_frames
        if expect_target:
            while pending_poses and truth and (flush or pending_poses[0][0] <= truth[-1][0]):
                at, observed_p, observed_q, covariance = pending_poses.popleft()
                actual = interpolate(truth, at)
                if actual is None:
                    unmatched += 1
                    continue
                model_p, model_q = actual
                r = rotation(model_q)
                # Gazebo gives the pose of the model's origin, which is where the vehicle stands.
                # Never use PX4 estimator position as truth.
                body_p = model_p + r @ np.array([0.0, 0.0, body_height_m])
                estimated_p = body_p + r @ observed_p
                estimated_rotation = r @ rotation(observed_q)
                positions.append(float(np.linalg.norm(estimated_p - world_marker)))
                relative = world_marker_rotation.T @ estimated_rotation
                angles.append(float(np.degrees(np.arccos(np.clip((np.trace(relative) - 1) / 2, -1, 1)))))
                actual = in_body(world_marker, world_marker_rotation, body_p, r)
                uncertainty_samples.append(
                    compare_with_truth(actual, observed_p, rotation(observed_q), covariance, camera_offset)
                )
            if flush and pending_poses:
                unmatched += len(pending_poses)
                pending_poses.clear()

        while pending_images:
            t_img, img_w, img_h, img_frame = pending_images[0]
            if not flush:
                if not truth or truth[-1][0] < t_img:
                    break
                if expect_target:
                    has_state = bool(flight_states and flight_states[-1][0] >= t_img)
                    state_timed_out = truth[-1][0] - t_img > FLIGHT_STATE_MAX_GAP_NS
                    if not (has_state or state_timed_out):
                        break
                    has_info = _match_camera_info(camera_infos, t_img, img_w, img_h, img_frame, expected_frame)
                    info_passed = bool(camera_infos and camera_infos[-1][0] >= t_img + CAMERA_INFO_MAX_DELTA_NS)
                    info_timed_out = truth[-1][0] - t_img > 200_000_000
                    if has_info is None and not (info_passed or info_timed_out):
                        break
            pending_images.popleft()
            actual = interpolate(truth, t_img) if truth else None
            if actual is not None:
                truth_matched_camera_frames += 1
            if not expect_target:
                continue
            if actual is None:
                _record_ineligible('unmatched_truth')
                continue
            info_match = _match_camera_info(camera_infos, t_img, img_w, img_h, img_frame, expected_frame)
            if info_match is None:
                _record_ineligible('unmatched_camera_info')
                continue
            info_dict = {
                'width': info_match[1],
                'height': info_match[2],
                'k': info_match[4],
                'd': info_match[5],
                'distortion_model': info_match[6],
            }
            airborne = is_airborne_at(flight_states, t_img)
            # An armed drone says nothing about the ground, so before the liftoff and after the touchdown look at truth.
            if ground_z is not None and actual[0][2] - ground_z < OFF_GROUND_M:
                airborne = False
            eligible, reason = evaluate_marker_visibility(
                actual[0],
                actual[1],
                extrinsics,
                info_dict,
                world_marker,
                world_marker_rotation,
                marker_size_m,
                airborne=airborne,
                body_height_m=body_height_m,
            )
            if eligible:
                eligible_stamps.append(t_img)
            else:
                _record_ineligible(reason)

    image_topic = camera_cfg.get('image_topic', CAMERA_IMAGE_TOPIC)
    info_topic = camera_cfg.get('info_topic', CAMERA_INFO_TOPIC)
    try:
        # BEST_AVAILABLE resolves at subscription time, so wait (bounded) for CameraInfo discovery before creating
        # any subscriptions. Subscribe either way so a missing camera still fails through the normal report path.
        wait_for_topic_publishers(node, [info_topic], CALIBRATION_READY_TIMEOUT_S)
        if not rclpy.ok():
            return 1
        node.create_subscription(PoseStamped, '/evaluation/vehicle_pose', truth_pose, OBSERVATIONS)
        node.create_subscription(VehicleState, '/flight/state', flight_state_cb, FLIGHT)
        node.create_subscription(Detection3DArray, '/perception/aruco/body', observations, OBSERVATIONS)
        node.create_subscription(DiagnosticArray, '/diagnostics', diagnostics, OBSERVATIONS)
        node.create_subscription(Image, image_topic, camera_frame, CAMERA_IMAGE_EVAL_QOS)
        node.create_subscription(CameraInfo, info_topic, camera_info_cb, CAMERA_INFO_QOS)
        deadline = time.monotonic() + args.seconds
        now = time.monotonic()
        while now < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            if pending_images or pending_poses:
                evaluate()
            now = time.monotonic()
        draining = True
        drain_deadline = now + DRAIN_DIAGNOSTICS_S
        while now < drain_deadline:
            rclpy.spin_once(node, timeout_sec=min(0.05, drain_deadline - now))
            if pending_images or pending_poses:
                evaluate()
            now = time.monotonic()
        evaluate(flush=True)
        observer_alignment = match_unique_frames(seen_camera_stamps, seen_observer_stamps)
        valid_camera_frames = len(seen_camera_stamps)
        valid_observer_frames = len(seen_observer_stamps)
        aligned_observer_frames = observer_alignment['matched_eligible_frames']
        match_summary = (
            match_unique_frames(eligible_stamps, seen_pose_stamps)
            if expect_target
            else {
                'eligible_frames': 0,
                'matched_eligible_frames': 0,
                'visible_target_recall': None,
            }
        )
        target_detection_frames = len(seen_target_stamps) + unstamped_target_observations
        if not expect_target and not diagnostics_decode_counts_seen:
            errors.append('missing decoded_marker_counts baseline or follow-up diagnostic')
        raw_target_decode_frames = cumulative_decode_counts.get(target_id_int, 0)
        report = {
            'expect_target': expect_target,
            'target_id': target_id_int,
            'expected_distractor_ids': expected_distractor_ids,
            'position_error_m': distribution(positions) if expect_target else None,
            'orientation_error_deg': distribution(angles) if expect_target else None,
            'reported_uncertainty': reported_uncertainty(uncertainty_samples) if expect_target else None,
            'received_frames': frames,
            'valid_observer_frames': valid_observer_frames,
            'aligned_observer_frames': aligned_observer_frames,
            'unstamped_observer_frames': unstamped_observer_frames,
            'duplicate_observer_frames': duplicate_observer_frames,
            'empty_frames': empty,
            'camera_frames': valid_camera_frames,
            'raw_camera_frames': raw_camera_frames,
            'unstamped_camera_frames': unstamped_camera_frames,
            'duplicate_camera_frames': duplicate_camera_frames,
            'observer_frame_ratio': aligned_observer_frames / valid_camera_frames if valid_camera_frames else 0.0,
            'raw_observer_frame_ratio': frames / raw_camera_frames if raw_camera_frames else 0.0,
            'detection_coverage': round(detected / frames, 4) if frames else 0.0,
            'truth_matched_camera_frames': truth_matched_camera_frames,
            'truth_coverage': truth_matched_camera_frames / valid_camera_frames if valid_camera_frames else 0.0,
            'eligible_frames': match_summary['eligible_frames'],
            'matched_eligible_frames': match_summary['matched_eligible_frames'],
            'visible_target_recall': match_summary['visible_target_recall'],
            'min_visible_recall': min_visible_recall if expect_target else None,
            'target_detection_frames': target_detection_frames,
            'raw_target_decode_frames': raw_target_decode_frames,
            'false_positive_frames': None if expect_target else target_detection_frames,
            'duplicate_target_observations': duplicate_target_observations,
            'duplicate_pose_observations': duplicate_pose_observations,
            'diagnostics_decode_counts_seen': diagnostics_decode_counts_seen,
            'decoded_marker_counts': {str(k): v for k, v in sorted(cumulative_decode_counts.items())},
            'observed_visible_marker_ids': sorted(observed_visible_marker_ids),
            'ineligible_reasons': ineligible_reasons,
            **counters,
            'unmatched_observations': unmatched + len(pending_poses),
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
                min_positions=args.min_positions,
                max_pos_p95_m=args.max_pos_p95_m,
                max_ori_p95_deg=args.max_ori_p95_deg,
                min_observer_frame_ratio=args.min_observer_frame_ratio,
                min_truth_coverage=args.min_truth_coverage,
                min_eligible_frames=args.min_eligible_frames,
                min_visible_recall=min_visible_recall,
                min_camera_frames=args.min_camera_frames,
                min_observer_frames=args.min_observer_frames,
                max_false_positive_frames=args.max_false_positive_frames,
            )
            else 1
        )
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
