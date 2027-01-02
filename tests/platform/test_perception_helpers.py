"""Camera observer contracts independent of executors and live camera streams."""

import math
import signal
import sys
import threading
from dataclasses import FrozenInstanceError
from functools import partial

import numpy as np
import pytest
from builtin_interfaces.msg import Time
from diagnostic_msgs.msg import DiagnosticStatus
from std_msgs.msg import Header

import edra_pytest

sys.path.insert(0, str(edra_pytest.repo_root() / 'src/camera_tools'))
sys.path.insert(0, str(edra_pytest.repo_root() / 'tools'))
import evaluate_aruco
from camera_tools.perception import (
    DiagnosticSnapshot,
    LatestSlot,
    build_diagnostic_array,
    evaluate_freshness,
    stamp_ns,
)
from evaluate_aruco import (
    DEFAULT_MIN_VISIBLE_RECALL,
    FRONT_MIN_VISIBLE_RECALL,
    deduplicate_stamps,
    default_min_visible_recall,
    evaluate_report_pass,
    is_airborne_at,
    is_valid_camera_info,
    match_unique_frames,
    rotation,
)

pytestmark = pytest.mark.core
SHAPE = {'body_height_m': 0.24}
evaluate_marker_visibility = partial(evaluate_aruco.evaluate_marker_visibility, **SHAPE)


def test_stamp_ns_preserves_subsecond_precision():
    assert stamp_ns(Header(stamp=Time(sec=1_700_000_000, nanosec=123))) == 1_700_000_000_000_000_123


def test_latest_slot_counts_only_overwritten_pending_items():
    slot = LatestSlot()
    slot.put('old', 1.0)
    slot.put('latest', 2.0)
    assert slot.take() == ('latest', 2.0)
    assert slot.take(timeout_s=0) is None
    slot.put('next', 3.0)
    assert slot.take() == ('next', 3.0)
    assert (slot.received_count, slot.dropped_count) == (3, 1)


def test_close_wakes_consumer_and_stops_future_delivery():
    slot = LatestSlot()
    started = threading.Event()
    results = []

    def consume():
        started.set()
        results.append(slot.take(timeout_s=10))

    worker = threading.Thread(target=consume, daemon=True)
    worker.start()
    assert started.wait(timeout=1)
    slot.close()
    worker.join(timeout=1)
    assert not worker.is_alive()
    assert results == [None] and slot.is_closed
    slot.put('too late')
    assert slot.take() is None and slot.received_count == 0


@pytest.mark.parametrize(
    'sim_delta_ns, wall_delta, reason',
    [
        (0, 0.0, 'ok'),
        (500_000_000, 0.5, 'ok'),
        (500_000_001, 0.1, 'sim_stale'),
        (-1, 0.1, 'clock_rewind'),
        (0, -0.1, 'clock_rewind'),
        (0, 0.6, 'wall_stale'),  # paused /clock
        (150_000_000, 0.6, 'wall_stale'),  # 0.25 RTF
    ],
)
def test_both_clocks_must_be_fresh(sim_delta_ns, wall_delta, reason):
    result = evaluate_freshness(10**9, 10**9 + sim_delta_ns, 0.0, wall_delta, max_age_s=0.5)
    assert result.reason == reason
    assert result.is_fresh == (reason == 'ok')
    assert result.sim_age_s == sim_delta_ns / 1e9
    assert result.wall_age_s == wall_delta


def test_missing_stamp_and_separate_wall_budget():
    assert evaluate_freshness(0, 0, 0.0, 0.0, max_age_s=0.5).reason == 'missing_stamp'
    assert evaluate_freshness(1, 1, 0.0, 0.6, max_age_s=0.5, max_wall_age_s=0.7).is_fresh


def test_diagnostics_use_one_immutable_snapshot_and_observer_specific_ok_states():
    snapshot = DiagnosticSnapshot('missing', 10**9, 1.0, 1.0, 3, 1, 2, (('class', 'pad'),))
    with pytest.raises(FrozenInstanceError):
        snapshot.count = 4
    now = Time(sec=1)
    kwargs = {'now_sim_ns': 10**9, 'now_msg': now, 'now_wall_s': 1.0, 'max_age_s': 0.5}
    array, state = build_diagnostic_array('pad', 'camera', snapshot, **kwargs, ok_states=('observed', 'missing'))
    assert state == 'missing' and array.status[0].level == DiagnosticStatus.OK
    assert array.header.stamp == now
    values = {kv.key: kv.value for kv in array.status[0].values}
    assert values == {
        'frame_age_s': '0.0',
        'wall_age_s': '0.0',
        'observations': '3',
        'stale_results': '1',
        'dropped_frames': '2',
        'class': 'pad',
    }
    array, _ = build_diagnostic_array('pad', 'camera', snapshot, **kwargs)
    assert array.status[0].level == DiagnosticStatus.WARN


@pytest.mark.parametrize(
    'state, sim_ns, wall, expected',
    [
        ('observed', 10**9 - 1, 1.0, 'stale'),
        ('observed', 10**9, 0.99, 'stale'),
        ('observed', 2 * 10**9, 1.0, 'stale'),
        ('observed', 10**9, 1.6, 'stale'),
        ('stale_result', 2 * 10**9, 1.0, 'stale_result'),
        ('stale_result', 10**9, 6.1, 'stale'),
    ],
)
def test_diagnostics_reject_stale_or_rewound_clocks(state, sim_ns, wall, expected):
    snapshot = DiagnosticSnapshot(state, 10**9, 1.0, 1.0, 3, 1, 2)
    array, effective = build_diagnostic_array(
        'aruco',
        'camera',
        snapshot,
        now_sim_ns=sim_ns,
        now_wall_s=wall,
        max_age_s=0.5,
        now_msg=Time(),
    )
    assert effective == array.status[0].message == expected
    assert array.status[0].level == DiagnosticStatus.WARN


def test_report_requires_camera_frames_and_observer_coverage_even_with_perfect_poses():
    report = {
        'expect_target': True,
        'camera_frames': 100,
        'received_frames': 25,
        'observer_frame_ratio': 0.25,
        'truth_coverage': 0.95,
        'eligible_frames': 25,
        'matched_eligible_frames': 25,
        'visible_target_recall': 1.0,
        'target_detection_frames': 25,
        'errors': [],
        'position_error_m': {'count': 25, 'p95': 0.0},
        'orientation_error_deg': {'count': 25, 'p95': 0.0},
    }
    assert evaluate_report_pass(report)
    assert not evaluate_report_pass(
        dict(report, camera_frames=0, observer_frame_ratio=0.0), min_observer_frame_ratio=0.0
    )
    selective = dict(report, camera_frames=125, observer_frame_ratio=0.2)
    assert not evaluate_report_pass(selective)
    assert evaluate_report_pass(selective, min_observer_frame_ratio=0.2)
    assert not evaluate_report_pass(dict(report, errors=['bad frame']))
    assert not evaluate_report_pass(dict(report, position_error_m=None, orientation_error_deg=None))
    assert not evaluate_report_pass(report, min_positions=26)
    assert not evaluate_report_pass(report, max_pos_p95_m=0.0)
    assert not evaluate_report_pass(report, max_ori_p95_deg=0.0)
    assert not evaluate_report_pass(dict(report, eligible_frames=19))
    assert not evaluate_report_pass(dict(report, truth_coverage=0.79))
    assert not evaluate_report_pass(dict(report, visible_target_recall=DEFAULT_MIN_VISIBLE_RECALL - 0.01))
    # Missing or non-boolean expect_target must fail closed.
    without_flag = {k: v for k, v in report.items() if k != 'expect_target'}
    assert not evaluate_report_pass(without_flag)
    for bad_flag in (None, 'true', 1, 0):
        assert not evaluate_report_pass(dict(report, expect_target=bad_flag))


def test_selective_reporting_counterexample_fails_recall_gate():
    report = {
        'expect_target': True,
        'camera_frames': 1000,
        'received_frames': 250,
        'empty_frames': 230,
        'observer_frame_ratio': 0.25,
        'truth_coverage': 1.0,
        'eligible_frames': 500,
        'matched_eligible_frames': 20,
        'visible_target_recall': 20 / 500,
        'target_detection_frames': 20,
        'errors': [],
        'position_error_m': {'count': 20, 'p95': 0.02},
        'orientation_error_deg': {'count': 20, 'p95': 3.0},
    }
    assert not evaluate_report_pass(report)


def test_negative_control_gate_checks_stream_health_and_zero_false_positives():
    report = {
        'expect_target': False,
        'target_id': 7,
        'expected_distractor_ids': [8],
        'observed_visible_marker_ids': [8],
        'diagnostics_decode_counts_seen': True,
        'decoded_marker_counts': {'8': 25},
        'raw_target_decode_frames': 0,
        'camera_frames': 100,
        'received_frames': 50,
        'aligned_observer_frames': 50,
        'empty_frames': 50,
        'observer_frame_ratio': 0.5,
        'truth_coverage': 1.0,
        'eligible_frames': 0,
        'matched_eligible_frames': 0,
        'visible_target_recall': None,
        'target_detection_frames': 0,
        'false_positive_frames': 0,
        'position_error_m': None,
        'orientation_error_deg': None,
        'errors': [],
    }
    assert evaluate_report_pass(report)
    assert not evaluate_report_pass(dict(report, target_detection_frames=1, false_positive_frames=1))
    assert not evaluate_report_pass(dict(report, raw_target_decode_frames=1))
    assert not evaluate_report_pass(dict(report, diagnostics_decode_counts_seen=False))
    assert not evaluate_report_pass(dict(report, decoded_marker_counts={}))
    assert not evaluate_report_pass(dict(report, decoded_marker_counts={'8': True}))
    assert not evaluate_report_pass(dict(report, camera_frames=19))
    assert not evaluate_report_pass(dict(report, aligned_observer_frames=19))
    assert not evaluate_report_pass(dict(report, observer_frame_ratio=0.24))
    assert not evaluate_report_pass(dict(report, errors=['observation body frame invalid']))
    # P2-1: configured same-dictionary distractors must be observed (dead/black camera fails).
    assert not evaluate_report_pass(dict(report, observed_visible_marker_ids=[]))
    assert evaluate_report_pass(
        dict(report, expected_distractor_ids=[], observed_visible_marker_ids=[], decoded_marker_counts={})
    )
    # P2-2: raw target ID decode in diagnostics fails even when pose estimation rejected the frame.
    assert not evaluate_report_pass(dict(report, observed_visible_marker_ids=[7, 8]))
    assert not evaluate_report_pass(dict(report, observed_visible_marker_ids=[True]))
    assert not evaluate_report_pass(dict(report, observed_visible_marker_ids=None))
    missing_target = {k: v for k, v in report.items() if k != 'target_id'}
    assert not evaluate_report_pass(missing_target)
    missing_fp = {k: v for k, v in report.items() if k != 'target_detection_frames'}
    assert not evaluate_report_pass(missing_fp)


def test_unique_frame_matching_gives_zero_duplicate_credit():
    unique, dupes = deduplicate_stamps([100, 100, 200, 200, 200, 300])
    assert unique == [100, 200, 300]
    assert dupes == 3

    # Duplicate observations at the same timestamp or within 1 ms cannot double-count one eligible frame.
    eligible = [1_000_000_000, 2_000_000_000, 3_000_000_000, 4_000_000_000]
    observed = [
        1_000_000_000,
        1_000_000_000,
        1_000_500_000,  # Within 1 ms of already-matched frame 1.
        2_000_800_000,  # Within 1 ms of frame 2.
        3_002_000_000,  # Outside 1 ms tolerance of frame 3.
    ]
    matched = match_unique_frames(eligible, observed)
    assert matched == {
        'eligible_frames': 4,
        'matched_eligible_frames': 2,
        'visible_target_recall': 0.5,
        'duplicate_observed_stamps': 1,
    }
    assert match_unique_frames([], [1_000_000_000])['visible_target_recall'] == 0.0


def test_visibility_projection_geometry_and_airborne_correlation():
    import numpy as np

    # Stock downward camera, as the run record has it.
    down_extrinsics = {
        'translation': [0.0, 0.0, -0.14],
        'rotation_xyzw': [-0.70710678037, 0.70710678037, -0.00003405673, 0.00003405673],
    }
    # 360p calibrated pinhole intrinsics (~60 deg HFOV).
    info_360p = {
        'width': 640,
        'height': 360,
        'k': [554.25, 0.0, 320.0, 0.0, 554.25, 180.0, 0.0, 0.0, 1.0],
        'd': [0.0, 0.0, 0.0, 0.0, 0.0],
    }
    marker_pos = np.array([0.0, 0.0, 0.001])
    marker_rot = np.eye(3)
    identity_q = np.array([0.0, 0.0, 0.0, 1.0])

    assert is_valid_camera_info(640, 360, info_360p['k'], info_360p['d'])
    assert not is_valid_camera_info(0, 360, info_360p['k'], info_360p['d'])
    assert not is_valid_camera_info(640, 360, [float('nan')] * 9, info_360p['d'])
    assert not is_valid_camera_info(640, 360, [554.0, 0.0, 320.0, 0.0, 554.0, 180.0, 0.0, 0.0, 0.0], ())

    # Hovering cleanly at 2.0 m directly above the 0.5 m marker -> eligible.
    ok, reason = evaluate_marker_visibility(
        [0.0, 0.0, 2.0], identity_q, down_extrinsics, info_360p, marker_pos, marker_rot, 0.5, airborne=True
    )
    assert (ok, reason) == (True, 'eligible')

    # Grounded -> ineligible.
    assert evaluate_marker_visibility(
        [0.0, 0.0, 2.0], identity_q, down_extrinsics, info_360p, marker_pos, marker_rot, 0.5, airborne=False
    ) == (False, 'not_airborne')

    # Invalid CameraInfo -> ineligible.
    bad_info = dict(info_360p, k=[0.0] * 9)
    assert evaluate_marker_visibility(
        [0.0, 0.0, 2.0], identity_q, down_extrinsics, bad_info, marker_pos, marker_rot, 0.5, airborne=True
    ) == (False, 'invalid_camera_info')

    # A fisheye has four distortion coefficients, no other number.
    fisheye = dict(info_360p, distortion_model='equidistant')
    assert evaluate_marker_visibility(
        [0.0, 0.0, 2.0], identity_q, down_extrinsics, fisheye, marker_pos, marker_rot, 0.5, airborne=True
    ) == (False, 'invalid_camera_info')

    # Behind camera (marker above downward camera) -> ineligible.
    assert evaluate_marker_visibility(
        [0.0, 0.0, 2.0],
        identity_q,
        down_extrinsics,
        info_360p,
        np.array([0.0, 0.0, 5.0]),
        marker_rot,
        0.5,
        airborne=True,
    ) == (False, 'behind_camera')

    # Too close (< 0.4 m stand-off: model z=0.2 -> cam z=0.2+0.24-0.14=0.30 m) -> ineligible.
    assert evaluate_marker_visibility(
        [0.0, 0.0, 0.2], identity_q, down_extrinsics, info_360p, marker_pos, marker_rot, 0.5, airborne=True
    ) == (False, 'too_close')

    # Out of image margin (offset laterally so corners clip near the 360p edge) -> ineligible.
    assert evaluate_marker_visibility(
        [0.5, 0.0, 2.0], identity_q, down_extrinsics, info_360p, marker_pos, marker_rot, 0.5, airborne=True
    ) == (False, 'out_of_margin')

    # Steep incidence (> 60 deg: front camera looking down at flat ground marker 6 m ahead from 2 m height).
    front_extrinsics = {
        'translation': [0.12, 0.03, 0.002],
        'rotation_xyzw': [-0.5, 0.5, -0.5, 0.5],
    }
    assert evaluate_marker_visibility(
        [0.0, 0.0, 2.0],
        identity_q,
        front_extrinsics,
        info_360p,
        np.array([6.0, 0.0, 0.001]),
        marker_rot,
        0.5,
        airborne=True,
    ) == (False, 'steep_incidence')

    # Too small (< 24 px edge: hovering at 15 m altitude -> ~18.5 px edge) -> ineligible.
    assert evaluate_marker_visibility(
        [0.0, 0.0, 15.0], identity_q, down_extrinsics, info_360p, marker_pos, marker_rot, 0.5, airborne=True
    ) == (False, 'too_small')

    # /flight/state airborne correlation checks bracketing, transitions, and gaps.
    states = [
        (1_000_000_000, False, True),  # grounded
        (1_200_000_000, True, False),  # airborne
        (1_400_000_000, True, False),  # airborne
        (3_000_000_000, True, False),  # > 1 s gap from 1.4 s
    ]
    assert not is_airborne_at(states, 1_000_000_000)
    assert not is_airborne_at(states, 1_100_000_000)  # transition interval
    assert is_airborne_at(states, 1_300_000_000)
    assert not is_airborne_at(states, 2_000_000_000)  # gap > 1 s
    assert is_airborne_at(states, 3_200_000_000)  # within 0.5 s edge window
    assert not is_airborne_at(states, 3_600_000_000)  # past 0.5 s edge window
    assert not is_airborne_at([], 1_300_000_000)
    assert rotation([0.0, 0.0, 0.0, 1.0]).shape == (3, 3)


def test_evaluator_deduplicates_timestamps_and_gates_negative_control(monkeypatch):
    import json
    from unittest.mock import Mock

    from diagnostic_msgs.msg import DiagnosticArray, KeyValue
    from flight_interfaces.msg import VehicleState
    from geometry_msgs.msg import Pose, PoseStamped
    from sensor_msgs.msg import CameraInfo, Image
    from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose

    import evaluate_aruco

    down_extrinsics = {
        'translation': [0.0, 0.0, -0.14],
        'rotation_xyzw': [-0.70710678037, 0.70710678037, -0.00003405673, 0.00003405673],
    }

    def run_case(scenario, deliver_fn, extra_args=(), drain_fns=()):
        paths = Mock()
        paths.return_value.read_text.return_value = json.dumps(scenario)
        monkeypatch.setattr(evaluate_aruco, 'Path', paths)
        monkeypatch.setattr(sys, 'argv', ['evaluate_aruco.py', '--seconds', '1', *extra_args])
        times = [0.0, 0.0, 1.0, *(1.0 + 0.15 * (idx + 1) for idx in range(max(len(drain_fns) - 1, 0))), 1.4]
        clock = iter(times)
        monkeypatch.setattr(evaluate_aruco, 'time', Mock(monotonic=Mock(side_effect=lambda: next(clock, 2.0))))
        ros = Mock()
        monkeypatch.setattr(evaluate_aruco, 'rclpy', ros)
        callbacks = {}
        ros.create_node.return_value.create_subscription.side_effect = lambda _t, name, cb, _q: callbacks.setdefault(
            name, cb
        )
        spin_count = [0]

        def spin_once(_node, timeout_sec):
            spin_count[0] += 1
            if spin_count[0] == 1:
                deliver_fn(callbacks)
            elif spin_count[0] - 2 < len(drain_fns):
                drain_fns[spin_count[0] - 2](callbacks)

        ros.spin_once.side_effect = spin_once
        rc = evaluate_aruco.main()
        return rc, json.loads(paths.return_value.write_text.call_args.args[0])

    def _stamp(ns):
        return Time(sec=ns // 10**9, nanosec=ns % 10**9)

    def _det(ns, target='7'):
        det = Detection3D()
        hyp = ObjectHypothesisWithPose()
        hyp.hypothesis.class_id = f'DICT_4X4_50:{target}'
        pose = Pose()
        pose.position.z = -2.239
        pose.orientation.w = 1.0
        hyp.pose.pose = pose
        det.results = [hyp]
        return Detection3DArray(header=Header(stamp=_stamp(ns), frame_id='base_link'), detections=[det])

    pos_scenario = {
        'world': 'marker',
        'evaluation': {'ground_truth': True, 'expect_target': True},
        'nodes': [
            {
                'package': 'aruco_perception',
                'executable': 'aruco_node',
                'camera': 'camera',
                'parameters': {'target_id': 7, 'marker_size_m': 0.5},
            }
        ],
        'vehicle': {
            'shape': SHAPE,
            'cameras': {'camera': {'extrinsics': down_extrinsics, 'expected_frame': 'camera_optical_frame'}},
        },
        'spawn_pose_enu': [0.0, 0.0, 0.0],
        'marker': {'offset_enu_m': [0.0, 0.0, 0.001], 'yaw_rad': 0.0, 'size_m': 0.5},
    }

    def deliver_duplicates(cb, z=2.0, x=0.0, lens=('plumb_bob', 554.25)):
        model, f = lens
        for idx in range(4):
            t_ns = (idx + 1) * 100_000_000
            hdr = Header(stamp=_stamp(t_ns), frame_id='camera_optical_frame')
            pose = PoseStamped(header=Header(stamp=_stamp(t_ns), frame_id='marker'))
            pose.pose.position.x, pose.pose.position.z = x, z
            pose.pose.orientation.w = 1.0
            cb['/evaluation/vehicle_pose'](pose)
            cb['/flight/state'](VehicleState(header=Header(stamp=_stamp(t_ns)), armed=True))
            cb['/camera/camera_info'](
                CameraInfo(
                    header=hdr,
                    width=640,
                    height=360,
                    k=[f, 0.0, 320.0, 0.0, f, 180.0, 0.0, 0.0, 1.0],
                    distortion_model=model,
                    d=[0.0] * (4 if model == 'equidistant' else 5),
                )
            )
            cb['/camera/image_raw'](Image(header=hdr, width=640, height=360))
        # Emit 5 duplicate detections all stamped at frame 1 (100 ms): must count as 1 unique frame & 1 pose.
        for _ in range(5):
            cb['/perception/aruco/body'](_det(100_000_000))

    rc, pos_report = run_case(
        pos_scenario,
        deliver_duplicates,
        extra_args=('--min-eligible-frames', '4', '--min-positions', '2', '--min-visible-recall', '0.5'),
    )
    assert rc == 1
    assert pos_report['eligible_frames'] == 4
    assert pos_report['matched_eligible_frames'] == 1
    assert pos_report['visible_target_recall'] == 0.25
    assert pos_report['position_error_m']['count'] == 1
    assert pos_report['duplicate_target_observations'] == 4
    assert pos_report['duplicate_pose_observations'] == 4

    # An armed drone that still stands on the ground is not airborne, also when it stands high enough to see the marker.
    def deliver_from_the_ground(cb, z):
        pose = PoseStamped(header=Header(stamp=_stamp(50_000_000), frame_id='marker'))
        pose.pose.position.z = 2.0
        cb['/evaluation/vehicle_pose'](pose)
        cb['/flight/state'](VehicleState(header=pose.header, ground=VehicleState.GROUND_SAFE))
        deliver_duplicates(cb, z)

    _, standing = run_case(pos_scenario, lambda cb: deliver_from_the_ground(cb, 2.01))
    assert standing['eligible_frames'] == 0 and standing['ineligible_reasons'] == {'not_airborne': 4}
    _, flying = run_case(pos_scenario, lambda cb: deliver_from_the_ground(cb, 2.1))
    assert flying['eligible_frames'] == 4

    # Near the edge, only the lens of the camera says where the marker is in the picture.
    for model, eligible in (('plumb_bob', 0), ('equidistant', 4)):
        _, edge = run_case(pos_scenario, lambda cb, model=model: deliver_duplicates(cb, x=0.77, lens=(model, 355.6)))
        assert edge['eligible_frames'] == eligible, (model, edge['ineligible_reasons'])

    neg_scenario = {
        'world': 'default',
        'evaluation': {'ground_truth': True, 'expect_target': False},
        'nodes': [
            {
                'package': 'aruco_perception',
                'executable': 'aruco_node',
                'camera': 'camera',
                'parameters': {'dictionary': 'DICT_4X4_50', 'target_id': 7, 'marker_size_m': 0.5},
            }
        ],
        'distractors': [{'id': 8, 'dictionary': 'DICT_4X4_50'}],
        'vehicle': {
            'shape': SHAPE,
            'cameras': {'camera': {'extrinsics': down_extrinsics, 'expected_frame': 'camera_optical_frame'}},
        },
        'spawn_pose_enu': [0.0, 0.0, 0.0],
    }

    def deliver_negative(
        cb,
        *,
        inject_fp=False,
        visible_ids='8',
        decode_counts=('', '8:25'),
        img_stamps=None,
        obs_stamps=None,
    ):
        image_times = img_stamps if img_stamps is not None else [(idx + 1) * 50_000_000 for idx in range(25)]
        observer_times = obs_stamps if obs_stamps is not None else image_times
        for idx, (img_ns, obs_ns) in enumerate(zip(image_times, observer_times, strict=True)):
            hdr = Header(stamp=_stamp(img_ns), frame_id='camera_optical_frame')
            cb['/camera/image_raw'](Image(header=hdr, width=640, height=360))
            if inject_fp and idx == 10:
                cb['/perception/aruco/body'](_det(obs_ns, target='7'))
            else:
                cb['/perception/aruco/body'](
                    Detection3DArray(header=Header(stamp=_stamp(obs_ns), frame_id='base_link'))
                )
        for counts_str in decode_counts:
            values = [KeyValue(key='visible_marker_ids', value=visible_ids)]
            if counts_str is not None:
                values.append(KeyValue(key='decoded_marker_counts', value=counts_str))
            cb['/diagnostics'](DiagnosticArray(status=[DiagnosticStatus(name='aruco_observer', values=values)]))

    rc_ok, neg_ok = run_case(neg_scenario, lambda cb: deliver_negative(cb, inject_fp=False))
    assert rc_ok == 0
    assert neg_ok['expect_target'] is False
    assert neg_ok['target_id'] == 7
    assert neg_ok['expected_distractor_ids'] == [8]
    assert neg_ok['aligned_observer_frames'] == 25
    assert neg_ok['false_positive_frames'] == 0
    assert neg_ok['target_detection_frames'] == 0
    assert neg_ok['raw_target_decode_frames'] == 0
    assert neg_ok['diagnostics_decode_counts_seen'] is True
    assert neg_ok['decoded_marker_counts'] == {'8': 25}
    assert neg_ok['observed_visible_marker_ids'] == [8]
    assert neg_ok['position_error_m'] is None and neg_ok['visible_target_recall'] is None

    rc_fp, neg_fp = run_case(neg_scenario, lambda cb: deliver_negative(cb, inject_fp=True))
    assert rc_fp == 1
    assert neg_fp['false_positive_frames'] == 1
    assert neg_fp['target_detection_frames'] == 1

    # A lifetime count and a repeated snapshot of the last image prove no new sighting.
    for old in [('8:25',), ('8:25', '8:25')]:
        rc_old, stale = run_case(neg_scenario, lambda cb, old=old: deliver_negative(cb, decode_counts=old))
        assert rc_old == 1
        assert stale['decoded_marker_counts'] == {}

    # Distractor never decoded -> negative control fails.
    rc_unseen, _ = run_case(neg_scenario, lambda cb: deliver_negative(cb, visible_ids='', decode_counts=('',)))
    assert rc_unseen == 1

    # Missing decoded_marker_counts diagnostic -> fails even with visible_marker_ids='8'.
    rc_missing_diag, missing_diag = run_case(neg_scenario, lambda cb: deliver_negative(cb, decode_counts=(None,)))
    assert rc_missing_diag == 1
    assert missing_diag['diagnostics_decode_counts_seen'] is False

    # Target ID falsely decoded in cumulative counts even if visible_marker_ids only shows '8'.
    rc_raw_fp, raw_fp = run_case(
        neg_scenario, lambda cb: deliver_negative(cb, visible_ids='8', decode_counts=('', '7:1,8:25'))
    )
    assert rc_raw_fp == 1
    assert raw_fp['target_detection_frames'] == 0
    assert raw_fp['raw_target_decode_frames'] == 1
    assert raw_fp['observed_visible_marker_ids'] == [7, 8]

    # Observer restart accumulates counts across reset for both clean and target-decode cases.
    rc_restart_ok, restart_ok = run_case(
        neg_scenario, lambda cb: deliver_negative(cb, visible_ids='8', decode_counts=('', '8:10', '8:5'))
    )
    assert rc_restart_ok == 0 and restart_ok['decoded_marker_counts'] == {'8': 15}
    rc_restart_fp, restart_fp = run_case(
        neg_scenario, lambda cb: deliver_negative(cb, visible_ids='8', decode_counts=('', '8:10', '7:1,8:2'))
    )
    assert rc_restart_fp == 1 and restart_fp['decoded_marker_counts'] == {'7': 1, '8': 12}

    # Final diagnostic drain continues for the full 350 ms window: an unchanged
    # first post-deadline tick (e.g. during TF lookup) must not hide a later decode.
    def deliver_unchanged_diag(cb):
        cb['/camera/image_raw'](Image(header=Header(stamp=_stamp(9_000_000_000), frame_id='camera_optical_frame')))
        cb['/perception/aruco/body'](_det(9_000_000_000, target='7'))
        cb['/diagnostics'](
            DiagnosticArray(
                status=[
                    DiagnosticStatus(
                        name='aruco_observer',
                        values=[KeyValue(key='decoded_marker_counts', value='8:25')],
                    )
                ]
            )
        )

    def deliver_late_diag(cb):
        cb['/diagnostics'](
            DiagnosticArray(
                status=[
                    DiagnosticStatus(
                        name='aruco_observer',
                        values=[KeyValue(key='decoded_marker_counts', value='7:1,8:26')],
                    )
                ]
            )
        )

    rc_drain, drain_report = run_case(
        neg_scenario, deliver_negative, drain_fns=(deliver_unchanged_diag, deliver_late_diag)
    )
    assert rc_drain == 1
    assert drain_report['camera_frames'] == 25
    assert drain_report['received_frames'] == 25
    assert drain_report['raw_target_decode_frames'] == 1

    # P1-2: replayed timestamps, zero timestamps, and +100s skewed observer timestamps all fail.
    rc_replay, replay = run_case(
        neg_scenario,
        lambda cb: deliver_negative(cb, img_stamps=[100_000_000] * 25, obs_stamps=[100_000_000] * 25),
    )
    assert rc_replay == 1 and replay['camera_frames'] == 1 and replay['duplicate_camera_frames'] == 24

    rc_zero, zero = run_case(
        neg_scenario,
        lambda cb: deliver_negative(cb, img_stamps=[0] * 25, obs_stamps=[0] * 25),
    )
    assert rc_zero == 1 and zero['camera_frames'] == 0 and zero['unstamped_camera_frames'] == 25

    valid_img = [(idx + 1) * 50_000_000 for idx in range(25)]
    shifted_obs = [ns + 100_000_000_000 for ns in valid_img]
    rc_skew, skew = run_case(
        neg_scenario,
        lambda cb: deliver_negative(cb, img_stamps=valid_img, obs_stamps=shifted_obs),
    )
    assert rc_skew == 1 and skew['aligned_observer_frames'] == 0 and skew['observer_frame_ratio'] == 0.0

    # P3: empty image frame_id is rejected even when calibration matches expected_frame.
    infos = [(100_000_000, 640, 360, 'camera_optical_frame')]
    assert evaluate_aruco._match_camera_info(infos, 100_000_000, 640, 360, '', 'camera_optical_frame') is None
    assert (
        evaluate_aruco._match_camera_info(infos, 100_000_000, 640, 360, 'camera_optical_frame', 'camera_optical_frame')
        is not None
    )


@pytest.mark.parametrize(
    'flag,value',
    [
        ('--min-observer-frame-ratio', '-0.1'),
        ('--min-observer-frame-ratio', '1.1'),
        ('--min-observer-frame-ratio', 'nan'),
        ('--min-truth-coverage', '1.5'),
        ('--min-visible-recall', 'inf'),
        ('--min-eligible-frames', '-1'),
        ('--min-positions', '-1'),
        ('--max-pos-p95-m', '0'),
        ('--max-ori-p95-deg', '-5'),
        ('--min-camera-frames', '-1'),
        ('--min-observer-frames', '-1'),
        ('--max-false-positive-frames', '-1'),
    ],
)
def test_evaluator_validates_threshold_flags(monkeypatch, flag, value):
    import evaluate_aruco

    monkeypatch.setattr(sys, 'argv', ['evaluate_aruco.py', flag, value])
    with pytest.raises(SystemExit) as error:
        evaluate_aruco.main()
    assert error.value.code == 2


@pytest.mark.parametrize(
    'camera, topic',
    [
        ({}, '/camera/image_raw'),
        ({'image_topic': '/test/rgb'}, '/test/rgb'),
    ],
)
def test_evaluator_counts_camera_and_empty_observer_messages(monkeypatch, camera, topic):
    import json
    from unittest.mock import Mock

    from diagnostic_msgs.msg import DiagnosticArray, KeyValue
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, ReliabilityPolicy
    from sensor_msgs.msg import CameraInfo, Image
    from vision_msgs.msg import Detection3DArray

    import evaluate_aruco
    from camera_tools.probe import CAMERA_INFO_QOS

    scenario = {
        'evaluation': {'ground_truth': True},
        'nodes': [
            {
                'package': 'aruco_perception',
                'executable': 'aruco_node',
                'camera': 'camera',
                'parameters': {'target_id': 7},
            }
        ],
        'vehicle': {'shape': SHAPE, 'cameras': {'camera': camera} if camera else {}},
        'spawn_pose_enu': [0, 0, 0],
        'marker': {'offset_enu_m': [0, 0, 0], 'yaw_rad': 0},
    }
    paths = Mock()
    paths.return_value.read_text.return_value = json.dumps(scenario)
    monkeypatch.setattr(evaluate_aruco, 'Path', paths)
    monkeypatch.setattr(sys, 'argv', ['evaluate_aruco.py', '--seconds', '1'])
    clock = iter([0.0, 0.0, 1.0, 1.4])
    monkeypatch.setattr(evaluate_aruco, 'time', Mock(monotonic=Mock(side_effect=lambda: next(clock, 2.0))))
    ros = Mock()
    monkeypatch.setattr(evaluate_aruco, 'rclpy', ros)
    callbacks = {}
    delivered = [False]
    events = []
    discovery = Mock(return_value=set())
    monkeypatch.setattr(
        evaluate_aruco,
        'wait_for_topic_publishers',
        lambda node, topics, timeout: events.append(('wait', topics, timeout)) or discovery(),
    )

    def subscribe(msg_type, name, callback, qos):
        events.append(('subscribe', name))
        if name == topic:
            assert msg_type is Image and qos is evaluate_aruco.CAMERA_IMAGE_EVAL_QOS
        callbacks[name] = callback

    def deliver(node, timeout_sec):
        if delivered[0]:
            return
        delivered[0] = True
        for idx in range(3):
            callbacks[topic](Image(header=Header(stamp=Time(nanosec=(idx + 1) * 100_000_000))))
        callbacks['/perception/aruco/body'](
            Detection3DArray(header=Header(stamp=Time(nanosec=100_000_000), frame_id='base_link'))
        )
        callbacks['/diagnostics'](
            DiagnosticArray(
                status=[
                    DiagnosticStatus(
                        name='aruco_observer',
                        values=[KeyValue(key='stale_results', value='2'), KeyValue(key='dropped_frames', value='0')],
                    ),
                    DiagnosticStatus(name='another_observer', values=[KeyValue(key='stale_results', value='9')]),
                ]
            )
        )

    ros.create_node.return_value.create_subscription.side_effect = subscribe
    ros.spin_once.side_effect = deliver
    assert evaluate_aruco.main() == 1  # No aligned poses.
    subscriptions = ros.create_node.return_value.create_subscription.call_args_list
    assert [call.args[3] for call in subscriptions if call.args[0] is CameraInfo] == [CAMERA_INFO_QOS]
    assert [call.args[3] for call in subscriptions if call.args[0] is Image] == [evaluate_aruco.CAMERA_IMAGE_EVAL_QOS]
    assert CAMERA_INFO_QOS.reliability == ReliabilityPolicy.BEST_AVAILABLE
    assert CAMERA_INFO_QOS.durability == DurabilityPolicy.VOLATILE
    assert CAMERA_INFO_QOS.history == HistoryPolicy.KEEP_LAST
    assert CAMERA_INFO_QOS.depth == 128
    image_qos = evaluate_aruco.CAMERA_IMAGE_EVAL_QOS
    assert image_qos.reliability == ReliabilityPolicy.BEST_EFFORT
    assert image_qos.durability == DurabilityPolicy.VOLATILE
    assert image_qos.history == HistoryPolicy.KEEP_LAST
    assert image_qos.depth == 32
    info_topic = camera.get('info_topic', '/camera/camera_info')
    wait = events.index(('wait', [info_topic], evaluate_aruco.CALIBRATION_READY_TIMEOUT_S))
    assert evaluate_aruco.CALIBRATION_READY_TIMEOUT_S == 5.0
    assert wait < events.index(('subscribe', info_topic)) and wait < events.index(('subscribe', topic))
    report = json.loads(paths.return_value.write_text.call_args.args[0])
    assert report['camera_frames'] == 3
    assert report['raw_camera_frames'] == 3
    assert report['empty_frames'] == report['received_frames'] == 1
    assert report['valid_observer_frames'] == 1
    assert report['aligned_observer_frames'] == 1
    assert report['observer_frame_ratio'] == 1 / 3
    assert report['stale_results'] == 2 and report['dropped_frames'] == 0
    assert report['detection_coverage'] == 0.0


@pytest.mark.parametrize('value', ['0', '-1', 'inf', 'nan'])
def test_evaluator_requires_bounded_duration(monkeypatch, value):
    import evaluate_aruco

    monkeypatch.setattr(sys, 'argv', ['evaluate_aruco.py', '--seconds', value])
    with pytest.raises(SystemExit) as error:
        evaluate_aruco.main()
    assert error.value.code == 2


@pytest.mark.parametrize('others', [[], ['target']])
def test_evaluator_needs_exactly_one_target_in_the_arena(others):
    from evaluate_aruco import arena_target

    def place(**marker):
        return {'position_enu_m': [3.0, -1.0], 'height_m': 0.5, 'yaw_rad': math.pi, 'marker': marker}

    target = place(id=7, dictionary='DICT_4X4_50', size_m=0.4)
    rest = [{'pad_size_m': 1.0}, place(id=8, dictionary='DICT_4X4_50'), place(id=7, dictionary='DICT_5X5_100')]
    wanted = {'dictionary': 'DICT_4X4_50', 'target_id': 7}
    marker = arena_target({'name': 'field', 'objects': [*rest, target]}, wanted)
    assert marker['size_m'] == 0.4
    assert marker['world_pose_enu']['translation'] == [3.0, -1.0, 0.5]
    on_pad = arena_target({'name': 'field', 'objects': [target | {'pad_size_m': 1.0}]}, wanted)
    assert on_pad['world_pose_enu']['translation'] == [3.0, -1.0, 0.501]  # Drawn 1 mm above the pad.
    assert marker['world_pose_enu']['rotation_xyzw'] == pytest.approx([0, 0, 1, 0])
    objects = [*rest, *(target for _ in others for _ in range(2))]
    with pytest.raises(SystemExit, match=f'needs one object with marker 7; arena field has {2 * len(others)}'):
        arena_target({'name': 'field', 'objects': objects}, wanted)


@pytest.mark.parametrize('tool', ['aruco_probe', 'evaluate_aruco'])
def test_aruco_tools_require_a_resolved_observer_in_custom_graphs(monkeypatch, tool):
    import importlib
    import json
    from unittest.mock import Mock

    app = importlib.import_module(tool)
    scenario = {
        'nodes': [{'package': 'observers', 'executable': 'watch', 'parameters': {}}],
        'evaluation': {'ground_truth': True},
        'vehicle': {'shape': SHAPE, 'cameras': {}},
        'spawn_pose_enu': [0, 0, 0],
        'marker': {'offset_enu_m': [0, 0, 0], 'yaw_rad': 0},
    }
    paths = Mock()
    monkeypatch.setattr(app, 'Path', paths)
    monkeypatch.setattr(app, 'rclpy', Mock())
    monkeypatch.setattr(sys, 'argv', [tool, '--seconds', '1'])
    paths.return_value.read_text.return_value = json.dumps(scenario)
    with pytest.raises(SystemExit, match='ArUco observer'):
        app.main()
    app.rclpy.init.assert_not_called()

    scenario['nodes'].append(
        {'package': 'aruco_perception', 'executable': 'aruco_node', 'camera': 'camera', 'parameters': {'target_id': 7}}
    )
    paths.return_value.read_text.return_value = json.dumps(scenario)
    clock = iter([0.0, 1.0, 1.4])
    monkeypatch.setattr(app, 'time', Mock(monotonic=Mock(side_effect=lambda: next(clock, 2.0))))
    assert app.main() == 1  # No observations in the test window.
    app.rclpy.init.assert_called_once()


def test_recall_gate_depends_on_camera_mount(monkeypatch):
    assert DEFAULT_MIN_VISIBLE_RECALL == FRONT_MIN_VISIBLE_RECALL == 0.95
    # The shipped values are equal today, so only distinct ones show which was chosen.
    monkeypatch.setattr('evaluate_aruco.DEFAULT_MIN_VISIBLE_RECALL', 0.1)
    monkeypatch.setattr('evaluate_aruco.FRONT_MIN_VISIBLE_RECALL', 0.2)

    def pitched(degrees):
        # Optical-to-body rotation of a forward camera pitched down by this angle.
        half = math.radians(degrees) / 2
        w, x, y, z = 0.5, -0.5, 0.5, -0.5
        c, s = math.cos(half), math.sin(half)
        return {'rotation_xyzw': [c * x + s * z, c * y + s * w, c * z - s * x, c * w - s * y]}

    expected = {0: 0.2, 45: 0.2, 55: 0.2, 65: 0.1, 90: 0.1}
    assert {angle: default_min_visible_recall(pitched(angle)) for angle in expected} == expected
    assert default_min_visible_recall(None) == 0.1


@pytest.mark.parametrize(
    'marker,orientation_error_deg',
    [
        ({'world_pose_enu': {'translation': [0.0, 0.0, 0.001], 'rotation_xyzw': [-0.5, 0.5, 0.5, 0.5]}}, 120.0),
        # Records without the world's pose: spawn + offset, flat.
        ({'offset_enu_m': [-10.0, 4.0, -0.499]}, 0.0),
        ({}, None),
        ('arena', 0.0),
    ],
)
def test_evaluator_scores_against_the_recorded_marker_position(monkeypatch, marker, orientation_error_deg):
    import json
    from unittest.mock import Mock

    from flight_interfaces.msg import VehicleState
    from geometry_msgs.msg import PoseStamped
    from sensor_msgs.msg import CameraInfo, Image
    from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose

    import evaluate_aruco

    scenario = {
        'world': 'yard',
        'evaluation': {'ground_truth': True},
        'nodes': [
            {
                'package': 'aruco_perception',
                'executable': 'aruco_node',
                'camera': 'camera',
                'parameters': {'target_id': 7, 'marker_size_m': 0.5},
            }
        ],
        'vehicle': {
            'shape': SHAPE,
            'cameras': {
                'camera': {
                    'extrinsics': {
                        'translation': [0.0, 0.0, -0.14],
                        'rotation_xyzw': [-0.70710678037, 0.70710678037, -0.00003405673, 0.00003405673],
                    }
                }
            },
        },
        # The drone's takeoff point is nowhere near the world's marker.
        'spawn_pose_enu': [10.0, -4.0, 0.5, 0.0, 0.0, 0.0],
    }
    arena = {'name': 'field'}
    if marker == 'arena':
        scenario['arena'] = arena
        scenario['nodes'][0]['parameters']['dictionary'] = 'DICT_4X4_50'
        place = {'position_enu_m': [0.0, 0.0], 'height_m': 0.001, 'yaw_rad': 0.0}
        place['marker'] = {'id': 7, 'dictionary': 'DICT_4X4_50', 'size_m': 0.5}
        arena = arena | {'objects': [place]}
    else:
        scenario['marker'] = {'size_m': 0.5, **marker}
    paths = Mock()
    records = {'/run/reference/scenario.json': scenario, '/run/reference/evaluation/arena.json': arena}
    paths.return_value.read_text.side_effect = lambda: json.dumps(records[paths.call_args.args[0]])
    monkeypatch.setattr(evaluate_aruco, 'Path', paths)
    monkeypatch.setattr(sys, 'argv', ['evaluate_aruco.py', '--seconds', '1'])
    clock = iter([0.0, 0.0, 1.0, 1.4])
    monkeypatch.setattr(evaluate_aruco, 'time', Mock(monotonic=Mock(side_effect=lambda: next(clock, 2.0))))
    ros = Mock()
    monkeypatch.setattr(evaluate_aruco, 'rclpy', ros)
    callbacks = {}
    ros.create_node.return_value.create_subscription.side_effect = lambda _t, name, cb, _q: callbacks.setdefault(
        name, cb
    )

    def deliver(_node, timeout_sec):
        if not callbacks or getattr(deliver, 'done', False):
            return
        deliver.done = True
        header = Header(stamp=Time(nanosec=100_000_000), frame_id='camera_optical_frame')
        pose = PoseStamped(header=Header(stamp=header.stamp, frame_id='yard'))
        pose.pose.position.z = 2.0
        pose.pose.orientation.w = 1.0
        callbacks['/evaluation/vehicle_pose'](pose)
        callbacks['/flight/state'](VehicleState(header=Header(stamp=header.stamp), armed=True))
        callbacks['/camera/camera_info'](
            CameraInfo(header=header, width=640, height=360, k=[554.25, 0.0, 320.0, 0.0, 554.25, 180.0, 0.0, 0.0, 1.0])
        )
        callbacks['/camera/image_raw'](Image(header=header, width=640, height=360))
        hypothesis = ObjectHypothesisWithPose()
        hypothesis.pose.pose.position.z = -2.239
        hypothesis.pose.pose.orientation.w = 1.0
        hypothesis.hypothesis.class_id = 'DICT_4X4_50:7'
        hypothesis.pose.covariance = np.diag([0.01] * 3 + [0.1] * 3).flatten().tolist()
        detection = Detection3D(results=[hypothesis])
        callbacks['/perception/aruco/body'](
            Detection3DArray(header=Header(stamp=header.stamp, frame_id='base_link'), detections=[detection])
        )

    ros.spin_once.side_effect = deliver
    if orientation_error_deg is None:
        with pytest.raises(SystemExit, match='no marker position'):
            evaluate_aruco.main()
        return
    evaluate_aruco.main()
    report = json.loads(paths.return_value.write_text.call_args.args[0])
    assert report['position_error_m']['p95'] == pytest.approx(0.0, abs=1e-6)
    assert report['orientation_error_deg']['p95'] == pytest.approx(orientation_error_deg, abs=1e-5)
    # 120 degrees off is far outside the reported 18 degrees per axis.
    uncertainty = report['reported_uncertainty']
    assert uncertainty['all'] == {
        'count': 1,
        'position_unknown': 0,
        'position_within_95': 1.0,
        'orientation_unknown': 0,
        'orientation_within_95': float(orientation_error_deg == 0.0),
    }
    assert uncertainty['distance 2-4 m'] == uncertainty['all']
    if orientation_error_deg == 0.0:  # Seen from straight above.
        assert uncertainty['angle 0-15 deg'] == uncertainty['all']


def test_truth_is_compared_in_the_body_of_a_turned_vehicle():
    from evaluate_aruco import compare_with_truth, in_body

    # The vehicle faces north (+Y) and leans; the marker is 3 m ahead of it, 4 m below, face up.
    north = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
    lean = np.array([[0.8, 0.0, 0.6], [0.0, 1.0, 0.0], [-0.6, 0.0, 0.8]])
    vehicle = north @ lean
    where, facing = in_body(np.array([5.0, 9.0, 0.0]), np.eye(3), np.array([5.0, 6.0, 4.0]), vehicle)
    assert np.allclose(vehicle @ where, [0.0, 3.0, -4.0]) and np.allclose(vehicle @ facing, np.eye(3))
    # Long and thin along body x, where the covariance of the observation says so.
    covariance = np.diag([0.25, 0.0001, 0.0001, 0.25, 0.0001, 0.0001])
    along, across = np.array([0.5, 0.0, 0.0]), np.array([0.0, 0.5, 0.0])
    turned = np.array([[1.0, 0.0, 0.0], [0.0, 0.8, -0.6], [0.0, 0.6, 0.8]])  # 37 degrees about body x.
    no_offset = np.zeros(3)
    distance, angle, position, orientation = compare_with_truth(
        (where, facing), where + along, turned @ facing, covariance, no_offset
    )
    assert distance == pytest.approx(5.0) and angle == pytest.approx(math.degrees(math.atan2(3, 4)))
    assert position is True and orientation is True
    sideways = turned[[1, 2, 0]][:, [1, 2, 0]]
    assert compare_with_truth((where, facing), where + across, sideways @ facing, covariance, no_offset)[2:] == (
        False,
        False,
    )
    # The camera is 1 m below the vehicle's centre, so nearer to the marker and at a wider angle.
    below = vehicle.T @ np.array([0.0, 0.0, -1.0])
    distance, angle, *_ = compare_with_truth((where, facing), where, facing, covariance, below)
    assert distance == pytest.approx(math.sqrt(18)) and angle == pytest.approx(45.0)


def test_reported_uncertainty_is_compared_with_the_true_error():
    from evaluate_aruco import reported_uncertainty, within_reported

    region = np.diag([0.01, 0.01, 0.04])  # 0.1 m sideways, 0.2 m in depth.
    assert within_reported(np.array([0.0, 0.0, 0.5]), region) is True
    assert within_reported(np.array([0.5, 0.0, 0.0]), region) is False
    # Missing (all zero) or unknown (infinite) uncertainty is not a miss, and not a hit either.
    assert within_reported(np.zeros(3), np.zeros((3, 3))) is None
    assert within_reported(np.zeros(3), np.diag([math.inf] * 3)) is None
    summary = reported_uncertainty([(1.0, 5.0, True, True), (3.0, 5.0, True, False), (3.0, 50.0, False, None)])
    assert summary['all'] == {
        'count': 3,
        'position_unknown': 0,
        'position_within_95': 0.6667,
        'orientation_unknown': 1,
        'orientation_within_95': 0.5,
    }
    assert summary['distance 2-4 m']['position_within_95'] == 0.5
    assert summary['angle 0-15 deg']['orientation_within_95'] == 0.5
    assert 'distance 4-6 m' not in summary


def test_second_ctrl_c_cannot_interrupt_observer_cleanup(monkeypatch):
    from unittest.mock import Mock

    from node_tools import runtime

    ros, node = Mock(), Mock(_parameter_overrides={})
    ros.spin.side_effect = KeyboardInterrupt
    monkeypatch.setattr(runtime, 'rclpy', ros)
    before = signal.getsignal(signal.SIGINT)
    ignored = []
    node.destroy_node.side_effect = lambda: ignored.append(signal.getsignal(signal.SIGINT) is signal.SIG_IGN)
    try:
        runtime.run(lambda: node)
    finally:
        signal.signal(signal.SIGINT, before)
    assert ignored == [True]
    ros.try_shutdown.assert_called_once()
