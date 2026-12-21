"""Camera observer contracts independent of executors and live camera streams."""

import sys
import threading
from dataclasses import FrozenInstanceError
from pathlib import Path

import pytest
from builtin_interfaces.msg import Time
from diagnostic_msgs.msg import DiagnosticStatus
from std_msgs.msg import Header

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/camera_tools'))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from camera_tools.perception import (
    DiagnosticSnapshot,
    LatestSlot,
    build_diagnostic_array,
    evaluate_freshness,
    stamp_ns,
)
from evaluate_aruco import evaluate_report_pass

pytestmark = pytest.mark.core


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
        'camera_frames': 100,
        'received_frames': 25,
        'observer_frame_ratio': 0.25,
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
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image
    from vision_msgs.msg import Detection3DArray

    import evaluate_aruco

    scenario = {
        'evaluation': {'ground_truth': True},
        'perception': {'kind': 'custom', 'target_id': 7},
        'camera': camera,
        'spawn_pose_enu': [0, 0, 0],
        'marker': {'offset_enu_m': [0, 0, 0], 'yaw_rad': 0},
    }
    paths = Mock()
    paths.return_value.read_text.return_value = json.dumps(scenario)
    monkeypatch.setattr(evaluate_aruco, 'Path', paths)
    monkeypatch.setattr(sys, 'argv', ['evaluate_aruco.py', '--seconds', '1'])
    monkeypatch.setattr(evaluate_aruco, 'time', Mock(monotonic=Mock(side_effect=[0.0, 0.0, 1.0])))
    ros = Mock()
    monkeypatch.setattr(evaluate_aruco, 'rclpy', ros)
    callbacks = {}

    def subscribe(msg_type, name, callback, qos):
        if name == topic:
            assert msg_type is Image and qos is qos_profile_sensor_data
        callbacks[name] = callback

    def deliver(node, timeout_sec):
        for _ in range(3):
            callbacks[topic](Image())
        callbacks['/perception/aruco/body'](Detection3DArray(header=Header(frame_id='base_link')))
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
    report = json.loads(paths.return_value.write_text.call_args.args[0])
    assert report['camera_frames'] == 3
    assert report['empty_frames'] == report['received_frames'] == 1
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


@pytest.mark.parametrize('tool', ['aruco_probe', 'evaluate_aruco'])
def test_aruco_tools_require_a_resolved_observer_in_custom_graphs(monkeypatch, tool):
    import importlib
    import json
    from unittest.mock import Mock

    app = importlib.import_module(tool)
    scenario = {
        'perception': {'kind': 'custom'},
        'evaluation': {'ground_truth': True},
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

    scenario['perception']['target_id'] = 7
    paths.return_value.read_text.return_value = json.dumps(scenario)
    monkeypatch.setattr(app, 'time', Mock(monotonic=Mock(side_effect=[0.0, 1.0])))
    assert app.main() == 1  # No observations in the test window.
    app.rclpy.init.assert_called_once()
