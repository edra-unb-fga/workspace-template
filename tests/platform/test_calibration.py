from types import SimpleNamespace

from rclpy.qos import DurabilityPolicy, HistoryPolicy, ReliabilityPolicy

from camera_tools.probe import CAMERA_INFO_QOS, analyze_association, calibration_error, unmatched_frames


def test_camera_info_must_match_dimensions_and_image_time():
    assert CAMERA_INFO_QOS.reliability == ReliabilityPolicy.BEST_EFFORT
    assert CAMERA_INFO_QOS.durability == DurabilityPolicy.VOLATILE
    assert CAMERA_INFO_QOS.history == HistoryPolicy.KEEP_LAST
    assert CAMERA_INFO_QOS.depth == 128
    assert unmatched_frames([(1_000_000_000, 640, 480)], [(1_010_000_000, 640, 480)]) == 0
    # Exact 50 ms boundary passes without float rounding error; 50 ms + 1 ns fails.
    assert unmatched_frames([(1_000_000_000, 640, 480)], [(1_050_000_000, 640, 480)]) == 0
    assert unmatched_frames([(1_000_000_000, 640, 480)], [(1_050_000_001, 640, 480)]) == 1
    assert unmatched_frames([(1_000_000_000, 640, 480)], [(1_100_000_000, 640, 480)]) == 1
    assert unmatched_frames([(1_000_000_000, 640, 480)], [(1_000_000_000, 1280, 720)]) == 1


def test_analyze_association_reports_positions_dimensions_out_of_order_and_bounds():
    infos = [
        (1_000_000_000, 640, 480),
        (1_210_000_000, 640, 480),
        (1_150_000_000, 1280, 720),  # wrong dimension near 1.15 s
    ]
    images = [
        (900_000_000, 640, 480),  # leading
        (1_100_000_000, 640, 480),  # interior gap
        (1_150_000_000, 640, 480),  # interior wrong dim within tol (60 ms from 1.21 s)
        (1_300_000_000, 640, 480),  # trailing
    ]
    diag = analyze_association(images, infos, max_samples=3, info_regressions=1, drain_timed_out=True)
    assert diag['total_images'] == 4
    assert diag['total_calibrations'] == 3
    assert diag['unmatched_count'] == 4
    assert diag['first_image_ns'] == 900_000_000
    assert diag['last_image_ns'] == 1_300_000_000
    assert diag['first_info_ns'] == 1_000_000_000
    assert diag['last_info_ns'] == 1_210_000_000
    assert diag['max_info_gap_ns'] == 150_000_000
    assert diag['info_regressions'] == 1
    assert diag['drain_timed_out'] is True
    assert len(diag['samples']) == 3
    assert diag['samples'][0]['position'] == 'leading'
    assert diag['samples'][0]['nearest_same_dim_delta_ns'] == 100_000_000
    assert diag['samples'][1]['position'] == 'interior'
    assert diag['samples'][1]['prev_same_dim_ns'] == 1_000_000_000
    assert diag['samples'][1]['next_same_dim_ns'] == 1_210_000_000
    assert diag['samples'][2]['wrong_dim_within_tol'] == [[1280, 720]]

    # Delayed out-of-order calibration still matches strictly by integer timestamp.
    assert unmatched_frames([(1_100_000_000, 640, 480)], [(1_200_000_000, 640, 480), (1_100_000_000, 640, 480)]) == 0
    trailing = analyze_association([(1_300_000_000, 640, 480)], infos)
    assert trailing['samples'][0]['position'] == 'trailing'


def test_calibration_rejects_nonfinite_focal_length_and_distortion():
    info = SimpleNamespace(width=640, height=480, k=[400.0, 0.0, 320.0, 0.0, 400.0, 240.0, 0.0, 0.0, 1.0], d=[0.0] * 5)
    assert calibration_error(info) is None
    info.d[0] = float('nan')
    assert calibration_error(info)
    info.d[0] = 0.0
    info.k[4] = -1.0
    assert calibration_error(info)
    info.k[4] = 400.0
    info.k[6] = 1.0
    assert calibration_error(info)
    info.k[6] = 0.0
    info.k[8] = 2.0
    assert calibration_error(info)
    info.k = [400.0, 0.0, 320.0]
    assert calibration_error(info)


def test_color_and_depth_require_independent_encoding_stride_and_payload():
    from camera_tools.probe import image_error

    for depth, encoding, pixel_bytes in [
        (False, 'rgb8', 3),
        (False, 'bgr8', 3),
        (True, '32FC1', 4),
        (True, '16UC1', 2),
    ]:
        frame = SimpleNamespace(width=3, height=2, encoding=encoding)
        for padding in (0, 4):
            frame.step = frame.width * pixel_bytes + padding
            size = frame.step * frame.height
            frame.data = bytes(size)
            assert image_error(frame, depth=depth) is None
            assert 'encoding' in image_error(frame, depth=not depth)
            for invalid_size in (size - 1, size + 1):
                frame.data = bytes(invalid_size)
                assert 'buffer length' in image_error(frame, depth=depth)
        frame.step = frame.width * pixel_bytes - 1
        frame.data = bytes(frame.step * frame.height)
        assert 'stride' in image_error(frame, depth=depth)


def test_mono8_requires_explicit_observer_policy():
    from camera_tools.probe import image_error

    frame = SimpleNamespace(width=3, height=2, encoding='mono8', step=3, data=bytes(6))
    assert 'encoding' in image_error(frame, depth=False)
    assert 'encoding' in image_error(frame, depth=True, allow_mono8=True)
    assert image_error(frame, depth=False, allow_mono8=True) is None
    frame.step = 2
    assert 'stride' in image_error(frame, depth=False, allow_mono8=True)


def test_probe_brackets_images_with_calibration_without_skipping_bad_frames(monkeypatch):
    from unittest.mock import Mock

    from camera_tools import probe

    node = Mock(
        depth_required=True,
        images=[],
        depth_images=[],
        calibrations=[],
        depth_calibrations=[],
        errors=[],
        rgb_drain_timed_out=False,
        depth_drain_timed_out=False,
    )
    now = [0.0]
    monkeypatch.setattr(probe, 'time', SimpleNamespace(monotonic=lambda: now[0]))
    monkeypatch.setattr(probe.rclpy, 'ok', lambda: True)

    def spin(node, timeout_sec):
        now[0] += timeout_sec
        if not node.calibrations:
            node.create_subscription.assert_not_called()
            node.calibrations.append((1_000_000_000, 640, 480))
            node.depth_calibrations.append((1_000_000_000, 320, 240))
        elif node.create_subscription.call_count == 0:
            if len(node.calibrations) == 1:
                node.calibrations.append((1_200_000_000, 640, 480))
                node.depth_calibrations.append((1_200_000_000, 320, 240))
        elif not node.images:
            assert node.create_subscription.call_count == 2
            assert len(node.calibrations) == 2
            assert now[0] >= 0.7
            node.images.extend([(1_000_000_000, 640, 480), (1_400_000_000, 640, 480)])
            node.depth_images.extend([(1_000_000_000, 320, 240), (1_400_000_000, 320, 240)])
        else:
            assert node.destroy_subscription.call_count == 2
            node.calibrations.append((1_400_000_000, 640, 480))
            node.depth_calibrations.append((1_400_000_000, 320, 240))

    monkeypatch.setattr(probe.rclpy, 'spin_once', spin)
    probe.observe(node, 0.1)
    assert node.errors == []
    assert node.rgb_drain_timed_out is False
    assert node.depth_drain_timed_out is False
    for images, infos in ((node.images, node.calibrations), (node.depth_images, node.depth_calibrations)):
        assert len(images) == 2 and unmatched_frames(images, infos) == 0
        assert unmatched_frames(images, infos[1:]) == 1
        assert unmatched_frames(images, infos[:-1]) == 1
        assert unmatched_frames([*images, (1_300_000_000, 640, 480)], infos) == 1
        assert unmatched_frames([*images, (1_400_000_000, 1, 1)], infos) == 1


def test_probe_reports_readiness_and_drain_timeouts(monkeypatch):
    from unittest.mock import Mock

    from camera_tools import probe

    now = [0.0]
    monkeypatch.setattr(probe, 'time', SimpleNamespace(monotonic=lambda: now[0]))
    monkeypatch.setattr(probe.rclpy, 'ok', lambda: True)
    monkeypatch.setattr(probe.rclpy, 'spin_once', lambda _node, timeout_sec: now.__setitem__(0, now[0] + timeout_sec))

    # Missing calibration aborts before opening Image subscriptions.
    missing = Mock(depth_required=True, images=[], depth_images=[], calibrations=[], depth_calibrations=[], errors=[])
    probe.observe(missing, 0.5)
    assert now[0] == probe.CALIBRATION_READY_TIMEOUT_S == 5.0
    missing.create_subscription.assert_not_called()
    assert missing.errors == ['RGB calibration readiness timed out', 'depth calibration readiness timed out']

    # Calibration present initially but never catches up to trailing image -> drain_timed_out flags set.
    now[0] = 0.0
    stalled = Mock(
        depth_required=True,
        images=[(1_500_000_000, 640, 480)],
        depth_images=[(1_500_000_000, 320, 240)],
        calibrations=[(1_000_000_000, 640, 480)],
        depth_calibrations=[(1_000_000_000, 320, 240)],
        errors=[],
    )
    probe.observe(stalled, 0.1)
    assert stalled.rgb_drain_timed_out is True
    assert stalled.depth_drain_timed_out is True
