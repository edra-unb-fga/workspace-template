from types import SimpleNamespace

from camera_tools.probe import calibration_error, unmatched_frames


def test_camera_info_must_match_dimensions_and_image_time():
    assert unmatched_frames([(1.0, 640, 480)], [(1.01, 640, 480)]) == 0
    assert unmatched_frames([(1.0, 640, 480)], [(1.1, 640, 480)]) == 1
    assert unmatched_frames([(1.0, 640, 480)], [(1.0, 1280, 720)]) == 1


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

    node = Mock(depth_required=True, images=[], depth_images=[], calibrations=[], depth_calibrations=[])
    now = [0.0]
    monkeypatch.setattr(probe, 'time', SimpleNamespace(monotonic=lambda: now[0]))
    monkeypatch.setattr(probe.rclpy, 'ok', lambda: True)

    def spin(node, timeout_sec):
        now[0] += timeout_sec
        if not node.calibrations:
            node.create_subscription.assert_not_called()
            node.calibrations.append((1.0, 640, 480))
            node.depth_calibrations.append((1.0, 320, 240))
        elif node.create_subscription.call_count == 0:
            if len(node.calibrations) == 1:
                node.calibrations.append((1.2, 640, 480))
                node.depth_calibrations.append((1.2, 320, 240))
        elif not node.images:
            assert node.create_subscription.call_count == 2
            assert len(node.calibrations) == 2
            assert now[0] >= 0.7
            node.images.extend([(1.0, 640, 480), (1.4, 640, 480)])
            node.depth_images.extend([(1.0, 320, 240), (1.4, 320, 240)])
        else:
            assert node.destroy_subscription.call_count == 2
            node.calibrations.append((1.4, 640, 480))
            node.depth_calibrations.append((1.4, 320, 240))

    monkeypatch.setattr(probe.rclpy, 'spin_once', spin)
    probe.observe(node, 0.1)
    for images, infos in ((node.images, node.calibrations), (node.depth_images, node.depth_calibrations)):
        assert len(images) == 2 and unmatched_frames(images, infos) == 0
        assert unmatched_frames(images, infos[1:]) == 1
        assert unmatched_frames(images, infos[:-1]) == 1
        assert unmatched_frames([*images, (1.3, 640, 480)], infos) == 1
        assert unmatched_frames([*images, (1.4, 1, 1)], infos) == 1
