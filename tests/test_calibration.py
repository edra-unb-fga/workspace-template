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
