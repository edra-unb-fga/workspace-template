"""ROS-free validation of image layouts and camera calibration."""

import math


def image_error(msg, *, depth, allow_mono8=False):
    stream = 'depth' if depth else 'RGB'
    encodings = {'32FC1': 4, '16UC1': 2} if depth else {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4}
    if allow_mono8 and not depth:
        encodings['mono8'] = 1
    if msg.encoding not in encodings:
        return f'unexpected {stream} encoding {msg.encoding}'
    if msg.width <= 0 or msg.height <= 0 or msg.step < msg.width * encodings[msg.encoding]:
        return f'invalid {stream} dimensions or row stride'
    if len(msg.data) != msg.step * msg.height:
        return f'invalid {stream} buffer length'
    return None


def calibration_error(msg):
    if (
        msg.width <= 0
        or msg.height <= 0
        or len(msg.k) != 9
        or not all(math.isfinite(x) for x in (*msg.k, *msg.d))
        or msg.k[0] <= 0
        or msg.k[4] <= 0
        or not 0 <= msg.k[2] <= msg.width
        or not 0 <= msg.k[5] <= msg.height
        or msg.k[6] != 0
        or msg.k[7] != 0
        or msg.k[8] != 1
    ):
        return 'invalid camera calibration'
    return None
