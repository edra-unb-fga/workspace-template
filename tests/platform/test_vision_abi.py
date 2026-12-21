"""Verify distro OpenCV 4.10, NumPy 2, ArUco, and ROS 2 Lyrical cv_bridge ABI compatibility."""

import cv2
import numpy as np
from cv_bridge import CvBridge


def test_opencv_numpy_bridge_color_and_depth():
    assert cv2.__version__.startswith('4.10.')
    assert np.__version__.startswith('2.')
    assert hasattr(cv2, 'aruco')
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    assert dictionary is not None
    bridge = CvBridge()
    rgb = np.arange(90, dtype=np.uint8).reshape(5, 6, 3)
    msg = bridge.cv2_to_imgmsg(rgb, encoding='rgb8')
    assert np.array_equal(bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8'), rgb[:, :, ::-1])
    png = bridge.cv2_to_compressed_imgmsg(rgb, dst_format='png')
    assert np.array_equal(bridge.compressed_imgmsg_to_cv2(png), rgb)
    depth = np.arange(30, dtype=np.float32).reshape(5, 6)
    assert np.array_equal(bridge.imgmsg_to_cv2(bridge.cv2_to_imgmsg(depth, encoding='32FC1')), depth)

    marker = cv2.aruco.generateImageMarker(dictionary, 7, 200)
    canvas = np.full((300, 300), 255, dtype=np.uint8)
    canvas[50:250, 50:250] = marker
    canvas_rgb = cv2.cvtColor(canvas, cv2.COLOR_GRAY2RGB)
    marker_msg = bridge.cv2_to_imgmsg(canvas_rgb, encoding='rgb8')
    detected_bgr = bridge.imgmsg_to_cv2(marker_msg, desired_encoding='bgr8')
    corners, ids, _ = cv2.aruco.ArucoDetector(dictionary).detectMarkers(detected_bgr)
    assert len(corners) == 1
    assert ids is not None and 7 in ids.flatten()
