"""Verify distro OpenCV 4.10, NumPy 2, ArUco, and ROS 2 Lyrical cv_bridge ABI compatibility."""
import numpy as np
from cv_bridge import CvBridge
import cv2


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
