"""Qualify ROS serialization and stale-image handling, not just cv2 imports."""
import sys
import time
from pathlib import Path

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import Image

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/aruco_perception'))
from aruco_perception.node import ArucoNode


def test_diagnostics_serialize_and_stale_input_is_rejected():
    rclpy.init(domain_id=171)
    node = ArucoNode()
    observer = rclpy.create_node('perception_test_observer')
    received = []
    observer.create_subscription(DiagnosticArray, '/diagnostics', received.append, 10)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(observer)
    try:
        image = Image()
        image.header.stamp = rclpy.time.Time(nanoseconds=node.get_clock().now().nanoseconds-10**9).to_msg()
        node.process(image, [])
        assert node.state == 'stale'
        assert node.count == 0
        deadline = time.monotonic()+3
        while not received and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.1)
        assert received
        status = received[-1].status[0]
        assert status.level == DiagnosticStatus.WARN
        assert status.message == 'stale'
    finally:
        executor.shutdown()
        observer.destroy_node()
        node.destroy_node()
        rclpy.shutdown()


def test_duplicate_target_identity_publishes_no_pose():
    import cv2
    import numpy as np
    from sensor_msgs.msg import CameraInfo
    from unittest.mock import Mock
    rclpy.init(domain_id=172)
    node=ArucoNode()
    try:
        code=cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50),7,200)
        canvas=np.full((500,800),255,dtype=np.uint8)
        canvas[100:300,100:300]=code
        canvas[100:300,450:650]=code
        image=node.bridge.cv2_to_imgmsg(canvas,encoding='mono8')
        image.header.frame_id='camera_optical_frame'
        image.header.stamp=node.get_clock().now().to_msg()
        info=CameraInfo(header=image.header,width=800,height=500,k=[500.,0.,400.,0.,500.,250.,0.,0.,1.])
        node.optical=Mock();node.body=Mock();node.markers=Mock()
        node.process(image,[info])
        assert node.state=='ambiguous_identity' and node.count==0
        assert not node.optical.publish.call_args.args[0].detections
        assert not node.body.publish.call_args.args[0].detections
    finally:
        node.destroy_node();rclpy.shutdown()
