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


def test_stale_result_before_publish_is_dropped():
    import cv2
    import numpy as np
    from geometry_msgs.msg import TransformStamped
    from sensor_msgs.msg import CameraInfo
    from unittest.mock import Mock
    rclpy.init(domain_id=174)
    node=ArucoNode()
    try:
        code=cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50),7,200)
        canvas=np.full((400,400),255,dtype=np.uint8)
        canvas[100:300,100:300]=code
        t0=10_000_000_000
        image=node.bridge.cv2_to_imgmsg(canvas,encoding='mono8')
        image.header.frame_id='camera_optical_frame'
        image.header.stamp=rclpy.time.Time(nanoseconds=t0).to_msg()
        info=CameraInfo(header=image.header,width=400,height=400,k=[500.,0.,200.,0.,500.,200.,0.,0.,1.])
        tf=TransformStamped()
        tf.header.frame_id='base_link'
        tf.child_frame_id='camera_optical_frame'
        tf.transform.rotation.w=1.0
        node.tf.lookup_transform=Mock(return_value=tf)
        clocks=[
            rclpy.time.Time(nanoseconds=t0+10_000_000),
            rclpy.time.Time(nanoseconds=t0+2_000_000_000),
            rclpy.time.Time(nanoseconds=t0+2_000_000_000),
            rclpy.time.Time(nanoseconds=t0+2_000_000_000),
        ]
        node.get_clock=Mock(return_value=Mock(now=Mock(side_effect=clocks)))
        node.optical=Mock();node.body=Mock();node.markers=Mock();node.diagnostics=Mock()
        node.process(image,[info])
        assert node.state=='stale_result'
        assert node.stale_results==1
        assert node.count==0
        node.optical.publish.assert_not_called()
        node.body.publish.assert_not_called()
        node.markers.publish.assert_not_called()
        node.last_wall=time.monotonic()
        node.health()
        diag=node.diagnostics.publish.call_args.args[0].status[0]
        assert diag.message=='stale_result'
        assert dict((kv.key, kv.value) for kv in diag.values)['stale_results']=='1'
    finally:
        node.destroy_node();rclpy.shutdown()
