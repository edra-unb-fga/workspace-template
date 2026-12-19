"""Qualify ROS serialization and stale-image handling, not just cv2 imports."""
import sys
import time
from pathlib import Path

import pytest
import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import Image

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/camera_tools'))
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


def test_wrong_optical_frame_is_rejected_even_when_info_matches():
    import numpy as np
    from sensor_msgs.msg import CameraInfo
    from unittest.mock import Mock

    rclpy.init(domain_id=178)
    node = ArucoNode()
    try:
        image = node.bridge.cv2_to_imgmsg(np.full((240, 320), 255, dtype=np.uint8), encoding='mono8')
        image.header.frame_id = 'base_link'
        image.header.stamp = node.get_clock().now().to_msg()
        info = CameraInfo(header=image.header, width=320, height=240, k=[400., 0., 160., 0., 400., 120., 0., 0., 1.])
        node.tf.lookup_transform = Mock()
        node.optical = Mock(); node.body = Mock(); node.markers = Mock()
        node.process(image, [info])
        assert node.state == 'unexpected_frame'
        assert node.count == 0
        node.tf.lookup_transform.assert_not_called()
        node.optical.publish.assert_not_called()
        node.body.publish.assert_not_called()
        node.markers.publish.assert_not_called()
    finally:
        node.destroy_node(); rclpy.shutdown()


@pytest.mark.parametrize('k_vals', [
    [400., 0., 450., 0., 400., 120., 0., 0., 1.],
    [400., 0., 160., 0., 400., 120., 1., 0., 1.],
    [400., 0., 160., 0., 400., 120., 0., 0., 2.],
    [-400., 0., 160., 0., 400., 120., 0., 0., 1.],
    [400., 0., float('nan'), 0., 400., 120., 0., 0., 1.],
])
def test_malformed_calibration_is_rejected(k_vals):
    import numpy as np
    from sensor_msgs.msg import CameraInfo
    from unittest.mock import Mock

    rclpy.init(domain_id=179)
    node = ArucoNode()
    try:
        image = node.bridge.cv2_to_imgmsg(np.full((240, 320), 255, dtype=np.uint8), encoding='mono8')
        image.header.frame_id = 'camera_optical_frame'
        image.header.stamp = node.get_clock().now().to_msg()
        info = CameraInfo(header=image.header, width=320, height=240, k=k_vals, d=[0.] * 5)
        node.optical = Mock(); node.body = Mock(); node.markers = Mock()
        node.process(image, [info])
        assert node.state == 'invalid_calibration'
        assert node.count == 0
        node.optical.publish.assert_not_called()
        node.body.publish.assert_not_called()
    finally:
        node.destroy_node(); rclpy.shutdown()


def test_nonidentity_mount_transform_publishes_expected_body_pose():
    import cv2
    import numpy as np
    import yaml
    from geometry_msgs.msg import TransformStamped
    from sensor_msgs.msg import CameraInfo
    from unittest.mock import Mock
    from aruco_perception.geometry import object_corners

    cameras = yaml.safe_load((Path(__file__).resolve().parents[1] / 'src/reference_missions/config/cameras.yaml').read_text())
    mount = cameras['gz_x500_mono_cam_down']

    rclpy.init(domain_id=180)
    node = ArucoNode()
    try:
        width, height = 640, 480
        k = np.array([[600., 0., 320.], [0., 600., 240.], [0., 0., 1.]])
        dist = np.zeros(5)
        # Place simulated marker squarely in view along downward optical +Z with non-identity pose.
        rvec_opt = np.array([np.pi, 0.15, 0.5])
        tvec_opt = np.array([0.0, 0.0, 2.0])
        marker_img = cv2.aruco.generateImageMarker(
            cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), 7, 200
        )
        padded = np.full((280, 280), 255, dtype=np.uint8)
        padded[40:240, 40:240] = marker_img
        projected = cv2.projectPoints(object_corners(.5), rvec_opt, tvec_opt, k, dist)[0].reshape(4, 2)
        src_pts = np.array([[40., 40.], [240., 40.], [240., 240.], [40., 240.]], dtype=np.float32)
        homography = cv2.getPerspectiveTransform(src_pts, projected.astype(np.float32))
        canvas = cv2.warpPerspective(padded, homography, (width, height), flags=cv2.INTER_LINEAR, borderValue=255)

        image = node.bridge.cv2_to_imgmsg(canvas, encoding='mono8')
        image.header.frame_id = 'camera_optical_frame'
        image.header.stamp = node.get_clock().now().to_msg()
        info = CameraInfo(header=image.header, width=width, height=height, k=k.flatten().tolist(), d=[0.] * 5)

        tf = TransformStamped()
        tf.header.frame_id = 'base_link'
        tf.child_frame_id = 'camera_optical_frame'
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = mount['translation']
        tf.transform.rotation.x, tf.transform.rotation.y, tf.transform.rotation.z, tf.transform.rotation.w = mount['rotation_xyzw']
        node.tf.lookup_transform = Mock(return_value=tf)
        node.optical = Mock(); node.body = Mock(); node.markers = Mock()

        node.process(image, [info])
        assert node.state == 'observed'
        assert node.count == 1
        body_det = node.body.publish.call_args.args[0].detections[0]
        pose = body_det.bbox.center
        assert np.isclose(pose.position.x, 0.0, atol=0.05)
        assert np.isclose(pose.position.y, 0.0, atol=0.05)
        assert np.isclose(pose.position.z, -2.14, atol=0.05)

        qx, qy, qz, qw = mount['rotation_xyzw']
        r_bo = np.array([
            [1 - 2*(qy*qy + qz*qz), 2*(qx*qy - qz*qw),     2*(qx*qz + qy*qw)],
            [2*(qx*qy + qz*qw),     1 - 2*(qx*qx + qz*qz), 2*(qy*qz - qx*qw)],
            [2*(qx*qz - qy*qw),     2*(qy*qz + qx*qw),     1 - 2*(qx*qx + qy*qy)],
        ])
        px, py, pz, pw = pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w
        r_body_actual = np.array([
            [1 - 2*(py*py + pz*pz), 2*(px*py - pz*pw),     2*(px*pz + py*pw)],
            [2*(px*py + pz*pw),     1 - 2*(px*px + pz*pz), 2*(py*pz - px*pw)],
            [2*(px*pz - py*pw),     2*(py*pz + px*pw),     1 - 2*(px*px + py*py)],
        ])
        r_body_expected = r_bo @ cv2.Rodrigues(rvec_opt)[0]
        angle_err = np.arccos(np.clip((np.trace(r_body_actual.T @ r_body_expected) - 1.0) / 2.0, -1.0, 1.0))
        assert angle_err < 0.05
    finally:
        node.destroy_node(); rclpy.shutdown()


def test_evaluate_aruco_does_not_spawn_ros_gz_bridge():
    import ast

    evaluator = Path(__file__).resolve().parents[1] / 'tools' / 'evaluate_aruco.py'
    text = evaluator.read_text(encoding='utf-8')
    tree = ast.parse(text)
    imported = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            imported.update(alias.name for alias in node.names)
        elif isinstance(node, ast.ImportFrom) and node.module:
            imported.add(node.module)
    assert 'subprocess' not in imported
    assert 'ros_gz_bridge' not in text
    assert 'parameter_bridge' not in text
    assert '/evaluation/vehicle_pose' in text
    assert '/perception/aruco/body' in text
