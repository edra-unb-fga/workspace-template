"""Qualify ROS serialization and stale-image handling, not just cv2 imports."""

import sys
import threading
import time
from unittest.mock import Mock

import numpy as np
import pytest
import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import TransformStamped
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import TransformException

import edra_pytest

sys.path.insert(0, str(edra_pytest.repo_root() / 'src/camera_tools'))
sys.path.insert(0, str(edra_pytest.repo_root() / 'src/aruco_perception'))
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
        image.header.stamp = rclpy.time.Time(nanoseconds=node.get_clock().now().nanoseconds - 10**9).to_msg()
        node.process(image, [])
        assert node.state == 'stale'
        assert node.count == 0
        deadline = time.monotonic() + 3
        while not received and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.1)
        assert received
        status = received[-1].status[0]
        assert status.level == DiagnosticStatus.WARN
        assert status.message == 'stale'
        assert [(kv.key, kv.value) for kv in status.values][-3:] == [
            ('reprojection_error_px', 'inf'),
            ('visible_marker_ids', ''),
            ('decoded_marker_counts', ''),
        ]
        assert node.last_error == float('inf')
    finally:
        executor.shutdown()
        observer.destroy_node()
        node.destroy_node()
        rclpy.shutdown()


def _mock_outputs(node):
    transform = TransformStamped()
    transform.transform.rotation.w = 1.0
    node.tf.lookup_transform = Mock(return_value=transform)
    node.optical, node.body, node.markers = Mock(), Mock(), Mock()


def test_every_wanted_marker_is_reported_also_with_the_same_id():
    import cv2

    rclpy.init(domain_id=172)
    node = ArucoNode()
    try:
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        canvas = np.full((500, 1200), 255, dtype=np.uint8)
        for left, marker_id in ((100, 7), (450, 7), (800, 8)):
            canvas[100:300, left : left + 200] = cv2.aruco.generateImageMarker(dictionary, marker_id, 200)
        image = node.bridge.cv2_to_imgmsg(canvas, encoding='mono8')
        image.header.frame_id = 'camera_optical_frame'
        k = [500.0, 0.0, 600.0, 0.0, 500.0, 250.0, 0.0, 0.0, 1.0]
        _mock_outputs(node)

        def look():
            image.header.stamp = node.get_clock().now().to_msg()
            node.process(image, [CameraInfo(header=image.header, width=1200, height=500, k=k)])
            found = {}
            for publisher in (node.optical, node.body):
                detections = publisher.publish.call_args.args[0].detections
                # The class is shared; an ID would claim that both are the same object.
                assert [d.id for d in detections] == [''] * len(detections)
                found[publisher] = sorted(
                    (d.results[0].hypothesis.class_id, round(d.results[0].pose.pose.position.x, 1)) for d in detections
                )
            assert found[node.optical] == found[node.body]
            assert len(node.markers.publish.call_args.args[0].markers) == 1 + len(detections)
            return found[node.optical]

        # 200 px at 500 px focal length and 0.5 m: 1.25 m away, so 350 px apart is 0.875 m.
        same = [('DICT_4X4_50:7', -1.0), ('DICT_4X4_50:7', -0.1)]
        assert look() == same
        size = node.body.publish.call_args.args[0].detections[0].bbox.size
        assert (size.x, size.y, size.z) == (0.5, 0.5, 0.0)
        assert node.state == 'observed' and node.count == 1
        assert dict(node.snapshot.extra)['visible_marker_ids'] == '7,7,8'
        node.targets = {7, 8}
        assert look() == [*same, ('DICT_4X4_50:8', 0.7)]
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_target_ids_replace_the_single_target():
    from rclpy.parameter import Parameter

    for overrides, expected in (([], {7}), ([('target_id', 3)], {3}), ([('target_ids', [4, 5])], {4, 5})):
        arguments = [part for name, value in overrides for part in ('-p', f'{name}:={value}')]
        rclpy.init(domain_id=172, args=['--ros-args', *arguments] if arguments else None)
        node = ArucoNode()
        try:
            assert node.targets == expected
            assert node.get_parameter('target_ids').type_ == Parameter.Type.INTEGER_ARRAY
        finally:
            node.destroy_node()
            rclpy.shutdown()


def test_empty_list_of_targets_is_refused():
    rclpy.init(domain_id=172, args=['--ros-args', '-p', 'target_ids:=[]'])
    try:
        with pytest.raises(ValueError, match='target_ids is empty'):
            ArucoNode()
    finally:
        rclpy.shutdown()


def test_corner_error_setting_reaches_the_reported_uncertainty():
    import cv2

    spread = {}
    view = np.pad(
        cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), 7, 200),
        100,
        constant_values=255,
    )
    info = CameraInfo(width=400, height=400, k=[500.0, 0.0, 200.0, 0.0, 500.0, 200.0, 0.0, 0.0, 1.0])
    for value in (None, 1.0, 0.0):
        rclpy.init(domain_id=172, args=None if value is None else ['--ros-args', '-p', f'corner_error_px:={value}'])
        try:
            if value == 0.0:
                with pytest.raises(ValueError, match='corner_error_px'):
                    ArucoNode()
                continue
            node = ArucoNode()
            spread[value] = node.detect(view, info).detections[0].results[0].pose.covariance[35]
            node.destroy_node()
        finally:
            rclpy.shutdown()
    assert spread[1.0] > 4 * spread[None]


def test_marker_without_a_pose_is_named_next_to_a_good_one(monkeypatch):
    import cv2

    from aruco_perception import node as module

    rclpy.init(domain_id=172)
    node = ArucoNode()
    try:
        node.targets = {7, 8}
        good = module.pose_candidates
        monkeypatch.setattr(
            module,
            'pose_candidates',
            lambda c, *rest, **kwargs: good(c, *rest, **kwargs) if c.reshape(4, 2)[:, 0].min() < 300 else [],
        )
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        view = np.full((400, 800), 255, dtype=np.uint8)
        view[100:300, 100:300] = cv2.aruco.generateImageMarker(dictionary, 7, 200)
        view[100:300, 500:700] = cv2.aruco.generateImageMarker(dictionary, 8, 200)
        info = CameraInfo(width=800, height=400, k=[500.0, 0.0, 400.0, 0.0, 500.0, 200.0, 0.0, 0.0, 1.0])
        findings = node.detect(view, info)
        assert [d.results[0].hypothesis.class_id for d in findings.detections] == ['DICT_4X4_50:7']
        assert dict(findings.extra)['rejected_marker_ids'] == '8'
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_stale_result_before_publish_is_dropped():
    from unittest.mock import Mock

    import cv2
    import numpy as np
    from geometry_msgs.msg import TransformStamped
    from sensor_msgs.msg import CameraInfo

    rclpy.init(domain_id=174)
    node = ArucoNode()
    try:
        code = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), 7, 200)
        canvas = np.full((400, 400), 255, dtype=np.uint8)
        canvas[100:300, 100:300] = code
        t0 = 10_000_000_000
        image = node.bridge.cv2_to_imgmsg(canvas, encoding='mono8')
        image.header.frame_id = 'camera_optical_frame'
        image.header.stamp = rclpy.time.Time(nanoseconds=t0).to_msg()
        info = CameraInfo(
            header=image.header, width=400, height=400, k=[500.0, 0.0, 200.0, 0.0, 500.0, 200.0, 0.0, 0.0, 1.0]
        )
        tf = TransformStamped()
        tf.header.frame_id = 'base_link'
        tf.child_frame_id = 'camera_optical_frame'
        tf.transform.rotation.w = 1.0
        node.tf.lookup_transform = Mock(return_value=tf)
        clocks = [
            rclpy.time.Time(nanoseconds=t0 + 10_000_000),
            rclpy.time.Time(nanoseconds=t0 + 2_000_000_000),
            rclpy.time.Time(nanoseconds=t0 + 2_000_000_000),
            rclpy.time.Time(nanoseconds=t0 + 2_000_000_000),
        ]
        node.get_clock = Mock(return_value=Mock(now=Mock(side_effect=clocks)))
        node.optical = Mock()
        node.body = Mock()
        node.markers = Mock()
        node.diagnostics = Mock()
        node.process(image, [info])
        assert node.state == 'stale_result'
        assert node.stale_results == 1
        assert node.count == 0
        node.optical.publish.assert_not_called()
        node.body.publish.assert_not_called()
        node.markers.publish.assert_not_called()
        node.last_wall = time.monotonic()
        node.health()
        diag = node.diagnostics.publish.call_args.args[0].status[0]
        assert diag.message == 'stale_result'
        assert {kv.key: kv.value for kv in diag.values}['stale_results'] == '1'
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_wrong_optical_frame_is_rejected_even_when_info_matches():
    from unittest.mock import Mock

    import numpy as np
    from sensor_msgs.msg import CameraInfo

    rclpy.init(domain_id=178)
    node = ArucoNode()
    try:
        image = node.bridge.cv2_to_imgmsg(np.full((240, 320), 255, dtype=np.uint8), encoding='mono8')
        image.header.frame_id = 'base_link'
        image.header.stamp = node.get_clock().now().to_msg()
        info = CameraInfo(
            header=image.header, width=320, height=240, k=[400.0, 0.0, 160.0, 0.0, 400.0, 120.0, 0.0, 0.0, 1.0]
        )
        node.tf.lookup_transform = Mock()
        node.optical = Mock()
        node.body = Mock()
        node.markers = Mock()
        node.process(image, [info])
        assert node.state == 'unexpected_frame'
        assert node.count == 0
        node.tf.lookup_transform.assert_not_called()
        node.optical.publish.assert_not_called()
        node.body.publish.assert_not_called()
        node.markers.publish.assert_not_called()
    finally:
        node.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize(
    'k_vals',
    [
        [400.0, 0.0, 450.0, 0.0, 400.0, 120.0, 0.0, 0.0, 1.0],
        [400.0, 0.0, 160.0, 0.0, 400.0, 120.0, 1.0, 0.0, 1.0],
        [400.0, 0.0, 160.0, 0.0, 400.0, 120.0, 0.0, 0.0, 2.0],
        [-400.0, 0.0, 160.0, 0.0, 400.0, 120.0, 0.0, 0.0, 1.0],
        [400.0, 0.0, float('nan'), 0.0, 400.0, 120.0, 0.0, 0.0, 1.0],
    ],
)
def test_malformed_calibration_is_rejected(k_vals):
    from unittest.mock import Mock

    import numpy as np
    from sensor_msgs.msg import CameraInfo

    rclpy.init(domain_id=179)
    node = ArucoNode()
    try:
        image = node.bridge.cv2_to_imgmsg(np.full((240, 320), 255, dtype=np.uint8), encoding='mono8')
        image.header.frame_id = 'camera_optical_frame'
        image.header.stamp = node.get_clock().now().to_msg()
        info = CameraInfo(header=image.header, width=320, height=240, k=k_vals, d=[0.0] * 5)
        node.optical = Mock()
        node.body = Mock()
        node.markers = Mock()
        node.process(image, [info])
        assert node.state == 'invalid_calibration'
        assert node.count == 0
        node.optical.publish.assert_not_called()
        node.body.publish.assert_not_called()
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_nonidentity_mount_transform_publishes_expected_body_pose():
    from unittest.mock import Mock

    import cv2
    import numpy as np
    from geometry_msgs.msg import TransformStamped
    from sensor_msgs.msg import CameraInfo

    from aruco_perception.geometry import object_corners

    # The camera of x500_down.
    mount = {'translation': [0.0, 0.0, -0.14], 'rotation_xyzw': [-0.7071067, 0.7071067, -3.405673e-5, 3.405673e-5]}

    rclpy.init(domain_id=180)
    node = ArucoNode()
    try:
        width, height = 640, 480
        k = np.array([[600.0, 0.0, 320.0], [0.0, 600.0, 240.0], [0.0, 0.0, 1.0]])
        dist = np.zeros(5)
        # Place simulated marker squarely in view along downward optical +Z with non-identity pose.
        rvec_opt = np.array([np.pi, 0.15, 0.5])
        tvec_opt = np.array([0.0, 0.0, 2.0])
        marker_img = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), 7, 200)
        padded = np.full((280, 280), 255, dtype=np.uint8)
        padded[40:240, 40:240] = marker_img
        projected = cv2.projectPoints(object_corners(0.5), rvec_opt, tvec_opt, k, dist)[0].reshape(4, 2)
        src_pts = np.array([[40.0, 40.0], [240.0, 40.0], [240.0, 240.0], [40.0, 240.0]], dtype=np.float32)
        homography = cv2.getPerspectiveTransform(src_pts, projected.astype(np.float32))
        canvas = cv2.warpPerspective(padded, homography, (width, height), flags=cv2.INTER_LINEAR, borderValue=255)

        image = node.bridge.cv2_to_imgmsg(canvas, encoding='mono8')
        image.header.frame_id = 'camera_optical_frame'
        image.header.stamp = node.get_clock().now().to_msg()
        info = CameraInfo(header=image.header, width=width, height=height, k=k.flatten().tolist(), d=[0.0] * 5)

        tf = TransformStamped()
        tf.header.frame_id = 'base_link'
        tf.child_frame_id = 'camera_optical_frame'
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = mount['translation']
        tf.transform.rotation.x, tf.transform.rotation.y, tf.transform.rotation.z, tf.transform.rotation.w = mount[
            'rotation_xyzw'
        ]
        node.tf.lookup_transform = Mock(return_value=tf)
        node.optical = Mock()
        node.body = Mock()
        node.markers = Mock()

        node.process(image, [info])
        assert node.state == 'observed'
        assert node.count == 1
        body_det = node.body.publish.call_args.args[0].detections[0]
        pose = body_det.bbox.center
        assert np.isclose(pose.position.x, 0.0, atol=0.05)
        assert np.isclose(pose.position.y, 0.0, atol=0.05)
        assert np.isclose(pose.position.z, -2.14, atol=0.05)

        qx, qy, qz, qw = mount['rotation_xyzw']
        r_bo = np.array(
            [
                [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
                [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
                [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)],
            ]
        )
        px, py, pz, pw = pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w
        r_body_actual = np.array(
            [
                [1 - 2 * (py * py + pz * pz), 2 * (px * py - pz * pw), 2 * (px * pz + py * pw)],
                [2 * (px * py + pz * pw), 1 - 2 * (px * px + pz * pz), 2 * (py * pz - px * pw)],
                [2 * (px * pz - py * pw), 2 * (py * pz + px * pw), 1 - 2 * (px * px + py * py)],
            ]
        )
        r_body_expected = r_bo @ cv2.Rodrigues(rvec_opt)[0]
        angle_err = np.arccos(np.clip((np.trace(r_body_actual.T @ r_body_expected) - 1.0) / 2.0, -1.0, 1.0))
        assert angle_err < 0.05
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_evaluate_aruco_does_not_spawn_ros_gz_bridge():
    import ast

    evaluator = edra_pytest.repo_root() / 'tools' / 'evaluate_aruco.py'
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


@pytest.fixture
def observer_frame(monkeypatch):
    """Control the clocks and pose solver while exercising real ROS frame conversion."""
    rclpy.init(domain_id=173)
    node = ArucoNode()
    try:
        now = rclpy.time.Time(seconds=10)
        node.get_clock = Mock(return_value=Mock(now=Mock(return_value=now)))
        wall = Mock()
        wall.monotonic.return_value = node.last_wall
        monkeypatch.setattr('camera_tools.detector.time', wall)
        image = node.bridge.cv2_to_imgmsg(np.zeros((40, 40), dtype=np.uint8), encoding='mono8')
        image.header.frame_id = node.optical_frame
        image.header.stamp = now.to_msg()
        info = CameraInfo(header=image.header, width=40, height=40, k=[40.0, 0.0, 20.0, 0.0, 40.0, 20.0, 0.0, 0.0, 1.0])
        node.detector = Mock()
        node.detector.detectMarkers.return_value = ([None], np.array([[7]]), None)
        candidates = [(0.25, np.zeros(3), np.array([0.0, 0.0, 2.0]))]
        monkeypatch.setattr('aruco_perception.node.pose_candidates', Mock(return_value=candidates))
        transform = TransformStamped()
        transform.transform.rotation.w = 1.0
        node.tf.lookup_transform = Mock(return_value=transform)
        node.optical, node.body, node.markers, node.diagnostics = Mock(), Mock(), Mock(), Mock()
        yield node, image, info, wall
    finally:
        if not node.latest.is_closed:
            node.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize(
    'rejection',
    [
        'unexpected_frame',
        'camera_info_mismatch',
        'invalid_calibration',
        'unsupported_distortion',
        'stale',
    ],
)
def test_rejected_frame_does_not_refresh_accepted_stamp(observer_frame, rejection):
    node, image, info, wall = observer_frame
    node.process(image, [info])
    assert node.last_stamp == 10**10
    image.header.stamp = rclpy.time.Time(seconds=11).to_msg()
    node.get_clock().now.return_value = rclpy.time.Time(seconds=11)
    infos = [info]
    if rejection == 'unexpected_frame':
        image.header.frame_id = 'wrong'
    elif rejection == 'camera_info_mismatch':
        infos = []
    elif rejection == 'invalid_calibration':
        info.k[0] = 0.0
    elif rejection == 'unsupported_distortion':
        info.distortion_model = 'unknown'
    elif rejection == 'stale':
        node.get_clock().now.return_value = rclpy.time.Time(seconds=12)
    wall.monotonic.return_value += 0.1
    node.process(image, infos)
    assert node.state == rejection and node.count == 1
    assert node.last_stamp == 10**10
    node.health()
    status = node.diagnostics.publish.call_args.args[0].status[0]
    assert status.message == 'stale' and status.level == DiagnosticStatus.WARN
    assert float({v.key: v.value for v in status.values}['frame_age_s']) >= 1.0


@pytest.mark.parametrize('clock', ['sim', 'wall'])
def test_clock_rewind_is_stale_in_health_and_process(observer_frame, clock):
    node, image, info, wall = observer_frame
    node.process(image, [info])
    assert node.state == 'observed'
    if clock == 'sim':
        node.get_clock().now.return_value = rclpy.time.Time(seconds=9)
    else:
        wall.monotonic.return_value -= 0.1
    node.health()
    status = node.diagnostics.publish.call_args.args[0].status[0]
    assert status.message == 'stale' and status.level == DiagnosticStatus.WARN
    node.process(image, [info], received_wall_s=node.last_wall)
    assert node.state == 'stale' and node.count == 1
    node.body.publish.assert_called_once()


@pytest.mark.parametrize('sim_elapsed', [0.0, 0.15])
def test_wall_time_expiry_during_inference_drops_result(observer_frame, sim_elapsed):
    node, image, info, wall = observer_frame

    def slow_detection(frame):
        wall.monotonic.return_value += 0.6
        node.get_clock().now.return_value = rclpy.time.Time(seconds=10 + sim_elapsed)
        return node.detector.detectMarkers.return_value

    node.detector.detectMarkers.side_effect = slow_detection
    node.process(image, [info])
    assert node.state == 'stale_result' and node.stale_results == 1
    assert node.last_stamp == 0 and node.count == 0
    for publisher in (node.optical, node.body, node.markers):
        publisher.publish.assert_not_called()
    node.health()
    assert node.diagnostics.publish.call_args.args[0].status[0].message == 'stale_result'


def test_pending_images_do_not_refresh_an_accepted_pose_while_clock_paused(observer_frame):
    node, image, info, wall = observer_frame
    node.process(image, [info])
    assert node.state == 'observed'
    entered, release = threading.Event(), threading.Event()

    def blocked_detection(frame):
        entered.set()
        assert release.wait(timeout=3)
        return [], None, None

    node.info(info)
    node.detector.detectMarkers.side_effect = blocked_detection
    node.image(image)
    try:
        assert entered.wait(timeout=1)
        wall.monotonic.return_value += 0.75
        node.image(image)
        node.health()
        status = node.diagnostics.publish.call_args.args[0].status[0]
        assert status.message == 'stale' and status.level == DiagnosticStatus.WARN
        assert float({v.key: v.value for v in status.values}['wall_age_s']) == pytest.approx(0.75)
        markers = node.markers.publish.call_args.args[0].markers
        assert len(markers) == 1 and markers[0].action == markers[0].DELETEALL
    finally:
        release.set()


def test_health_sees_only_complete_results_during_tf_lookup(observer_frame):
    from concurrent.futures import ThreadPoolExecutor

    node, image, info, _ = observer_frame
    node.detector.detectMarkers.return_value = ([None], np.array([[8]]), None)
    node.process(image, [info])
    assert node.state == 'missing'
    entered, release = threading.Event(), threading.Event()

    def blocked_lookup(*args, **kwargs):
        entered.set()
        assert release.wait(timeout=3)
        return node.tf.lookup_transform.return_value

    node.detector.detectMarkers.return_value = ([None], np.array([[7]]), None)
    node.tf.lookup_transform.side_effect = blocked_lookup
    image.header.stamp = rclpy.time.Time(seconds=10.25).to_msg()
    node.get_clock().now.return_value = rclpy.time.Time(seconds=10.25)

    def diagnostic():
        node.health()
        status = node.diagnostics.publish.call_args.args[0].status[0]
        values = {kv.key: kv.value for kv in status.values}
        return (
            status.message,
            values['observations'],
            values['visible_marker_ids'],
            float(values['frame_age_s']),
            float(values['reprojection_error_px']),
        )

    with ThreadPoolExecutor(max_workers=1) as executor:
        processing = executor.submit(node.process, image, [info])
        try:
            assert entered.wait(timeout=1)
            assert diagnostic() == ('missing', '0', '8', 0.25, float('inf'))
        finally:
            release.set()
        processing.result(timeout=1)
    assert diagnostic() == ('observed', '1', '7', 0.0, 0.25)


def test_missing_mount_silences_the_body_topic_but_not_the_camera(observer_frame):
    node, image, info, _ = observer_frame
    node.process(image, [info])
    assert node.last_error == 0.25
    assert node.snapshot.extra == (
        ('reprojection_error_px', '0.25'),
        ('visible_marker_ids', '7'),
        ('decoded_marker_counts', '7:1'),
    )
    node.optical.reset_mock()
    node.body.reset_mock()
    node.tf.lookup_transform.side_effect = TransformException('lookup timed out')
    node.process(image, [info])
    assert node.tf.lookup_transform.call_args.kwargs['timeout'].nanoseconds == 100_000_000
    assert node.state == 'tf_unavailable' and node.count == 1
    # It saw the marker, so an empty body array would be a lie.
    assert len(node.optical.publish.call_args.args[0].detections) == 1
    node.body.publish.assert_not_called()
    markers = node.markers.publish.call_args.args[0].markers
    assert len(markers) == 1 and markers[0].action == markers[0].DELETEALL
    # Silence means the same thing when there is nothing to see.
    node.detector.detectMarkers.return_value = ([], None, None)
    node.process(image, [info])
    assert node.state == 'tf_unavailable'
    assert node.optical.publish.call_args.args[0].detections == []
    node.body.publish.assert_not_called()
    node.tf.lookup_transform.side_effect = None
    node.process(image, [info])
    assert node.state == 'missing' and node.body.publish.call_args.args[0].detections == []


def test_missing_after_observation_clears_error(observer_frame):
    node, image, info, _ = observer_frame
    node.process(image, [info])
    assert node.last_error == 0.25
    node.detector.detectMarkers.return_value = ([], None, None)
    node.process(image, [info])
    assert node.state == 'missing' and node.last_error == float('inf')
    assert node.count == 1


def test_cumulative_decode_counts_survive_pose_rejection_stale_result_and_overwrite_between_health_ticks(
    observer_frame, monkeypatch
):
    node, image, info, wall = observer_frame
    # Frame 1: target ID 7 decoded, pose rejected (empty body observation).
    monkeypatch.setattr('aruco_perception.node.pose_candidates', Mock(return_value=[]))
    node.detector.detectMarkers.return_value = ([None], np.array([[7]]), None)
    node.process(image, [info])
    assert node.state == 'pose_rejected' and node.count == 0
    assert not node.body.publish.call_args.args[0].detections

    # Frame 2: distractor ID 8 decoded BEFORE health() runs -> visible_marker_ids overwrites 7,
    # while cumulative decoded_marker_counts preserves 7:1 alongside 8:1.
    node.detector.detectMarkers.return_value = ([None], np.array([[8]]), None)
    node.process(image, [info])
    assert node.state == 'missing'
    node.health()
    values = {kv.key: kv.value for kv in node.diagnostics.publish.call_args.args[0].status[0].values}
    assert values['visible_marker_ids'] == '8'
    assert values['decoded_marker_counts'] == '7:1,8:1'

    # Frame 3: target ID 7 decoded, then expires before publish (stale_result) -> still counted.
    def slow_detect(_frame):
        wall.monotonic.return_value += 0.6
        return ([None], np.array([[7]]), None)

    node.detector.detectMarkers.side_effect = slow_detect
    node.process(image, [info])
    assert node.state == 'stale_result' and node.stale_results == 1
    node.health()
    values = {kv.key: kv.value for kv in node.diagnostics.publish.call_args.args[0].status[0].values}
    assert values['decoded_marker_counts'] == '7:2,8:1'


def test_destroy_during_inference_prevents_publication_after_join_timeout(observer_frame):
    node, image, info, _ = observer_frame
    entered, release = threading.Event(), threading.Event()

    def blocked_detection(frame):
        entered.set()
        assert release.wait(timeout=8)
        return [], None, None

    node.detector.detectMarkers.side_effect = blocked_detection
    node.info(info)
    node.image(image)
    try:
        assert entered.wait(timeout=1)
        node.destroy_node()
        assert node.latest.is_closed and node.worker.is_alive()
    finally:
        release.set()
        node.worker.join(timeout=1)
    assert not node.worker.is_alive()
    for publisher in (node.optical, node.body, node.markers, node.diagnostics):
        publisher.publish.assert_not_called()


def test_bad_stride_cannot_replace_pending_mono8_or_reach_decoder(observer_frame):
    node, image, info, _ = observer_frame
    entered, release = threading.Event(), threading.Event()

    def blocked_detection(frame):
        entered.set()
        assert release.wait(timeout=3)
        return [], None, None

    node.info(info)
    node.detector.detectMarkers.side_effect = blocked_detection
    node.image(image)
    try:
        assert entered.wait(timeout=1)  # The worker decoded the first mono8 image.
        node.image(image)
        bad = Image(header=image.header, width=40, height=40, encoding='rgb8', step=119, data=bytes(119 * 40))
        node.image(bad)
        assert node.latest.dropped_count == 0
        assert node.latest.take(timeout_s=0)[0] is image
        node.health()
        status = node.diagnostics.publish.call_args.args[0].status[0]
        assert status.message == 'rejected: invalid RGB dimensions or row stride'
        assert status.level == DiagnosticStatus.WARN
        node.bridge.imgmsg_to_cv2 = Mock()
        node.process(bad, [info])
        node.bridge.imgmsg_to_cv2.assert_not_called()
        assert node.state == status.message
    finally:
        release.set()


def test_detector_keeps_low_resolution_markers_unambiguous():
    """Without corner refinement, the typical orientation error of these 360p views doubles."""
    import cv2

    from aruco_perception.geometry import object_corners

    rclpy.init(domain_id=181)
    node = ArucoNode()
    try:
        width, height = 640, 360
        focal = (width / 2) / np.tan(1.74 / 2)
        k = np.array([[focal, 0, width / 2], [0, focal, height / 2], [0, 0, 1]], dtype=np.float64)
        info = CameraInfo(width=width, height=height, k=k.flatten().tolist())
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        paper = np.pad(cv2.aruco.generateImageMarker(dictionary, 7, 400), 50, constant_values=255)
        paper_corners = np.float32([[50, 50], [450, 50], [450, 450], [50, 450]])
        rng = np.random.default_rng(7)
        errors = []
        for index in range(40):
            spin = cv2.Rodrigues(np.array([0.0, 0.0, np.deg2rad(index * 9)]))[0]
            tilt = cv2.Rodrigues(rng.normal(0.0, 0.015, size=3))[0]
            truth = tilt @ np.diag([1.0, -1.0, -1.0]) @ spin
            tvec = np.array([rng.uniform(-0.2, 0.2), rng.uniform(-0.15, 0.15), 2.1])
            corners = cv2.projectPoints(object_corners(0.5), cv2.Rodrigues(truth)[0], tvec, k, np.zeros(5))[0]
            warp = cv2.getPerspectiveTransform(paper_corners, np.float32(corners.reshape(4, 2)))
            view = cv2.warpPerspective(paper, warp, (width, height), flags=cv2.INTER_AREA, borderValue=220)
            view = np.clip(view + rng.normal(0.0, 1.5, view.shape), 0, 255).astype(np.uint8)
            findings = node.detect(view, info)
            assert len(findings.detections) == 1 and dict(findings.extra)['visible_marker_ids'] == '7'
            q = findings.detections[0].results[0].pose.pose.orientation
            relative = _matrix(q).T @ truth
            errors.append(np.degrees(np.arccos(np.clip((np.trace(relative) - 1) / 2, -1, 1))))
        assert sum(error < 5.0 for error in errors) >= 38 and np.median(errors) < 2.0, np.round(errors, 1)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def _matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )
