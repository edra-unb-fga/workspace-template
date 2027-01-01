"""Every detector follows docs/detections.md, and reports errors as large as the ones it makes."""

import sys
import time
from unittest.mock import Mock

import cv2
import numpy as np
import pytest
import rclpy
from geometry_msgs.msg import Quaternion, TransformStamped
from rclpy.clock import ClockType
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Header

import edra_pytest

sys.path.insert(0, str(edra_pytest.repo_root() / 'src/camera_tools'))
sys.path.insert(0, str(edra_pytest.repo_root() / 'src/aruco_perception'))
from aruco_perception.geometry import _corner_errors, object_corners, pose_candidates, pose_covariance
from aruco_perception.node import ArucoNode
from aruco_perception.spot import SpotNode
from camera_tools.detections import make_detection, orientation_known
from camera_tools.detector import Findings, calibration_for

WIDTH, HEIGHT, FOCAL = 640, 360, 270.0
K = np.array([[FOCAL, 0.0, WIDTH / 2], [0.0, FOCAL, HEIGHT / 2], [0.0, 0.0, 1.0]])
FLAT = np.zeros(5)
CHI2_95 = 7.815  # Three directions.


def marker(rotation, position, rng, size=0.5):
    """Draw a marker the way a camera averages over each pixel."""
    scale = 4
    corners = cv2.projectPoints(object_corners(size), cv2.Rodrigues(rotation)[0], position, K, FLAT)[0]
    corners = corners.reshape(4, 2)
    code = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), 7, 800)
    longest = max(np.linalg.norm(corners - np.roll(corners, 1, axis=0), axis=1))
    side = int(np.clip(1.6 * scale * longest, 60, 1000))
    paper = cv2.resize(np.pad(code, 100, constant_values=255), (side, side), interpolation=cv2.INTER_AREA)
    low, high = 0.1 * side - 0.5, 0.9 * side - 0.5
    source = np.float32([[low, low], [high, low], [high, high], [low, high]])
    warp = cv2.getPerspectiveTransform(source, np.float32((corners + 0.5) * scale - 0.5))
    view = np.full((HEIGHT * scale, WIDTH * scale), 150, dtype=np.uint8)
    cv2.warpPerspective(
        paper, warp, view.shape[::-1], dst=view, flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_TRANSPARENT
    )
    view = cv2.resize(view, (WIDTH, HEIGHT), interpolation=cv2.INTER_AREA).astype(np.float64)
    return np.clip(view + rng.normal(0.0, 2.0, view.shape), 0, 255).astype(np.uint8)


def spot(rng, position, tilt, diameter=0.3):
    angles = np.linspace(0, 2 * np.pi, 90, endpoint=False)
    disc = diameter / 2 * np.stack([np.cos(angles), np.sin(angles), np.zeros(90)], axis=1)
    outline = cv2.projectPoints(disc, tilt, position, K, FLAT)[0]
    view = np.full((HEIGHT * 4, WIDTH * 4), 100, dtype=np.uint8)
    # fillPoly takes 1/16 pixels here.
    cv2.fillPoly(view, [np.round(((outline + 0.5) * 4 - 0.5) * 16).astype(np.int32)], 255, shift=4)
    view = cv2.resize(view, (WIDTH, HEIGHT), interpolation=cv2.INTER_AREA).astype(np.float64)
    return np.clip(view + rng.normal(0.0, 2.0, view.shape), 0, 255).astype(np.uint8)


def facing(tilt_deg, direction, spin):
    axis = np.array([np.cos(direction), np.sin(direction), 0.0])
    turn = cv2.Rodrigues(axis * np.deg2rad(tilt_deg))[0]
    return turn @ np.diag([1.0, -1.0, -1.0]) @ cv2.Rodrigues(np.array([0.0, 0.0, spin]))[0]


@pytest.mark.parametrize('simulated', [True, False])
def test_timer_clock(simulated):
    rclpy.init(domain_id=175, args=['--ros-args', '-p', f'use_sim_time:={str(simulated).lower()}'])
    node = ArucoNode()
    try:
        expected = ClockType.ROS_TIME if simulated else ClockType.STEADY_TIME
        assert {timer.clock.clock_type for timer in node.timers} == {expected}
    finally:
        node.destroy_node()
        rclpy.shutdown()


@pytest.fixture(params=[ArucoNode, SpotNode])
def detector(request):
    rclpy.init(domain_id=175)
    node = request.param()
    transform = TransformStamped()
    transform.transform.rotation.w = 1.0
    node.tf.lookup_transform = Mock(return_value=transform)
    node.optical, node.body = Mock(), Mock()
    yield node
    node.destroy_node()
    rclpy.shutdown()


def test_empty_means_looked_and_silence_means_did_not_look(detector):
    rng = np.random.default_rng(3)
    where = np.array([0.2, -0.1, 2.0])
    if isinstance(detector, ArucoNode):
        target = marker(facing(20, 0.5, 1.0), where, rng)
    else:
        target = spot(rng, where, np.array([0.3, 0.0, 0.0]))

    def look(view, with_info=True, info_age_ns=0):
        detector.optical.reset_mock()
        detector.body.reset_mock()
        image = detector.bridge.cv2_to_imgmsg(view, encoding='mono8')
        image.header.frame_id = 'camera_optical_frame'
        image.header.stamp = detector.get_clock().now().to_msg()
        info = CameraInfo(width=WIDTH, height=HEIGHT, k=K.flatten().tolist())
        info.header.frame_id = image.header.frame_id
        taken = rclpy.time.Time.from_msg(image.header.stamp).nanoseconds
        info.header.stamp = rclpy.time.Time(nanoseconds=taken - info_age_ns).to_msg()
        detector.process(image, [info] if with_info else [])
        assert detector.optical.publish.call_count == detector.body.publish.call_count
        if not detector.optical.publish.called:
            return None
        result = detector.optical.publish.call_args.args[0]
        body = detector.body.publish.call_args.args[0]
        assert result.header == image.header and body.header.stamp == image.header.stamp
        assert body.header.frame_id == 'base_link' and len(body.detections) == len(result.detections)
        assert all(d.header == image.header for d in result.detections)
        return result.detections

    assert look(target, with_info=False) is None and detector.state == 'camera_info_mismatch'
    assert look(target, info_age_ns=1_100_000_000) is None and detector.state == 'camera_info_mismatch'
    assert len(look(target, info_age_ns=900_000_000)) == 1 and detector.state == 'observed'
    assert look(np.full_like(target, 150)) == [] and detector.state == 'missing'
    detections = look(target)
    assert len(detections) == 1 and detector.state == 'observed'
    assert orientation_known(detections[0]) == isinstance(detector, ArucoNode)
    position = detections[0].results[0].pose.pose.position
    assert np.allclose([position.x, position.y, position.z], where, atol=0.05)


def _info(at_ms, focal=400.0, **fields):
    k = [focal, 0.0, 320.0, 0.0, focal, 240.0, 0.0, 0.0, 1.0]
    header = Header(frame_id='camera', stamp=rclpy.time.Time(nanoseconds=at_ms * 1_000_000).to_msg())
    return CameraInfo(**{'header': header, 'width': 640, 'height': 480, 'k': k, 'd': [0.1, 0.0, 0.0, 0.0]} | fields)


def test_a_late_calibration_is_replaced_by_the_newest_one_until_it_differs():
    image = Image(header=_info(5000).header, width=640, height=480)
    before = [_info(4900), _info(4933), _info(4966)]
    assert calibration_for(image, before) == (before[2], '')
    own = _info(5000, focal=500.0)
    assert calibration_for(image, [*before, own]) == (own, '')  # its own always counts
    for change in (
        {'focal': 500.0},
        {'d': [0.2, 0.0, 0.0, 0.0]},
        {'distortion_model': 'equidistant'},
        {'binning_x': 2},
    ):
        assert calibration_for(image, [*before, _info(4990, **change)]) == (None, 'camera_info_changed')
    too_old_to_count = _info(3900, focal=500.0)
    assert calibration_for(image, [too_old_to_count, *before]) == (before[2], '')
    for other in (_info(3900), _info(4990, width=320), _info(4990, header=Header(stamp=image.header.stamp))):
        assert calibration_for(image, [other]) == (None, 'camera_info_mismatch')


def test_image_that_cannot_be_judged_stays_unanswered(detector):
    detector.detect = Mock(side_effect=ValueError('cannot judge'))
    image = detector.bridge.cv2_to_imgmsg(np.zeros((HEIGHT, WIDTH), dtype=np.uint8), encoding='mono8')
    image.header.frame_id = 'camera_optical_frame'
    image.header.stamp = detector.get_clock().now().to_msg()
    detector.info(CameraInfo(header=image.header, width=WIDTH, height=HEIGHT, k=K.flatten().tolist()))
    detector.image(image)  # Through the worker, as in a running node.
    deadline = time.monotonic() + 5
    while not detector.state.startswith('rejected') and time.monotonic() < deadline:
        time.sleep(0.01)
    assert detector.state == 'rejected: cannot judge'
    detector.optical.publish.assert_not_called()
    detector.body.publish.assert_not_called()


def _set(target, path, value):
    *parents, last = path.split('.')
    for name in parents:
        target = target[int(name)] if name.isdigit() else getattr(target, name)
    setattr(target, last, value)


@pytest.mark.parametrize(
    'path, value, reason',
    [
        ('results', [], 'needs a class'),
        ('results.0.hypothesis.class_id', '', 'needs a class'),
        ('results.0.hypothesis.score', 0.0, 'score'),
        ('results.0.pose.covariance', [0.0] * 36, 'positive'),
        ('results.0.pose.covariance', np.eye(6).flatten().tolist(), 'infinite variance'),
        ('results.0.pose.pose.orientation', Quaternion(x=0.0, y=0.0, z=0.0, w=0.0), 'unit quaternion'),
        ('results.0.pose.pose.position.x', float('nan'), 'position'),
        ('bbox.center.position.x', 9.0, 'bbox'),
        ('bbox.size.x', -1.0, 'size'),
        ('id', '7', 'id'),
    ],
)
def test_wrong_detection_is_not_published_by_any_detector(detector, path, value, reason):
    """A detector can fill the message itself, without make_detection()."""
    good, wrong = (make_detection('pad', 0.7, [0.1, 0.2, 2.0], np.eye(3) * 0.01) for _ in range(2))
    _set(wrong, path, value)
    detector.detect = Mock(return_value=Findings([good, wrong]))
    image = detector.bridge.cv2_to_imgmsg(np.zeros((HEIGHT, WIDTH), dtype=np.uint8), encoding='mono8')
    image.header.frame_id = 'camera_optical_frame'
    image.header.stamp = detector.get_clock().now().to_msg()
    info = CameraInfo(header=image.header, width=WIDTH, height=HEIGHT, k=K.flatten().tolist())
    with pytest.raises(ValueError, match=f'detection 2: .*{reason}'):
        detector.process(image, [info])
    detector.optical.publish.assert_not_called()
    detector.body.publish.assert_not_called()


def test_spot_is_round_and_a_bad_outline_does_not_hide_it():
    rng = np.random.default_rng(5)
    info = CameraInfo(width=WIDTH, height=HEIGHT, k=K.flatten().tolist())
    rclpy.init(domain_id=176)
    node = SpotNode()
    try:

        def seen(view):
            return len(node.detect(view, info).detections)

        # The white paper of a marker is a bright square, at any size and angle.
        for depth in (1.0, 2.0, 4.0):
            for spin in (0.0, 0.4, 0.8):
                assert seen(marker(facing(10, 0.5, spin), np.array([0.1, 0.0, depth]), rng)) == 0
        disc = spot(rng, np.array([0.3, 0.1, 2.0]), np.array([0.3, 0.0, 0.0]))
        assert seen(disc) == 1
        cv2.line(disc, (209, 117), (246, 135), 255, 1)
        assert seen(disc) == 1
        # Half of a spot at the edge of the image would be taken for a smaller one.
        assert seen(spot(rng, np.array([2.37, 0.0, 2.0]), np.zeros(3))) == 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


def _errors(node, views):
    """Squared position error in units of the reported uncertainty, and that uncertainty in metres."""
    info = CameraInfo(width=WIDTH, height=HEIGHT, k=K.flatten().tolist())
    for view, rotation, truth in views:
        detections = node.detect(view, info).detections
        if not detections:
            continue
        pose = detections[0].results[0].pose
        covariance = np.reshape(pose.covariance, (6, 6))
        p, q = pose.pose.position, pose.pose.orientation
        error = truth - np.array([p.x, p.y, p.z])
        position = error @ np.linalg.solve(covariance[:3, :3], error)
        turn = np.nan
        if rotation is not None:
            vector = 2 * np.arccos(np.clip(q.w, -1, 1)) * np.array([q.x, q.y, q.z])
            vector /= max(np.linalg.norm([q.x, q.y, q.z]), 1e-12)
            error = cv2.Rodrigues(rotation @ cv2.Rodrigues(vector)[0].T)[0].reshape(3)
            turn = error @ np.linalg.solve(covariance[3:, 3:], error)
        yield position, turn, np.sqrt(np.trace(covariance[:3, :3]))


@pytest.mark.parametrize('distance', [1.2, 4.5])
@pytest.mark.parametrize('tilt', [(0, 15), (30, 60)])
def test_marker_errors_stay_inside_the_reported_uncertainty(distance, tilt):
    rng = np.random.default_rng(11)
    rclpy.init(domain_id=176)
    node = ArucoNode()
    try:
        views = []
        for _ in range(60):
            rotation = facing(rng.uniform(*tilt), *rng.uniform(0, 2 * np.pi, 2))
            position = np.array([rng.uniform(-0.2, 0.2), rng.uniform(-0.1, 0.1), 1.0]) * distance
            views.append((marker(rotation, position, rng), rotation, position))
        position, turn, spread = np.array(list(_errors(node, views))).T
    finally:
        node.destroy_node()
        rclpy.shutdown()
    assert len(position) >= 55
    assert np.mean(position <= CHI2_95) >= 0.9 and np.mean(turn <= CHI2_95) >= 0.9
    # Nor is it a huge number that is never wrong.
    assert np.median(spread) < 0.05 * distance and np.median(turn) > CHI2_95 / 1000


@pytest.mark.parametrize('depth', [0.8, 2.0, 4.5])
@pytest.mark.parametrize('tilt', [5, 45, 65])
@pytest.mark.parametrize('inward,shift', [(0.45, 0.0), (0.0, 0.5), (0.45, -0.5)])
def test_errors_that_all_corners_share_stay_inside_the_reported_uncertainty(depth, tilt, inward, shift):
    """Such errors fit a wrong pose perfectly, so that the fit itself does not reveal them."""
    rotation, position = facing(tilt, 0.4, 0.8), np.array([0.1, -0.05, 1.0]) * depth
    corners = cv2.projectPoints(object_corners(0.5), cv2.Rodrigues(rotation)[0], position, K, FLAT)[0].reshape(4, 2)
    sides = np.roll(corners, -1, axis=0) - corners
    normals = np.stack([sides[:, 1], -sides[:, 0]], axis=1) / np.linalg.norm(sides, axis=1)[:, None]
    normals *= np.sign(np.sum(normals * (corners - corners.mean(axis=0)), axis=1))[:, None]
    moved = [np.linalg.solve([normals[i - 1], normals[i]], [-inward, -inward]) for i in range(4)]
    candidates = pose_candidates(corners + moved + shift, 0.5, K, FLAT)
    error = position - candidates[0][2]
    covariance = pose_covariance(candidates, 0.5, K, FLAT)[:3, :3]
    assert error @ np.linalg.solve(covariance, error) <= CHI2_95


def test_spot_errors_stay_inside_the_reported_uncertainty():
    rng = np.random.default_rng(12)
    rclpy.init(domain_id=176)
    node = SpotNode()
    try:
        views = []
        for _ in range(80):
            depth = rng.uniform(0.7, 4.0)
            position = np.array([rng.uniform(-0.6, 0.6), rng.uniform(-0.3, 0.3), 1.0]) * depth
            tilt = rng.uniform(0, 1.0) * np.array([*rng.normal(size=2), 0.0])
            views.append((spot(rng, position, np.clip(tilt, -0.8, 0.8)), None, position))
        position, _, spread = np.array(list(_errors(node, views))).T
    finally:
        node.destroy_node()
        rclpy.shutdown()
    assert len(position) >= 70 and np.mean(position <= CHI2_95) >= 0.9
    assert np.median(position) > CHI2_95 / 100 and np.median(spread) < 0.25


def test_uncertainty_follows_distance_angle_and_size():
    def spread(size, depth, tilt):
        rotation, position = facing(tilt, 0.4, 0.8), np.array([0.0, 0.0, depth])
        corners = cv2.projectPoints(object_corners(size), cv2.Rodrigues(rotation)[0], position, K, FLAT)[0]
        covariance = pose_covariance(pose_candidates(corners, size, K, FLAT), size, K, FLAT)
        assert np.allclose(covariance, covariance.T)
        return np.sqrt(np.diag(covariance)[:3]), np.sqrt(np.linalg.eigvalsh(covariance[3:, 3:]))

    near, far, small = spread(0.5, 1.5, 40), spread(0.5, 4.5, 40), spread(0.2, 1.5, 40)
    assert (far[0] > 3 * near[0]).all() and (far[1] > 2 * near[1]).all()
    assert small[0][2] > 2 * near[0][2] and small[1][-1] > 2 * near[1][-1]
    # Distance is known worse than direction.
    assert far[0][2] > 2 * far[0][:2].max()
    # From the front, tilt is much less certain than seen at an angle; the turn on the ground is not.
    front = spread(0.5, 4.5, 3)
    assert front[1][-1] > 2 * far[1][-1] and front[1][0] < np.deg2rad(5)


def test_corner_error_follows_size_fit_and_shape():
    def square(side):
        return np.array([[0.0, 0.0], [side, 0.0], [side, side], [0.0, side]])

    assert _corner_errors(square(20.0), 0.0)[0] > 3 * _corner_errors(square(200.0), 0.0)[0]
    assert _corner_errors(square(200.0), 1.0)[0] > 5 * _corner_errors(square(200.0), 0.0)[0]
    # In a steep view two corners are nearly flat, and are found badly along the side, not across it.
    flat = np.array([[-50.0, 0.0], [0.0, -6.0], [50.0, 0.0], [0.0, 6.0]])
    corner = _corner_errors(flat, 0.0)[1][2:4, 2:4]
    assert corner[0, 0] > 4 * corner[1, 1] > 0


@pytest.mark.parametrize('noise_px', [0.5, 1.0])
def test_corner_error_setting_covers_a_noisier_camera(noise_px):
    """The default fits sharp simulated images. A real camera needs its own number."""

    def held(corner_error_px):
        rng = np.random.default_rng(21)
        inside = []
        for _ in range(300):
            rotation = facing(rng.uniform(20, 60), *rng.uniform(0, 2 * np.pi, 2))
            position = np.array([rng.uniform(-0.2, 0.2), rng.uniform(-0.1, 0.1), 1.0]) * rng.uniform(1.0, 2.5)
            corners = cv2.projectPoints(object_corners(0.5), cv2.Rodrigues(rotation)[0], position, K, FLAT)[0]
            candidates = pose_candidates(corners.reshape(4, 2) + rng.normal(0, noise_px, (4, 2)), 0.5, K, FLAT, 9.0)
            covariance = pose_covariance(candidates, 0.5, K, FLAT, corner_error_px)[3:, 3:]
            error = cv2.Rodrigues(rotation @ cv2.Rodrigues(candidates[0][1])[0].T)[0].reshape(3)
            inside.append(error @ np.linalg.solve(covariance, error) <= CHI2_95)
        return np.mean(inside)

    assert held(0.1) < 0.9 < 0.94 < held(noise_px)


def test_two_plausible_orientations_keep_the_position_and_widen_the_orientation():
    """A small marker from the front: the image fits a marker tilted either way."""
    rotation, position = facing(12, 0.4, 0.8), np.array([0.0, 0.0, 6.0])
    corners = cv2.projectPoints(object_corners(0.5), cv2.Rodrigues(rotation)[0], position, K, FLAT)[0]
    candidates = pose_candidates(corners, 0.5, K, FLAT)
    assert len(candidates) == 2
    first, second = (cv2.Rodrigues(c[1])[0] for c in candidates)
    flip = cv2.Rodrigues(second @ first.T)[0].reshape(3)
    assert np.linalg.norm(flip) > np.deg2rad(15)
    covariance = pose_covariance(candidates, 0.5, K, FLAT)
    axis = flip / np.linalg.norm(flip)
    # Were the second one true, its error would still be inside the 95 % region.
    assert flip @ np.linalg.solve(covariance[3:, 3:], flip) <= CHI2_95
    alone = pose_covariance(candidates[:1], 0.5, K, FLAT)
    assert axis @ covariance[3:, 3:] @ axis > axis @ alone[3:, 3:] @ axis
    assert np.sqrt(np.trace(covariance[:3, :3])) < 0.5


def test_second_orientation_counts_also_when_it_fits_too_badly_alone():
    """The best fit just passes the limit; the other one is hardly worse, so it may be the true one."""
    rotation, position = facing(12, 0.4, 0.8), np.array([0.0, 0.0, 6.0])
    corners = cv2.projectPoints(object_corners(0.5), cv2.Rodrigues(rotation)[0], position, K, FLAT)[0].reshape(4, 2)
    off = np.array([[1.0, 0.4], [-1.0, 0.7], [0.8, -0.5], [-0.9, -0.6]])
    first, second = (error for error, *_ in pose_candidates(corners + off, 0.5, K, FLAT, 99.0))
    assert first < second < first + 0.3
    between = (first + second) / 2
    candidates = pose_candidates(corners + off, 0.5, K, FLAT, between)
    assert [error for error, *_ in candidates] == [first, second]
    assert pose_candidates(corners + off, 0.5, K, FLAT, first - 0.01) == []


@pytest.mark.parametrize('x', [0.0, 1.95])
def test_equidistant_marker_from_camera_info(x):
    # 130 degrees on the diagonal, 104 across and 78 high. Intersect each
    # equidistant ray with the printed marker plane, including the curved edges.
    width, height = 800, 600
    focal = np.hypot(width, height) / np.deg2rad(130)
    matrix = np.array([[focal, 0, width / 2], [0, focal, height / 2], [0, 0, 1]])
    position = np.array([x, 0.0, 2.0])
    v, u = np.indices((height, width), dtype=float)
    u -= width / 2
    v -= height / 2
    radius = np.maximum(np.hypot(u, v), 1e-12)
    scale = position[2] * np.tan(radius / focal) / radius
    code = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), 7, 600)
    frame = cv2.remap(
        code,
        np.float32((u * scale - x) * 1200 + 299.5),
        np.float32(v * scale * 1200 + 299.5),
        cv2.INTER_LINEAR,
        borderValue=255,
    )
    rclpy.init(domain_id=176)
    node = ArucoNode()
    try:
        transform = TransformStamped()
        transform.transform.rotation.w = 1.0
        node.tf.lookup_transform = Mock(return_value=transform)
        node.optical = Mock()
        image = node.bridge.cv2_to_imgmsg(frame, encoding='mono8')
        image.header.frame_id = 'camera_optical_frame'
        image.header.stamp = node.get_clock().now().to_msg()
        info = CameraInfo(
            header=image.header,
            width=width,
            height=height,
            k=matrix.flatten().tolist(),
            distortion_model='equidistant',
            d=[0.0] * 5,
        )
        node.process(image, [info])
        assert node.state == 'invalid_calibration'
        node.optical.publish.assert_not_called()
        info.d = [0.0] * 4
        node.process(image, [info])
        assert node.state == 'observed'
        (detection,) = node.optical.publish.call_args.args[0].detections
        p = detection.results[0].pose.pose.position
        assert np.allclose([p.x, p.y, p.z], position, atol=0.05)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_equidistant_pixel_covariance_matches_perturbing_the_sensor():
    distortion = np.array([0.03, -0.01, 0.0, 0.0])
    rotation, position = np.array([2.9, 0.1, 0.3]), np.array([1.9, 0.0, 2.0])
    pixels = cv2.fisheye.projectPoints(object_corners(0.5).reshape(4, 1, 3), rotation, position, K, distortion)[
        0
    ].reshape(4, 2)

    def fit(points):
        return pose_candidates(points, 0.5, K, distortion, distortion_model='equidistant')

    best = fit(pixels)[0]
    actual = pose_covariance([best], 0.5, K, distortion, distortion_model='equidistant')
    step = 0.001
    jac = np.stack(
        [
            (fit(pixels + delta)[0][2] - fit(pixels - delta)[0][2]) / (2 * step)
            for delta in step * np.eye(8).reshape(8, 4, 2)
        ],
        axis=1,
    )
    expected = jac @ _corner_errors(pixels, 0)[1] @ jac.T
    np.testing.assert_allclose(actual[:3, :3], expected, rtol=0.01, atol=1e-8)
    pixels[0] = [1000, 200]
    assert fit(pixels) == []
