"""The place of a pad from its drawing: on rendered pictures with a known pose, and through the node."""

import sys
import time
from types import SimpleNamespace
from unittest.mock import Mock

import cv2
import numpy as np
import pytest
import rclpy
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import CameraInfo
from vision_msgs.msg import BoundingBox2D, Detection2D, Detection2DArray, ObjectHypothesisWithPose

import drawing
import edra_pytest

sys.path.insert(0, str(edra_pytest.repo_root() / 'src/camera_tools'))
sys.path.insert(0, str(edra_pytest.repo_root() / 'src/pad_perception'))
from pad_perception import drawn, place, start
from pad_perception.node import PadNode

CAMERA = np.array([[270.0, 0, 319.5], [0, 270.0, 179.5], [0, 0, 1]])
# A dark rim, a black L, a red square and a blue bar: it looks different after every turn.
SKEWED = (
    '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 150 100">'
    '<rect width="150" height="100" fill="#0b4a35"/><rect x="8" y="8" width="134" height="84" fill="#f2f2f2"/>'
    '<path d="M20 18h40v12h-26v18h20v12h-20v24h-14z" fill="#111111"/>'
    '<rect x="108" y="16" width="26" height="26" fill="#d01818"/><rect x="70" y="70" width="62" height="12" fill="#1838c8"/>'
    '</svg>'
)
# Rings and a cross on a square: the same after every quarter turn.
ROUND = (
    '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 100 100">'
    '<rect width="100" height="100" fill="#a82c20"/><circle cx="50" cy="50" r="36" fill="#c87818"/>'
    '<circle cx="50" cy="50" r="24" fill="#a82c20"/><path d="M45 4h10v92h-10z M4 45h92v10h-92z" fill="#0b4a35"/>'
    '<rect x="1" y="1" width="98" height="98" fill="none" stroke="#0b4a35" stroke-width="7"/></svg>'
)
# Nearly the same turned over: only a red square and a blue bar change sides.
BADGE = (
    '<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 100 100">'
    '<rect width="100" height="100" fill="#0b4a35"/><rect x="6" y="6" width="88" height="88" fill="#f2f2f2"/>'
    '<circle cx="50" cy="50" r="32" fill="#111111"/><circle cx="50" cy="50" r="20" fill="#f2f2f2"/>'
    '<rect x="11" y="11" width="16" height="16" fill="#d01818"/><rect x="72" y="11" width="17" height="9" fill="#1838c8"/>'
    '</svg>'
)
SIZES = {'skewed': (1.5, 1.0), 'round': (1.0, 1.0), 'badge': (1.0, 1.0)}


@pytest.fixture(scope='module')
def drawings(tmp_path_factory):
    folder = tmp_path_factory.mktemp('workspace') / 'drawings'
    folder.mkdir()
    pictures, models = {}, {}
    for name, text in (('skewed', SKEWED), ('round', ROUND), ('badge', BADGE)):
        (folder / f'{name}.svg').write_text(text)
        width, height = SIZES[name]
        pictures[name] = drawing.picture(folder / f'{name}.svg', SIZES[name], 480 / max(width, height))
        models[name] = drawn.prepare(pictures[name], width, height)
    return folder.parent, pictures, models


def pose(yaw=0.6, tilt=0.08, translation=(0.3, -0.2, 2.2)):
    """A pad lying flat below the camera, which looks down, tipped a little."""
    c, s = np.cos(yaw), np.sin(yaw)
    turn = cv2.Rodrigues(np.array([tilt, -tilt / 2, 0.0]))[0]
    rotation = turn @ np.diag([1.0, -1.0, -1.0]) @ np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    return rotation, np.array(translation, float)


def ground(seed=3):
    noise = np.random.default_rng(seed).normal(0, 1, (360, 640, 3)).astype(np.float32)
    soft = cv2.GaussianBlur(noise, (0, 0), 3) * 90 + cv2.GaussianBlur(noise, (0, 0), 1) * 25
    return np.clip(soft + np.array((70, 95, 100)), 0, 255).astype(np.uint8)


def rendered(flat, size, rotation, translation):
    """The camera picture of the drawing at this pose, and the box around it."""
    width, height = size
    corners = np.array([[-width, height, 0], [width, height, 0], [width, -height, 0], [-width, -height, 0]]) / 2
    seen = (corners @ rotation.T + translation) @ CAMERA.T
    at = (seen[:, :2] / seen[:, 2:]).astype(np.float32)
    rows, columns = flat.shape[:2]
    scale = 0.5 * max(1.0, columns / max(np.linalg.norm(at[1] - at[0]), 1))
    soft = cv2.GaussianBlur(flat, (0, 0), scale)  # As a camera averages over each pixel.
    square = np.array([[0, 0], [columns, 0], [columns, rows], [0, rows]], np.float32) - 0.5
    to_picture = cv2.getPerspectiveTransform(square, at)
    picture = ground()
    warped = cv2.warpPerspective(soft, to_picture, (640, 360))
    mask = cv2.warpPerspective(np.full((rows, columns), 255, np.uint8), to_picture, (640, 360))[..., None] / 255
    picture = (picture * (1 - mask) + warped * mask).astype(np.uint8)
    low, high = np.clip(at.min(0), 0, (640, 360)), np.clip(at.max(0), 0, (640, 360))
    return cv2.GaussianBlur(picture, (0, 0), 0.6), (*low, *high)


def shaken(box, seed=1, share=0.15):
    left, top, right, bottom = box
    size = np.array([right - left, bottom - top] * 2)
    return tuple(np.array(box) + np.random.default_rng(seed).uniform(-share, share, 4) * size)


def look(drawings, name, rotation, translation, *, up='true', box=None, last=None):
    _, pictures, models = drawings
    picture, true_box = rendered(pictures[name], SIZES[name], rotation, translation)
    part = place.cut(picture, CAMERA, box or shaken(true_box), rotation[:, 2] if up == 'true' else up)
    return place.find(part, models[name], last)


@pytest.mark.parametrize('up', ['true', None], ids=['known tilt', 'unknown tilt'])
@pytest.mark.parametrize(
    'translation',
    [(0.3, -0.2, 2.2), (0.0, 0.0, 0.8), (1.2, 0.5, 5.0), (1.3, 0.1, 1.6)],
    ids=['mid', 'near', 'far', 'cut'],
)
def test_a_pad_is_placed_from_its_drawing_and_a_shaky_box(drawings, translation, up):
    rotation, t = pose(translation=translation)
    found = look(drawings, 'skewed', rotation, t, up=up)
    assert not isinstance(found, str), found
    error = found.translation - t
    assert np.linalg.norm(error) < 0.01 + 0.01 * np.linalg.norm(t)
    assert error @ np.linalg.solve(found.covariance[:3, :3], error) <= 7.815  # inside the stated 95 % region
    assert found.heading_known
    assert np.trace(found.rotation.T @ rotation) > 1 + 2 * np.cos(np.radians(3))


def test_a_drawing_that_looks_the_same_after_a_turn_has_no_heading(drawings):
    rotation, t = pose()
    found = look(drawings, 'round', rotation, t)
    assert np.linalg.norm(found.translation - t) < 0.02
    assert not found.heading_known
    assert [drawings[2][name].turns for name in ('skewed', 'round')] == [1, 4]


def test_the_mirror_image_of_a_drawing_is_not_taken_for_it(drawings):
    _, pictures, models = drawings
    rotation, t = pose(translation=(0.1, -0.1, 1.6))
    for flat, accepted in ((pictures['badge'], True), (cv2.flip(pictures['badge'], 1), False)):
        picture, box = rendered(flat, SIZES['badge'], rotation, t)
        found = place.find(place.cut(picture, CAMERA, shaken(box), rotation[:, 2]), models['badge'])
        assert isinstance(found, place.Place) == accepted, found


@pytest.mark.parametrize('up', ['true', None])
def test_nothing_is_reported_for_a_box_on_empty_ground(drawings, up):
    _, _, models = drawings
    rotation = pose()[0]
    part = place.cut(ground(seed=8), CAMERA, (250, 110, 420, 260), rotation[:, 2] if up else None)
    assert place.find(part, models['skewed']) == 'not_found'


def test_another_drawing_under_the_box_is_not_taken_for_the_pad(drawings):
    _, pictures, models = drawings
    rotation, t = pose()
    picture, box = rendered(pictures['round'], SIZES['round'], rotation, t)
    assert place.find(place.cut(picture, CAMERA, box, rotation[:, 2]), models['skewed']) == 'not_found'


def test_the_last_place_is_tried_first_and_dropped_when_it_no_longer_fits(drawings, monkeypatch):
    rotation, t = pose()
    # From a wrong last place the pad is still found, anew.
    wrong = look(drawings, 'skewed', rotation, t, last=(rotation, t + np.array((0.9, 0.4, 0.5))))
    assert np.linalg.norm(wrong.translation - t) < 0.02
    # From a near one it is found without looking for other starts.
    monkeypatch.setattr(place, 'first_poses', Mock(side_effect=AssertionError('searched anew')))
    near = look(drawings, 'skewed', rotation, t, last=(rotation, t + np.array((0.02, -0.01, 0.03))))
    assert np.linalg.norm(near.translation - t) < 0.02


def test_the_known_tilt_is_used_in_the_fit(drawings):
    # From straight above and far away, the picture alone says little about which way the pad is tipped.
    rotation, t = pose(translation=(0.0, 0.0, 8.0), tilt=0.02)
    found = look(drawings, 'skewed', rotation, t)
    assert not isinstance(found, str), found
    assert np.degrees(np.arccos(np.clip(found.rotation[:, 2] @ rotation[:, 2], -1, 1))) < 0.5


def test_a_pad_that_is_mostly_hidden_is_not_reported(drawings):
    _, pictures, models = drawings
    rotation, t = pose()
    picture, box = rendered(pictures['skewed'], SIZES['skewed'], rotation, t)
    hidden = int(box[0] + 0.65 * (box[2] - box[0]))
    picture[:, :hidden] = ground(seed=11)[:, :hidden]
    assert place.find(place.cut(picture, CAMERA, box, rotation[:, 2]), models['skewed']) == 'not_found'


def test_a_far_pad_held_by_the_wrong_edge_of_its_rim_is_put_right(drawings, monkeypatch):
    rotation, t = pose(translation=(0.3, -0.2, 5.0))
    picture, box = rendered(drawings[1]['skewed'], SIZES['skewed'], rotation, t)
    part = place.cut(picture, CAMERA, box, rotation[:, 2])
    monkeypatch.setattr(place, 'first_poses', lambda *_: [(rotation, 1.13 * t)])
    monkeypatch.setattr(place.fit, 'fit', lambda lab, turn, shift, *_: (turn, shift))  # Stays where it starts.
    monkeypatch.setattr(place.fit, 'likeness', lambda *_: 0.7)

    def judge(part, model, turn, shift):
        right = np.linalg.norm(shift - t) < 0.05
        return place.Fit(turn, shift, np.eye(6), 0.5, 66, 50, 0.9 if right else 0.6, 0.8, 0.0, 0.9, 0.0)

    monkeypatch.setattr(place, 'judge', judge)
    assert np.linalg.norm(place.find(part, drawings[2]['skewed']).translation - t) < 0.05


def boxes(stamp, *items):
    message = Detection2DArray()
    message.header.stamp = stamp
    for class_id, (left, top, right, bottom) in items:
        result = ObjectHypothesisWithPose()
        result.hypothesis.class_id, result.hypothesis.score = class_id, 0.8
        box = BoundingBox2D(size_x=float(right - left), size_y=float(bottom - top))
        box.center.position.x, box.center.position.y = float(left + right) / 2, float(top + bottom) / 2
        message.detections.append(Detection2D(results=[result], bbox=box))
    return message


def test_the_node_pairs_boxes_with_their_picture_and_reports_by_the_rules(drawings, monkeypatch):
    import json

    workspace, pictures, _ = drawings
    monkeypatch.setenv('REFERENCE_SCENARIO_PATH', str(workspace))
    pads = json.dumps(
        [
            {'class': 'a', 'file': 'skewed.svg', 'size_m': [1.5, 1.0]},
            {'class': 'b', 'file': 'round.svg', 'size_m': [1.0, 1.0]},
        ]
    )
    rclpy.init(domain_id=183, args=['test', '--ros-args', '-p', f'pads:={json.dumps(pads)}'])
    node = PadNode()
    try:
        rotation, t = pose()
        picture, box = rendered(pictures['skewed'], SIZES['skewed'], rotation, t)
        now = rclpy.time.Time(seconds=10)
        node.get_clock = Mock(return_value=Mock(now=Mock(return_value=now)))
        # The level frame: z up. Its up, in camera axes, is the pad's.
        level = TransformStamped()
        q = cv2.Rodrigues(rotation)[0].ravel()
        angle = np.linalg.norm(q)
        level.transform.rotation.x, level.transform.rotation.y, level.transform.rotation.z = (
            q / angle * np.sin(angle / 2)
        )
        level.transform.rotation.w = float(np.cos(angle / 2))
        identity = TransformStamped()
        identity.transform.rotation.w = 1.0
        node.tf.lookup_transform = Mock(
            side_effect=lambda target, source, *a, **k: level if source == 'map' else identity
        )
        node.optical, node.body = Mock(), Mock()

        image = node.bridge.cv2_to_imgmsg(picture, encoding='bgr8')
        image.header.frame_id = node.optical_frame
        image.header.stamp = now.to_msg()
        info = CameraInfo(header=image.header, width=640, height=360, k=CAMERA.ravel().tolist())
        # Boxes count from the edge of the first pixel.
        wanted = boxes(image.header.stamp, ('a', np.add(box, 0.5)), ('b', (20, 20, 90, 90)), ('tree', (0, 0, 50, 50)))

        node.image(image)
        assert node.latest.dropped_count == 0 and not node.paired  # a picture alone is not looked at
        node.boxed(wanted)
        assert list(node.paired.values()) == [wanted]

        node.process(image, [info])
        published = node.optical.publish.call_args.args[0]
        assert published.header == image.header
        (found,) = published.detections  # 'b' is not there, 'tree' is no pad that this node knows
        assert found.results[0].hypothesis.class_id == 'a' and found.results[0].hypothesis.score == 0.8
        position = found.results[0].pose.pose.position
        assert np.linalg.norm([position.x, position.y, position.z] - t) < 0.02
        assert (found.bbox.size.x, found.bbox.size.y, found.bbox.size.z) == (1.5, 1.0, 0.0)
        assert dict(node.snapshot.extra) == {'rejected': 'b:not_found,tree:unknown_class', 'tilt_known': 'true'}

        node.paired[10**10] = boxes(image.header.stamp)  # looked, saw nothing
        node.process(image, [info])
        assert node.optical.publish.call_args.args[0].detections == [] and node.state == 'missing'
        node.paired[10**10] = boxes(image.header.stamp, ('tree', (0, 0, 50, 50)))  # nothing that it looks for
        node.process(image, [info])
        assert node.state == 'missing' and dict(node.snapshot.extra)['rejected'] == 'tree:unknown_class'
    finally:
        node.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize(
    ('yaw', 'where', 'turn'),
    [(2.0, (-0.3, 0.2, 1.6), 1), (4.0, (0.0, 0.0, 1.5), 1), (1.2, (0.2, -0.1, 1.5), 1)],
)
def test_a_known_tilt_that_is_off_does_not_give_a_confident_wrong_place(drawings, yaw, where, turn):
    _, pictures, models = drawings
    rotation, t = pose(yaw=yaw, tilt=0.03, translation=where)
    picture, box = rendered(pictures['skewed'], SIZES['skewed'], rotation, t)
    up = cv2.Rodrigues(np.array([turn, 0.0, 0.0]) * np.radians(14))[0] @ rotation[:, 2]
    found = place.find(place.cut(picture, CAMERA, box, up), models['skewed'])
    # 10 to 14 cm off with under 1 cm stated, when the tilt is not questioned.
    assert isinstance(found, str) or np.linalg.norm(found.translation - t) < 0.05


@pytest.mark.parametrize(('name', 'gap', 'height'), [('skewed', 0.0, 2.5), ('round', 0.1, 3.0)])
def test_one_box_over_two_identical_pads_is_doubtful(drawings, name, gap, height):
    _, pictures, models = drawings
    rotation, centre = pose(yaw=0.0, tilt=0.0, translation=(0.0, 0.0, height))
    step = rotation @ np.array([SIZES[name][0] + gap, 0, 0])
    one, box1 = rendered(pictures[name], SIZES[name], rotation, centre - step / 2)
    two, box2 = rendered(pictures[name], SIZES[name], rotation, centre + step / 2)
    left, top, right, bottom = (int(v) for v in box2)
    one[top - 1 : bottom + 2, left : right + 2] = two[top - 1 : bottom + 2, left : right + 2]
    union = (*np.minimum(box1[:2], box2[:2]), *np.maximum(box1[2:], box2[2:]))
    assert place.find(place.cut(one, CAMERA, union, rotation[:, 2]), models[name]) == 'doubtful'


@pytest.mark.parametrize('up', [(1, 0, 0), (-1, 0, 0), (0, 0, -1), (0.6, 0.0, -0.8)])
def test_a_first_guess_exists_however_the_camera_is_rolled(up):
    guess = start.upright(up)
    assert np.allclose(guess.T @ guess, np.eye(3)) and np.linalg.det(guess) > 0
    assert np.allclose(guess[:, 2], up / np.linalg.norm(up))


@pytest.fixture
def pad_node(drawings, monkeypatch):
    """A node whose pictures are handed on to a list, with a clock that stands where the test puts it."""
    import json

    monkeypatch.setenv('REFERENCE_SCENARIO_PATH', str(drawings[0]))
    pads = json.dumps(
        [
            {'class': 'a', 'file': 'skewed.svg', 'size_m': [1.5, 1.0]},
            {'class': 'b', 'file': 'round.svg', 'size_m': [1.0, 1.0]},
        ]
    )
    rclpy.init(domain_id=183, args=['test', '--ros-args', '-p', f'pads:={json.dumps(pads)}'])
    node = PadNode()
    node.clock_s = 100.0
    node.get_clock = Mock(
        return_value=Mock(now=Mock(side_effect=lambda: rclpy.time.Time(nanoseconds=round(node.clock_s * 1e9))))
    )
    node.handed = []
    node.latest.put = lambda msg, received: node.handed.append(msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9)
    yield node
    node.destroy_node()
    rclpy.shutdown()


def stamped(node, seconds, picture=None):
    image = node.bridge.cv2_to_imgmsg(
        np.zeros((360, 640, 3), np.uint8) if picture is None else picture, encoding='bgr8'
    )
    image.header.frame_id = node.optical_frame
    image.header.stamp = rclpy.time.Time(nanoseconds=round(seconds * 1e9)).to_msg()
    return image


def camera_info(image, lens=()):
    return CameraInfo(header=image.header, width=640, height=360, k=CAMERA.ravel().tolist(), d=list(lens))


def test_boxes_never_take_the_node_back_in_time(pad_node):
    node = pad_node
    images = [stamped(node, 99 + 0.1 * k) for k in range(5)]
    for image in images:
        node.image(image)
    node.boxed(boxes(images[2].header.stamp))
    node.boxed(boxes(images[2].header.stamp))  # said twice
    node.boxed(boxes(images[0].header.stamp))  # late
    assert node.handed == [99.2]
    # Each picture once, and nothing older than it is kept.
    assert [image.header for image in node.pictures] == [images[3].header, images[4].header] and not node.boxes
    node.boxed(boxes(images[4].header.stamp))
    assert node.handed == [99.2, 99.4] and not node.pictures

    node.clock_s = 2.0  # The clock was set back, as when a recording starts again.
    again = stamped(node, 1.9)
    node.image(again)
    node.boxed(boxes(again.header.stamp))
    assert node.handed[-1] == 1.9


def test_boxes_do_not_go_back_in_time_before_the_clock_runs(pad_node):
    node = pad_node
    node.clock_s = 0.0
    for seconds in (50.0, 49.0):
        image = stamped(node, seconds)
        node.image(image)
        node.boxed(boxes(image.header.stamp))
    assert node.handed == [50.0]


def test_a_picture_keeps_its_boxes_while_later_ones_arrive(pad_node):
    node = pad_node
    first, later = stamped(node, 99.0), stamped(node, 100.0)
    for image in (first, later):
        node.image(image)
        node.boxed(boxes(image.header.stamp))
    node.header, node.received = first.header, time.monotonic()
    findings = node.detect(np.zeros((360, 640, 3), np.uint8), camera_info(first))  # the worker was still on it
    assert findings.detections == []
    assert list(node.paired) == [10**11]  # taken out once looked at


def test_many_boxes_do_not_make_the_whole_picture_late(pad_node, monkeypatch):
    node = pad_node
    looked = []

    def slow(part, model, last=None):
        looked.append(model.width)
        time.sleep(0.09)
        return 'not_found' if model.width == 1.0 else found_at((0.0, 0.0, 2.0))

    monkeypatch.setattr(place, 'find', slow)
    image = stamped(node, 100.0)
    wanted = boxes(image.header.stamp, *[('b', (20 + 40 * k, 20, 80 + 40 * k, 90)) for k in range(12)])
    wanted.detections += boxes(image.header.stamp, ('a', (200, 200, 300, 300))).detections
    for detection in wanted.detections[:-1]:
        detection.results[0].hypothesis.score = 0.3
    node.paired[10**11] = wanted
    node.tf.lookup_transform = Mock(return_value=level_transform(np.eye(3)))
    node.optical, node.body = Mock(), Mock()
    node.process(image, [camera_info(image)])
    assert node.state == 'observed' and looked[0] == 1.5  # the best score first
    assert len(looked) < 8 and 'b:no_time' in dict(node.snapshot.extra)['rejected']


def test_the_box_of_a_distorted_picture_is_straightened_by_its_edges(pad_node, monkeypatch):
    node = pad_node
    lens = np.array([-0.30, 0.08, 0.0, 0.0, 0.0])
    rotation, t = pose(yaw=0.3, tilt=0.0, translation=(-1.1, -0.6, 1.2))
    side = np.linspace(-1, 1, 60)
    outline = np.array(
        [(0.75 * x, 0.5 * y, 0) for x in side for y in (-1, 1)]
        + [(0.75 * x, 0.5 * y, 0) for x in (-1, 1) for y in side]
    )
    seen = outline @ rotation.T + t
    bent = cv2.projectPoints(seen, np.zeros(3), np.zeros(3), CAMERA, lens)[0][:, 0]
    bent = bent[(bent >= 0).all(1) & (bent < (640, 360)).all(1)]
    straight = (seen @ CAMERA.T)[:, :2] / seen[:, 2:]
    truth = np.array([np.clip(straight.min(0), 0, (640, 360)), np.clip(straight.max(0), 0, (640, 360))])
    cut = Mock(return_value=None)
    monkeypatch.setattr(place, 'cut', cut)
    image = stamped(node, 100.0)
    node.header, node.received = image.header, time.monotonic()
    node.paired[10**11] = boxes(image.header.stamp, ('a', (*bent.min(0), *bent.max(0))))
    node.detect(np.zeros((360, 640, 3), np.uint8), camera_info(image, lens))
    box = np.array(cut.call_args.args[2]).reshape(2, 2) + 0.5
    common = np.maximum(np.minimum(box[1], truth[1]) - np.maximum(box[0], truth[0]), 0).prod()
    assert common / ((box[1] - box[0]).prod() + (truth[1] - truth[0]).prod() - common) > 0.85
    assert (box >= 0).all() and (box <= (640, 360)).all()


def found_at(translation):
    return SimpleNamespace(
        rotation=np.diag([1.0, -1.0, -1.0]),
        translation=np.array(translation),
        covariance=np.eye(6) * 1e-4,
        heading_known=False,
    )


def level_transform(rotation):
    level = TransformStamped()
    vector = cv2.Rodrigues(rotation)[0].ravel()
    angle = np.linalg.norm(vector)
    q = level.transform.rotation
    q.x, q.y, q.z = vector * np.sinc(angle / (2 * np.pi)) / 2
    q.w = float(np.cos(angle / 2))
    return level


def test_the_last_place_of_the_nearer_pad_is_tried_and_only_with_the_same_kind_of_tilt(pad_node, monkeypatch):
    node = pad_node
    tried = []

    def find(part, model, last=None):
        middle = (part.box[0] + part.box[2]) / 2 - part.camera[0, 2] + CAMERA[0, 2]
        tried.append((middle < 320, None if last is None else float(last[1][0])))
        return found_at((-0.8 if middle < 320 else 0.8, 0.0, 2.0))

    monkeypatch.setattr(place, 'find', find)
    level = node._level = Mock(return_value=None)

    def look_at(seconds):
        image = stamped(node, seconds)
        node.header, node.received = image.header, time.monotonic()
        node.paired[round(seconds * 1e9)] = boxes(
            image.header.stamp, ('a', (180, 150, 240, 210)), ('a', (400, 150, 460, 210))
        )
        node.detect(np.zeros((360, 640, 3), np.uint8), camera_info(image))
        both = sorted(tried, key=lambda item: not item[0])
        tried.clear()
        return [last for _, last in both]

    assert look_at(100.0) == [None, None]
    assert look_at(100.1) == [-0.8, 0.8]
    level.return_value = (np.eye(3), np.zeros(3))
    assert look_at(100.2) == [None, None]  # kept without a level frame: not comparable
    assert look_at(100.3) == [-0.8, 0.8]


def test_diagnostics_say_what_does_not_arrive(pad_node):
    node = pad_node
    node.diagnostics = Mock()

    def said(**seconds_ago):
        for name, ago in seconds_ago.items():
            node.heard[name] = time.monotonic() - ago
        node.health()
        (status,) = node.diagnostics.publish.call_args.args[0].status
        return {item.key: item.value for item in status.values}['missing_input']

    assert said(pictures=0, boxes=0, pairs=0) == ''
    assert said(boxes=6) == 'boxes'
    assert said(boxes=0, pictures=6) == 'pictures'
    assert said(pictures=0, pairs=6) == 'matching_stamps'


def test_pad_list_entries_are_checked(drawings, monkeypatch):
    from pad_perception.node import load

    monkeypatch.setenv('REFERENCE_SCENARIO_PATH', str(drawings[0]))
    loaded = load(
        [
            {'class': 'b', 'file': 'round.svg', 'size_m': [1.0, 1.0]},
            {'class': 'a', 'file': 'skewed.svg', 'size_m': [1.5, 1.0]},
        ]
    )
    assert (loaded['a'].width, loaded['a'].height) == (1.5, 1.0)
    assert (loaded['b'].width, loaded['b'].height) == (1.0, 1.0)
    with pytest.raises(ValueError, match='non-empty list'):
        load([])
    with pytest.raises(ValueError, match='invalid JSON'):
        load('{bad')
    with pytest.raises(ValueError, match='duplicate class'):
        load(
            [
                {'class': 'a', 'file': 'skewed.svg', 'size_m': [1.5, 1.0]},
                {'class': 'a', 'file': 'round.svg', 'size_m': [1.0, 1.0]},
            ]
        )
    with pytest.raises(ValueError, match='size_m'):
        load([{'class': 'a', 'file': 'skewed.svg', 'size_m': [0.0, 1.0]}])
    with pytest.raises(ValueError, match='expected class, file and size_m'):
        load([{'class': 'a', 'file': 'skewed.svg'}])
