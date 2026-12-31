"""The place of a pad from its drawing: on rendered pictures with a known pose, and through the node."""

import sys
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
from pad_perception import drawn, place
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


def test_two_places_that_fit_alike_give_none(drawings, monkeypatch):
    rotation, t = pose()
    picture, box = rendered(drawings[1]['skewed'], SIZES['skewed'], rotation, t)
    part = place.cut(picture, CAMERA, box, rotation[:, 2])
    monkeypatch.setattr(place, 'first_poses', lambda *_: [(rotation, t), (rotation, t + np.array((0.5, 0.0, 0.0)))])
    monkeypatch.setattr(place.fit, 'fit', lambda lab, turn, shift, *_: (turn, shift))
    monkeypatch.setattr(place.fit, 'likeness', lambda *_: (0.7, 1.0))
    # Both pass every limit, neither so well that the search stops at it.
    monkeypatch.setattr(
        place,
        'judge',
        lambda part, model, turn, shift: place.Fit(turn, shift, np.eye(6), 0.5, 100, 50, 0.6, 0.7, 0.0, 0.9, 0.0),
    )
    assert place.find(part, drawings[2]['skewed']) == 'doubtful'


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
    workspace, pictures, _ = drawings
    monkeypatch.setenv('REFERENCE_SCENARIO_PATH', str(workspace))
    settings = ['classes:=[a, b]', 'drawings:=[skewed.svg, round.svg]', 'widths_m:=[1.5, 1.0]', 'heights_m:=[1.0, 1.0]']
    rclpy.init(domain_id=183, args=['test', '--ros-args', *(part for value in settings for part in ('-p', value))])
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
        (found,) = published.detections  # 'b' is not there, 'tree' is no pad
        assert found.results[0].hypothesis.class_id == 'a' and found.results[0].hypothesis.score == 0.8
        position = found.results[0].pose.pose.position
        assert np.linalg.norm([position.x, position.y, position.z] - t) < 0.02
        assert (found.bbox.size.x, found.bbox.size.y, found.bbox.size.z) == (1.5, 1.0, 0.0)
        assert dict(node.snapshot.extra) == {'rejected': 'b:not_found', 'tilt_known': 'true'}

        node.paired[10**10] = boxes(image.header.stamp)  # looked, saw nothing
        node.process(image, [info])
        assert node.optical.publish.call_args.args[0].detections == [] and node.state == 'missing'
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_the_parameter_lists_must_match():
    from pad_perception.node import load

    with pytest.raises(ValueError, match='one length'):
        load(['a'], ['x.svg', 'y.svg'], [1.0], [1.0])
    with pytest.raises(ValueError, match='positive'):
        load(['a'], ['x.svg'], [0.0], [1.0])
