"""Rules for detections (docs/detections.md) that no detector can get wrong by accident."""

import math
import sys

import numpy as np
import pytest
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import Header

import edra_pytest

sys.path.insert(0, str(edra_pytest.repo_root() / 'src/camera_tools'))
from camera_tools.detections import check_detection, in_frame, make_detection, orientation_known

pytestmark = pytest.mark.core

POSITION = np.diag([0.01, 0.04, 0.09])
FULL = np.diag([0.01, 0.04, 0.09, 0.1, 0.2, 0.3])
FULL[0, 5] = FULL[5, 0] = 0.02
UPRIGHT = (0.0, 0.0, 0.0, 1.0)


def covariance(detection):
    return np.reshape(detection.results[0].pose.covariance, (6, 6))


def test_all_zero_quaternion_is_not_a_known_orientation():
    # The default of a hand-filled message in some languages.
    detection = make_detection('pad', 0.7, [1.0, 2.0, 3.0], FULL, orientation=UPRIGHT)
    detection.results[0].pose.pose.orientation.w = 0.0
    assert not orientation_known(detection)


def test_unknown_orientation_cannot_pass_for_a_known_one():
    detection = make_detection('pad', 0.7, [1.0, 2.0, 3.0], POSITION)
    pose = detection.results[0].pose.pose
    assert not orientation_known(detection)
    for q in (pose.orientation, detection.bbox.center.orientation):
        assert all(math.isnan(value) for value in (q.x, q.y, q.z, q.w))
    reported = covariance(detection)
    assert np.array_equal(reported[:3, :3], POSITION)
    assert np.isinf(np.diag(reported)[3:]).all()
    assert (pose.position.x, pose.position.y, pose.position.z) == (1.0, 2.0, 3.0)
    assert detection.id == ''

    detection = make_detection('pad', 0.7, [1.0, 2.0, 3.0], FULL, orientation=UPRIGHT)
    assert orientation_known(detection) and np.array_equal(covariance(detection), FULL)


@pytest.mark.parametrize(
    'changes, message',
    [
        ({'covariance': np.zeros((3, 3))}, 'positive in every direction'),
        ({'covariance': np.diag([0.1, 0.1, math.nan])}, 'finite'),
        ({'covariance': np.diag([0.1, 0.1, -0.1])}, 'positive'),
        ({'covariance': FULL}, '3x3'),
        ({'orientation': UPRIGHT}, '6x6'),
        ({'covariance': FULL, 'orientation': (0.0, 0.0, 0.0, 0.0)}, 'unit quaternion'),
        ({'covariance': FULL, 'orientation': (math.nan,) * 4}, 'unit quaternion'),
        ({'covariance': POSITION + np.eye(3, k=1) * 0.01}, 'symmetric'),
        ({'outline': (0.0, 0.0, 0.0, 0.0)}, 'bbox'),
        ({'covariance': FULL, 'orientation': UPRIGHT, 'outline': UPRIGHT}, 'outline'),
        ({'size': (0.5, -1.0, 0.0)}, 'size'),
        ({'size': (0.5, math.nan, 0.0)}, 'size'),
        ({'position': [0.0, 0.0, math.inf]}, 'needs a position'),
        ({'class_id': ''}, 'needs a class'),
        ({'score': 0.0}, 'score'),
        ({'score': 1.1}, 'score'),
        ({'score': math.nan}, 'score'),
    ],
)
def test_detection_that_claims_nothing_or_too_much_is_refused(changes, message):
    valid = {'class_id': 'pad', 'score': 0.7, 'position': [1.0, 2.0, 3.0], 'covariance': POSITION}
    make_detection(**valid)
    with pytest.raises(ValueError, match=message):
        make_detection(**(valid | changes))


def test_outline_turns_with_the_frame_and_gives_no_heading():
    half = math.sqrt(0.5)
    seen = make_detection('pad', 0.7, [1.0, 2.0, 3.0], POSITION, outline=(0.0, 0.0, half, half))
    transform = TransformStamped()
    transform.transform.translation.z = -1.4
    transform.transform.rotation.z = transform.transform.rotation.w = half
    moved = in_frame(seen, transform, Header(frame_id='base_link'))
    check_detection(moved)
    q = moved.bbox.center.orientation
    assert np.allclose(np.abs([q.x, q.y, q.z, q.w]), [0.0, 0.0, 1.0, 0.0])
    for detection in (seen, moved):
        assert not orientation_known(detection)
        assert math.isnan(detection.results[0].pose.pose.orientation.w)
        assert np.isinf(np.diag(covariance(detection))[3:]).all()


def test_known_orientation_and_box_cannot_disagree():
    detection = make_detection('pad', 0.7, [1.0, 2.0, 3.0], FULL, orientation=UPRIGHT)
    detection.bbox.center.orientation.z, detection.bbox.center.orientation.w = 1.0, 0.0
    with pytest.raises(ValueError, match='bbox'):
        check_detection(detection)


@pytest.mark.parametrize('known', [True, False])
def test_uncertainty_moves_with_the_pose(known):
    # A camera that looks down: 1.4 m below the body, its x axis to the body's right.
    transform = TransformStamped()
    transform.transform.translation.z = -1.4
    q = transform.transform.rotation
    q.x, q.y, q.z, q.w = -math.sqrt(0.5), math.sqrt(0.5), 0.0, 0.0
    turn = np.array([[0.0, -1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])
    seen = make_detection(
        'pad', 0.7, [1.0, 2.0, 3.0], FULL if known else POSITION, orientation=UPRIGHT if known else None
    )
    before = covariance(seen).copy()
    header = Header(frame_id='base_link')
    moved = in_frame(seen, transform, header)
    assert moved.header == header
    position = moved.results[0].pose.pose.position
    assert np.allclose([position.x, position.y, position.z], turn @ [1.0, 2.0, 3.0] + [0.0, 0.0, -1.4])
    assert moved.bbox.center.position == position
    after = covariance(moved)
    # Mean squared error along any body direction equals the one along the same camera direction.
    assert np.allclose(after[:3, :3], turn @ POSITION @ turn.T)
    assert orientation_known(moved) == known
    if known:
        both = np.kron(np.eye(2), turn)
        assert np.allclose(after, both @ FULL @ both.T)
    else:
        assert np.isinf(np.diag(after)[3:]).all() and not after[:3, 3:].any()
    assert np.array_equal(covariance(seen), before) and seen.header.frame_id == ''
