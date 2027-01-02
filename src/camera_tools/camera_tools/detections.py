"""Build and move detections by the rules in docs/detections.md."""

import copy
import math

import numpy as np
from tf2_geometry_msgs import do_transform_pose
from vision_msgs.msg import Detection3D, ObjectHypothesisWithPose

UNKNOWN = (math.nan,) * 4


def make_detection(class_id, score, position, covariance, *, orientation=None, outline=None, size=(0.0, 0.0, 0.0)):
    """Describe one object in the frame of the image.

    ``covariance`` is 6x6 (x, y, z, then rotation about the fixed x, y and z axes) with an
    ``orientation`` (x, y, z, w), and 3x3 (x, y, z) without one. An orientation that is not
    known becomes not-a-number with infinite variance, so nobody can use it by mistake.
    ``outline`` (x, y, z, w) is then the turn of the box alone, for a picture of it: which way
    round the object lies stays unknown.
    """
    covariance = np.asarray(covariance, dtype=np.float64)
    axes = 3 if orientation is None else 6
    if covariance.shape != (axes, axes):
        raise ValueError(f'expected a {axes}x{axes} covariance')
    if outline is not None and orientation is not None:
        raise ValueError('an outline is for an unknown orientation')
    if orientation is None:
        orientation = UNKNOWN
    result = ObjectHypothesisWithPose()
    result.hypothesis.class_id = class_id
    result.hypothesis.score = float(score)
    pose = result.pose.pose
    pose.position.x, pose.position.y, pose.position.z = map(float, position)
    _set_orientation(pose, orientation)
    _set_covariance(result.pose, covariance)
    detection = Detection3D(results=[result])
    detection.bbox.center = copy.deepcopy(pose)
    if outline is not None:
        _set_orientation(detection.bbox.center, outline)
    detection.bbox.size.x, detection.bbox.size.y, detection.bbox.size.z = map(float, size)
    check_detection(detection)
    return detection


def check_detection(detection):
    """Raise ValueError if a detection breaks the rules, also one made without make_detection()."""
    if not detection.results or not all(result.hypothesis.class_id for result in detection.results):
        raise ValueError('a detection needs a class')
    if detection.id:
        raise ValueError('id must be empty: one image cannot know that two sightings are the same object')
    for result in detection.results:
        if not 0.0 < result.hypothesis.score <= 1.0:
            raise ValueError('a detection needs a score above 0 and up to 1')
        if not np.isfinite(_position(result.pose.pose)).all():
            raise ValueError('a detection needs a position')
        orientation = _orientation(result.pose.pose)
        covariance = np.reshape(result.pose.covariance, (6, 6))
        if _is_unit(orientation):
            reported = covariance
        elif np.isnan(orientation).all():
            reported = covariance[:3, :3]
        else:
            raise ValueError('orientation must be a unit quaternion, or unknown')
        if not np.isfinite(reported).all() or np.linalg.eigvalsh(reported)[0] <= 0.0:
            raise ValueError('covariance must be finite and positive in every direction')
        if not np.allclose(reported, reported.T):
            raise ValueError('covariance must be symmetric')
        if reported is not covariance and not np.isposinf(np.diag(covariance)[3:]).all():
            raise ValueError('an unknown orientation needs infinite variance, a known one is a unit quaternion')
    size = detection.bbox.size
    if not np.isfinite((size.x, size.y, size.z)).all() or min(size.x, size.y, size.z) < 0.0:
        raise ValueError('a size is 0 when it is not known')
    best, box = detection.results[0].pose.pose, detection.bbox.center
    outlined = not orientation_known(detection) and _is_unit(_orientation(box))
    if not np.array_equal(_position(box), _position(best)) or not (
        outlined or np.array_equal(_orientation(box), _orientation(best), equal_nan=True)
    ):
        raise ValueError('bbox must have the pose of the first result; only its turn may be known alone')


def orientation_known(detection):
    return _is_unit(_orientation(detection.results[0].pose.pose))


def in_frame(detection, transform, header):
    """Express a detection in the target frame of ``transform``, with its uncertainty."""
    moved = copy.deepcopy(detection)
    moved.header = header
    known = orientation_known(detection)
    axes = 6 if known else 3
    q = transform.transform.rotation
    # Rotation matrix of the transform: v + 2w(u x v) + 2u x (u x v) for a unit quaternion (u, w).
    cross = np.array([[0.0, -q.z, q.y], [q.z, 0.0, -q.x], [-q.y, q.x, 0.0]])
    turn = np.kron(np.eye(axes // 3), np.eye(3) + 2.0 * q.w * cross + 2.0 * cross @ cross)
    for result in moved.results:
        if not known:  # do_transform_pose() raises an error on not-a-number.
            _set_orientation(result.pose.pose, (0.0, 0.0, 0.0, 1.0))
        result.pose.pose = do_transform_pose(result.pose.pose, transform)
        if not known:
            _set_orientation(result.pose.pose, UNKNOWN)
        reported = np.reshape(result.pose.covariance, (6, 6))[:axes, :axes]
        _set_covariance(result.pose, turn @ reported @ turn.T)
    outline = moved.bbox.center
    moved.bbox.center = copy.deepcopy(moved.results[0].pose.pose)
    if not known and _is_unit(_orientation(outline)):
        moved.bbox.center.orientation = do_transform_pose(outline, transform).orientation
    return moved


def _position(pose):
    return np.array([pose.position.x, pose.position.y, pose.position.z])


def _orientation(pose):
    return np.array([pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w])


def _is_unit(quaternion):
    return bool(np.isclose(np.linalg.norm(quaternion), 1.0))


def _set_orientation(pose, xyzw):
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = map(float, xyzw)


def _set_covariance(pose, known):
    full = np.diag([math.inf] * 6)
    full[:3, 3:] = full[3:, :3] = 0.0
    full[: len(known), : len(known)] = known
    pose.covariance = full.flatten().tolist()
