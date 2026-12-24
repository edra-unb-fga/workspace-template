"""Build and move detections by the rules in docs/detections.md."""

import copy
import math

import numpy as np
from tf2_geometry_msgs import do_transform_pose
from vision_msgs.msg import Detection3D, ObjectHypothesisWithPose

UNKNOWN = (math.nan,) * 4


def make_detection(class_id, score, position, covariance, *, orientation=None, size=(0.0, 0.0, 0.0)):
    """Describe one object in the frame of the image.

    ``covariance`` is 6x6 (x, y, z, then rotation about the fixed x, y and z axes) with an
    ``orientation`` (x, y, z, w), and 3x3 (x, y, z) without one. An orientation that is not
    known becomes not-a-number with infinite variance, so nobody can use it by mistake.
    """
    covariance = np.asarray(covariance, dtype=np.float64)
    axes = 3 if orientation is None else 6
    if not class_id or not 0.0 < score <= 1.0:
        raise ValueError('a detection needs a class and a score above 0 and up to 1')
    if covariance.shape != (axes, axes):
        raise ValueError(f'expected a {axes}x{axes} covariance')
    if not np.isfinite(covariance).all() or np.linalg.eigvalsh(covariance)[0] <= 0.0:
        raise ValueError('covariance must be finite and positive in every direction')
    if not np.allclose(covariance, covariance.T):
        raise ValueError('covariance must be symmetric')
    if not np.isfinite(size).all() or min(size) < 0.0:
        raise ValueError('a size is 0 when it is not known')
    if not np.isfinite(position).all():
        raise ValueError('a detection needs a position')
    if orientation is None:
        orientation = UNKNOWN
    elif not np.isclose(np.linalg.norm(orientation), 1.0):
        raise ValueError('orientation must be a unit quaternion')
    result = ObjectHypothesisWithPose()
    result.hypothesis.class_id = class_id
    result.hypothesis.score = float(score)
    pose = result.pose.pose
    pose.position.x, pose.position.y, pose.position.z = map(float, position)
    _set_orientation(pose, orientation)
    _set_covariance(result.pose, covariance)
    detection = Detection3D(results=[result])
    detection.bbox.center = copy.deepcopy(pose)
    detection.bbox.size.x, detection.bbox.size.y, detection.bbox.size.z = map(float, size)
    return detection


def orientation_known(detection):
    q = detection.results[0].pose.pose.orientation
    return all(map(math.isfinite, (q.x, q.y, q.z, q.w)))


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
    moved.bbox.center = copy.deepcopy(moved.results[0].pose.pose)
    return moved


def _set_orientation(pose, xyzw):
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = map(float, xyzw)


def _set_covariance(pose, known):
    full = np.diag([math.inf] * 6)
    full[:3, 3:] = full[3:, :3] = 0.0
    full[: len(known), : len(known)] = known
    pose.covariance = full.flatten().tolist()
