"""Calibrated square-marker PnP, with explicit physical size and quality checks."""

import cv2
import numpy as np


def object_corners(size):
    half = size / 2
    return np.array([[-half, half, 0], [half, half, 0], [half, -half, 0], [-half, -half, 0]], dtype=np.float64)


def pose_candidates(corners, size, matrix, distortion, max_error_px=2.0):
    if (
        not np.isfinite(size)
        or size <= 0
        or not np.isfinite(matrix).all()
        or not np.isfinite(distortion).all()
        or matrix[0, 0] <= 0
        or matrix[1, 1] <= 0
    ):
        raise ValueError('invalid calibration or marker size')
    obj = object_corners(size)
    result = cv2.solvePnPGeneric(
        obj, np.asarray(corners, dtype=np.float64).reshape(4, 2), matrix, distortion, flags=cv2.SOLVEPNP_IPPE_SQUARE
    )
    candidates = []
    for rotation, translation in zip(result[1], result[2], strict=True):
        r = cv2.Rodrigues(rotation)[0]
        t = translation.reshape(3)
        if not np.isfinite(t).all() or np.any((r @ obj.T + t[:, None])[2] <= 0):
            continue
        projected = cv2.projectPoints(obj, rotation, translation, matrix, distortion)[0].reshape(4, 2)
        error = float(np.sqrt(np.mean(np.sum((projected - np.asarray(corners).reshape(4, 2)) ** 2, axis=1))))
        if error <= max_error_px:
            candidates.append((error, rotation.reshape(3), t))
    return sorted(candidates, key=lambda value: value[0])


def quaternion_from_matrix(r):
    # Rodrigues axis-angle is well behaved at marker orientations near pi.
    vector = cv2.Rodrigues(r)[0].reshape(3)
    angle = float(np.linalg.norm(vector))
    if angle < 1e-12:
        return (0.0, 0.0, 0.0, 1.0)
    axis = vector / angle
    return (*map(float, axis * np.sin(angle / 2)), float(np.cos(angle / 2)))
