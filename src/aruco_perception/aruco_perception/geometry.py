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
    points = np.asarray(corners, dtype=np.float64).reshape(4, 2)
    result = cv2.solvePnPGeneric(obj, points, matrix, distortion, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    candidates = []
    for start in zip(result[1], result[2], strict=True):
        # The closed form does not minimise the error in the image, which pose_covariance() relies on.
        rotation, translation = cv2.solvePnPRefineLM(obj, points, matrix, distortion, *start)
        r = cv2.Rodrigues(rotation)[0]
        t = translation.reshape(3)
        if not np.isfinite(t).all() or np.any((r @ obj.T + t[:, None])[2] <= 0):
            continue
        projected = cv2.projectPoints(obj, rotation, translation, matrix, distortion)[0].reshape(4, 2)
        error = float(np.sqrt(np.mean(np.sum((projected - points) ** 2, axis=1))))
        if error <= max_error_px:
            candidates.append((error, rotation.reshape(3), t))
    return sorted(candidates, key=lambda value: value[0])


def pose_covariance(candidates, size, matrix, distortion):
    """Uncertainty of the best candidate: (x, y, z, rotation about the fixed camera axes).

    A corner error in the image is carried to the pose through the projection, so far, small
    and flat-on markers become uncertain by themselves. A marker seen from the front fits two
    orientations almost equally well. The more plausible the second one is, the more of the
    difference between the two counts as uncertainty.
    """
    obj = object_corners(size)
    best_error, best_rotation, best_translation = candidates[0]
    best = cv2.Rodrigues(best_rotation)[0]
    spread, total = np.zeros((6, 6)), 0.0
    for index, (error, rotation, translation) in enumerate(candidates):
        turn = cv2.Rodrigues(rotation)[0]
        # Rotating the points first makes the derivative the one about the camera's own axes.
        projected, jacobian = cv2.projectPoints(obj @ turn.T, np.zeros(3), translation, matrix, distortion)
        if index == 0:
            corners = projected.reshape(4, 2)
            edge = min(np.linalg.norm(corners - np.roll(corners, 1, axis=0), axis=1))
            # Measured with rendered markers (docs/detections.md): corners of small markers are
            # found less exactly, and a bad fit shows an error that the size does not explain.
            sigma = float(np.hypot(0.1 + 4.0 / edge, np.sqrt(2.0) * error))
            # The corners also err together: all four inward, because the white margin eats into
            # the black square, or all four around the centre, because they stop at whole pixels.
            outward = corners - corners.mean(axis=0)
            outward /= np.linalg.norm(outward, axis=1)[:, None]
            around = np.stack([-outward[:, 1], outward[:, 0]], axis=1)
            together = np.stack([outward.reshape(8), around.reshape(8)])
            corner_covariance = sigma**2 * (np.eye(8) + together.T @ together)
        inverse = np.linalg.pinv(np.hstack([jacobian[:, 3:6], jacobian[:, :3]]))
        change = np.concatenate([translation - best_translation, cv2.Rodrigues(turn @ best.T)[0].reshape(3)])
        weight = np.exp(-4 * (error**2 - best_error**2) / (2 * sigma**2))
        spread += weight * (inverse @ corner_covariance @ inverse.T + np.outer(change, change))
        total += weight
    return spread / total


def quaternion_from_matrix(r):
    # Rodrigues axis-angle is well behaved at marker orientations near pi.
    vector = cv2.Rodrigues(r)[0].reshape(3)
    angle = float(np.linalg.norm(vector))
    if angle < 1e-12:
        return (0.0, 0.0, 0.0, 1.0)
    axis = vector / angle
    return (*map(float, axis * np.sin(angle / 2)), float(np.cos(angle / 2)))
