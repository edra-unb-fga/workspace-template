"""Calibrated square-marker PnP, with explicit physical size and quality checks."""

import cv2
import numpy as np

CORNER_ERROR_PX = 0.1  # One corner of a large marker, per axis, in sharp simulated images.


def object_corners(size):
    half = size / 2
    return np.array([[-half, half, 0], [half, half, 0], [half, -half, 0], [-half, -half, 0]], dtype=np.float64)


def _rectify(points, matrix, distortion):
    return cv2.fisheye.undistortPoints(points.reshape(-1, 1, 2), matrix, distortion, P=matrix).reshape(-1, 2)


def _fisheye_pixels(points, matrix, distortion):
    rays = (points - matrix[:2, 2]) / matrix.diagonal()[:2]
    return cv2.fisheye.distortPoints(rays.reshape(-1, 1, 2), matrix, distortion).reshape(-1, 2)


def pose_candidates(corners, size, matrix, distortion, max_error_px=2.0, *, distortion_model='plumb_bob'):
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
    observed = points
    lens = distortion
    if distortion_model == 'equidistant':
        if distortion.size != 4:
            raise ValueError('equidistant calibration needs four coefficients')
        # OpenCV clips extreme angles and can return a finite sentinel on inversion failure.
        radius = np.linalg.norm((points - matrix[:2, 2]) / matrix.diagonal()[:2], axis=1)
        if not np.all(radius < np.pi / 2):
            return []
        points = _rectify(observed, matrix, distortion)
        if not np.allclose(_fisheye_pixels(points, matrix, distortion), observed, atol=1e-5, rtol=0):
            return []
        lens = None
    result = cv2.solvePnPGeneric(obj, points, matrix, lens, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    candidates = []
    for start in zip(result[1], result[2], strict=True):
        # The closed form does not minimise the error in the image, which pose_covariance() relies on.
        rotation, translation = cv2.solvePnPRefineLM(obj, points, matrix, lens, *start)
        r = cv2.Rodrigues(rotation)[0]
        t = translation.reshape(3)
        if not np.isfinite(t).all() or np.any((r @ obj.T + t[:, None])[2] <= 0):
            continue
        projected = cv2.projectPoints(obj, rotation, translation, matrix, lens)[0].reshape(4, 2)
        if distortion_model == 'equidistant':
            projected = _fisheye_pixels(projected, matrix, distortion)
        error = float(np.sqrt(np.mean(np.sum((projected - observed) ** 2, axis=1))))
        candidates.append((error, rotation.reshape(3), t))
    candidates.sort(key=lambda value: value[0])
    # Only the best one decides. How much the other counts is up to pose_covariance().
    return candidates if candidates and candidates[0][0] <= max_error_px else []


def _corner_errors(corners, error, corner_error_px=CORNER_ERROR_PX):
    """Pixel error of one corner, and covariance of (x1, y1, ... x4, y4). Measured, see docs/detections.md."""
    sides = np.roll(corners, -1, axis=0) - corners
    lengths = np.linalg.norm(sides, axis=1)
    along = sides / lengths[:, None]
    before = np.roll(along, 1, axis=0)
    sine = np.abs(before[:, 0] * along[:, 1] - before[:, 1] * along[:, 0])[:, None]
    # Each corner by itself: less exact on small markers, and wherever the best fit is bad.
    # A corner is where two sides meet. In a steep view it becomes flat or sharp, and slides along them.
    sigma = float(np.hypot(corner_error_px + 6.0 / min(lengths), np.sqrt(2.0) * error))
    single = np.zeros((8, 8))
    for i in range(4):
        meeting = np.stack([before[i], along[i]]) / sine[i]
        single[2 * i : 2 * i + 2, 2 * i : 2 * i + 2] = sigma**2 * meeting.T @ meeting
    # All corners around the centre, because on small markers they stop at whole pixels.
    arms = corners - corners.mean(axis=0)
    arms /= np.linalg.norm(arms, axis=1)[:, None]
    around = sigma * np.stack([-arms[:, 1], arms[:, 0]], axis=1)
    # All four sides inward or outward: the white margin eats into the black square.
    grown = 0.4 * (before - along) / sine
    # The whole image: a calibration does not say if it counts from the centre or the edge of a pixel.
    shifted = 0.5 * np.tile(np.eye(2), 4)
    common = np.stack([around.reshape(8), grown.reshape(8), *shifted])
    return sigma, single + common.T @ common


def pose_covariance(
    candidates, size, matrix, distortion, corner_error_px=CORNER_ERROR_PX, *, distortion_model='plumb_bob'
):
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
    lens = None if distortion_model == 'equidistant' else distortion
    for index, (error, rotation, translation) in enumerate(candidates):
        turn = cv2.Rodrigues(rotation)[0]
        # Rotating the points first makes the derivative the one about the camera's own axes.
        projected, jacobian = cv2.projectPoints(obj @ turn.T, np.zeros(3), translation, matrix, lens)
        inverse = np.linalg.pinv(np.hstack([jacobian[:, 3:6], jacobian[:, :3]]))
        if distortion_model == 'equidistant':
            projected = _fisheye_pixels(projected.reshape(4, 2), matrix, distortion)
            # LM fits rectified pixels. Chain its inverse Jacobian with the derivative
            # of rectification at each corner to propagate errors in original pixels.
            step = 1e-3
            derivative = np.stack(
                [
                    (_rectify(projected + delta, matrix, distortion) - _rectify(projected - delta, matrix, distortion))
                    / (2 * step)
                    for delta in step * np.eye(2)
                ],
                axis=2,
            )
            inverse = np.einsum('aij,ijk->aik', inverse.reshape(6, 4, 2), derivative).reshape(6, 8)
        if index == 0:
            sigma, corner_covariance = _corner_errors(projected.reshape(4, 2), error, corner_error_px)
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
