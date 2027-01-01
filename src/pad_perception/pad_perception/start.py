"""First guesses of where a pad is, from one part of a picture. Replace `first_poses` to try another way.

A pose is (R, t) with X_camera = R X_pad + t, in the camera's optical axes.
"""

from dataclasses import dataclass

import cv2
import numpy as np

COLOUR_WEIGHTS = np.array([0.6, 1.0, 1.0])  # Lab: light and shadow count less than colour.


@dataclass
class Part:
    """The part of a picture around one box."""

    bgr: np.ndarray
    lab: np.ndarray  # The same in Lab, float32.
    camera: np.ndarray  # The camera matrix of this part.
    box: tuple  # (left, top, right, bottom) in this part
    up: np.ndarray | None  # Which way is up, in camera axes, when the drone's tilt is known.


def project(points, rotation, translation, camera):
    """Pixels of points on the pad, and their distance in front of the camera."""
    seen = points @ rotation.T + translation
    depth = np.maximum(seen[..., 2], 1e-6)
    pixels = seen[..., :2] / depth[..., None] * camera.diagonal()[:2] + camera[:2, 2]
    return pixels, seen[..., 2]


def upright(up):
    """The pose of a pad lying flat with its drawing upright in the picture, without its distance."""
    z = np.asarray(up, float) / np.linalg.norm(up)
    x = np.array([1.0, 0.0, 0.0]) - z[0] * z
    if np.linalg.norm(x) < 1e-3:  # The camera is rolled a quarter turn: its right points up or down.
        x = np.array([0.0, 1.0, 0.0]) - z[1] * z
    x /= np.linalg.norm(x)
    return np.column_stack([x, np.cross(z, x), z])


def turned(yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def _from_features(part, drawing):
    """Poses from ORB features that the part and the drawing share."""
    gray = cv2.cvtColor(part.bgr, cv2.COLOR_BGR2GRAY)
    scale = 1.0
    if max(gray.shape) < 240:  # ORB finds nothing on a tiny pad.
        scale = min(3.5, 260 / max(gray.shape))
        gray = cv2.resize(gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC)
    orb = cv2.ORB_create(nfeatures=600, scaleFactor=1.15, nlevels=8, edgeThreshold=15, fastThreshold=10)
    keypoints, descriptors = orb.detectAndCompute(gray, None)
    if descriptors is None or len(keypoints) < 8:
        return []
    at = np.array([k.pt for k in keypoints]) / scale
    matcher = cv2.BFMatcher(cv2.NORM_HAMMING)
    on_pad, in_picture = [], []
    for points, known in drawing.views:
        # A drawing that looks the same several times has as many equally good partners.
        for partners in matcher.knnMatch(descriptors, known, k=min(drawing.turns + 1, len(known))):
            if len(partners) < 2 or partners[0].distance >= 0.8 * partners[-1].distance:
                continue
            for match in partners[: drawing.turns]:
                if match.distance <= partners[0].distance * 1.1 + 2:
                    on_pad.append(points[match.trainIdx])
                    in_picture.append(at[match.queryIdx])
    if len(on_pad) < 8:
        return []
    on_pad, in_picture = np.array(on_pad), np.array(in_picture)
    flat = on_pad[:, :2] * (1000, -1000)  # As a picture: a mirrored match then has a negative determinant.
    matrix, inliers = cv2.findHomography(flat, in_picture, cv2.USAC_MAGSAC, 4.0, maxIters=2000, confidence=0.995)
    if matrix is None or inliers.sum() < 8 or np.linalg.det(matrix) <= 0:
        return []
    chosen = inliers.ravel() > 0
    points, pixels = on_pad[chosen], in_picture[chosen]
    if np.linalg.eigvalsh(np.cov(points[:, :2].T))[0] < (0.015 * min(drawing.width, drawing.height)) ** 2:
        return []  # All on one line.
    _, rotations, translations, _ = cv2.solvePnPGeneric(points, pixels, part.camera, None, flags=cv2.SOLVEPNP_IPPE)
    poses = []
    for guess in zip(rotations, translations, strict=True):
        rotation, translation = cv2.solvePnPRefineLM(points, pixels, part.camera, None, *guess)
        matrix, translation = cv2.Rodrigues(rotation)[0], translation.ravel()
        if translation[2] > 0.15 and matrix[:, 2] @ translation < 0:  # In front, and seen from above.
            poses.append((matrix, translation))
    if part.up is not None:
        poses.sort(key=lambda pose: -pose[0][:, 2] @ part.up)
    return poses[:1]


def _score(part, lab, drawing, rotations, translations):
    """How well the colours fit, for every heading (R, 3, 3) at every place (T, 3): (R, T)."""
    points, expected = drawing.samples[::4], drawing.soft_lab[::4] * COLOUR_WEIGHTS
    rows, columns = lab.shape[:2]
    seen = np.einsum('rij,nj->rni', rotations, points)[:, None] + translations[None, :, None]  # (R, T, N, 3)
    pixels = seen[..., :2] / np.maximum(seen[..., 2:], 1e-6) * part.camera.diagonal()[:2] + part.camera[:2, 2]
    visible = (seen[..., 2] > 0.14) & (pixels >= 2).all(-1) & (pixels < (columns - 3, rows - 3)).all(-1)
    index = np.rint(np.where(visible[..., None], pixels, 0)).astype(np.int32)
    observed = lab[index[..., 1], index[..., 0]] * COLOUR_WEIGHTS
    mask = visible[..., None]
    number = visible.sum(-1)

    def centred(values):
        return (values - (values * mask).sum(2, keepdims=True) / np.maximum(number, 1)[..., None, None]) * mask

    a, b = centred(observed), centred(np.broadcast_to(expected, observed.shape))
    norm = np.sqrt((a * a).sum((2, 3)) * (b * b).sum((2, 3)))
    score = np.where((number >= 16) & (norm > 1e-3), (a * b).sum((2, 3)) / np.maximum(norm, 1e-3), -1)
    return score * (0.78 + 0.22 * np.minimum(1, number / len(points) / 0.35))


def _best(score, rotations, translations, apart, keep):
    """The `keep` best poses that differ from one another."""
    chosen = []
    for flat in np.argsort(-score, axis=None):
        heading, place = np.unravel_index(flat, score.shape)
        rotation, translation = rotations[heading], translations[place]
        if all(np.linalg.norm(translation - t) > apart or np.trace(rotation.T @ r) < 2.9 for _, r, t in chosen):
            chosen.append((score[heading, place], rotation, translation))
            if len(chosen) == keep:
                break
    return chosen


def _from_box(part, drawing, keep=3):
    """Poses from the box alone: try headings, distances and shifts, then finer ones around the best."""
    left, top, right, bottom = part.box
    wide, high = max(8.0, right - left), max(8.0, bottom - top)
    rows, columns = part.lab.shape[:2]
    focal = part.camera.diagonal()[:2].mean()
    distance = np.clip(focal * np.sqrt(drawing.width * drawing.height / (wide * high)), 0.35, 12)
    # A box cut off by the edge of the picture says little about where the middle is.
    cut = min(left, top) <= 6 or right >= columns - 6 or bottom >= rows - 6
    factors = (0.5, 0.7, 0.9, 1.15, 1.45) if cut else (0.78, 0.96, 1.15, 1.45)
    shifts = (-0.25, 0.0, 0.25) if cut else (-0.14, 0.0, 0.14)
    count = max(4, round(360 / drawing.turns / 15))
    step = 2 * np.pi / drawing.turns / count
    level = upright(part.up if part.up is not None else (0, 0, -1))
    rotations = np.array([level @ turned(k * step) for k in range(count)])
    centre = np.array([(left + right) / 2, (top + bottom) / 2])

    def places(around, shifts, factors):
        """Points at these shares of `around`'s distance, shifted by these shares of the box."""
        pixels = [(*(around[0] + (dx * wide, dy * high)), 1) for dx in shifts for dy in shifts]
        rays = np.linalg.solve(part.camera, np.array(pixels).T).T
        return (rays[:, None] * (around[1] * np.array(factors))[None, :, None]).reshape(-1, 3)

    # Only a few points are compared: blur the picture as much, or a small error of a guess hides its fit.
    lab = cv2.GaussianBlur(part.lab, (0, 0), 0.02 * np.sqrt(wide * high))
    translations = places((centre, distance), shifts, factors)
    coarse = _best(_score(part, lab, drawing, rotations, translations), rotations, translations, 0.1 * distance, 6)
    fine = []
    for _, rotation, translation in coarse:
        at = part.camera @ translation
        around = (at[:2] / at[2], translation[2])
        near = np.array([rotation @ turned(a) for a in (-step / 3, 0, step / 3)])
        third = (shifts[2] / 3, 0.0, shifts[2] / -3)
        translations = places(around, third, (0.92, 1.0, 1.08))
        fine += _best(_score(part, lab, drawing, near, translations), near, translations, np.inf, 1)
    fine.sort(key=lambda found: -found[0])
    return [(rotation, translation) for _, rotation, translation in fine[:keep]]


def first_poses(part, drawing):
    """Guesses for this pad in this part, the likeliest first. Lazy: the second way runs only if asked."""
    yield from _from_features(part, drawing)
    yield from _from_box(part, drawing)
