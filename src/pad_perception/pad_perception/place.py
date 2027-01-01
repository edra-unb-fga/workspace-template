"""The place of one drawn pad in one picture, with its uncertainty, or why none is reported."""

from dataclasses import dataclass, replace

import cv2
import numpy as np

from . import fit
from .start import Part, first_poses, project

# Chosen once on the validation pictures of a rendered set, see docs/detections.md.
MIN_INLIERS = 18  # places where an edge lies where the pose says
MIN_FRACTION = 0.50  # of the places that could be seen
MAX_RMS_PX = 0.9
MAX_RMS_PER_PX = 0.02  # The same per pixel of the pad's size: a small pad must fit more exactly.
MIN_LIKENESS = 0.65
MIN_OVERLAP = 0.45  # of the pad's outline with the box
MIRROR_MARGIN = 0.05  # in likeness: how much better the drawing turned over may match
MAX_TILT_RAD = np.radians(8)  # between the tilt the edges alone ask for and the known one
RIVAL_MARGIN = 0.08  # in score
SURE_LIKENESS = 0.9  # Below this the outline may lie on the wrong edge of a rim.
# The uncertainty: what moves all edges alike cannot average out, and a common factor on everything.
GROW_PER_RMS = 1.0  # px per px of residual: edges drawn too far in or out, the pad looks nearer or farther
SHIFT_PX = 0.5  # the whole picture: a calibration does not say if it counts from the centre or the edge of a pixel
FACTOR = 1.5
GOOD_SCORE = 0.95  # A fit this good needs no further guess.


@dataclass
class Fit:
    rotation: np.ndarray
    translation: np.ndarray
    hessian: np.ndarray  # of the edges and the tilt
    rms: float
    size_px: float  # the side of a square with as many pixels as the pad has, seen from the front
    inliers: int
    fraction: float
    likeness: float
    mirrored: float  # the likeness of the drawing turned over
    overlap: float
    tilt: float  # radians

    def passes(self):
        return (
            self.inliers >= MIN_INLIERS
            and self.fraction >= MIN_FRACTION
            and self.rms <= min(MAX_RMS_PX, MAX_RMS_PER_PX * self.size_px)
            and self.likeness >= MIN_LIKENESS
            and self.mirrored <= self.likeness + MIRROR_MARGIN
            and self.overlap >= MIN_OVERLAP
            and self.tilt <= MAX_TILT_RAD
        )

    @property
    def score(self):
        return self.likeness + 0.45 * self.fraction - 0.15 * self.rms


@dataclass
class Place:
    rotation: np.ndarray  # X_camera = rotation @ X_pad + translation
    translation: np.ndarray
    covariance: np.ndarray  # 6x6: position, then turns about the camera's axes
    heading_known: bool
    fit: Fit


def cut(picture, camera, box, up):
    """The part of the picture that a fit needs for this box."""
    rows, columns = picture.shape[:2]
    left, top, right, bottom = box
    margin_x, margin_y = max(16, 0.35 * (right - left)), max(16, 0.35 * (bottom - top))
    x0, y0 = max(0, int(left - margin_x)), max(0, int(top - margin_y))
    x1, y1 = min(columns, int(np.ceil(right + margin_x))), min(rows, int(np.ceil(bottom + margin_y)))
    if x1 - x0 < 24 or y1 - y0 < 24:
        return None
    bgr = picture[y0:y1, x0:x1]
    camera = camera.copy()
    camera[:2, 2] -= (x0, y0)
    lab = cv2.cvtColor(bgr, cv2.COLOR_BGR2LAB).astype(np.float32)
    return Part(bgr, lab, camera, (left - x0, top - y0, right - x0, bottom - y0), up)


def _overlap(part, drawing, rotation, translation):
    """Intersection over union of the box and the box around the pad's outline, within the picture."""
    pixels, depth = project(drawing.corners(), rotation, translation, part.camera)
    if (depth <= 0.05).any():
        return 0.5  # Partly behind the camera: its outline says nothing.
    rows, columns = part.lab.shape[:2]
    low = np.clip(pixels.min(0), 0, (columns, rows))
    high = np.clip(pixels.max(0), 0, (columns, rows))
    left, top, right, bottom = part.box
    both = np.maximum(np.minimum(high, (right, bottom)) - np.maximum(low, (left, top)), 0).prod()
    either = (high - low).prod() + (right - left) * (bottom - top) - both
    return float(both / max(either, 1e-6))


def _size_px(part, drawing, translation):
    focal = part.camera.diagonal()[:2].mean()
    return focal * np.sqrt(drawing.width * drawing.height) / np.linalg.norm(translation)


def _mirrored(part, drawing, rotation, translation):
    """The likeness of the drawing turned over, at this pose, the best way round.

    Much better than the drawing itself: the picture shows its mirror image, which is another pad. A drawing with a
    mirror axis matches itself turned over exactly as well.
    """
    x, y, z = drawing.samples.T
    ways = [(-x, y, z), (x, -y, z)]
    if abs(drawing.width - drawing.height) < 0.01 * drawing.width:  # A square can also be turned over a diagonal.
        ways += [(y, x, z), (-y, -x, z)]
    return max(
        fit.likeness(part.lab, rotation, translation, part.camera, replace(drawing, samples=np.column_stack(way)))
        for way in ways
    )


def judge(part, drawing, rotation, translation):
    """How well a pose explains the part. None if it explains nothing."""
    light = fit.colours(part.lab, rotation, translation, part.camera, drawing)
    found = fit.look(part.lab, rotation, translation, part.camera, drawing.edges, light, 3.0, 0.5, True)
    if found is None:
        return None
    inliers = int((found.weight > 0.15).sum())
    hessian, gradient = found.normal_equations()
    tilt = 0.0
    if part.up is not None:  # One step without the known tilt: where do the edges alone want to go?
        change = np.linalg.lstsq(hessian + 1e-6 * np.eye(6), gradient, rcond=None)[0]
        normal = cv2.Rodrigues(change[3:])[0] @ rotation[:, 2]
        tilt = float(np.arccos(np.clip(normal @ part.up, -1, 1)))
        hessian = hessian + fit.tilt_equations(rotation, part.up)[0]
    likeness = fit.likeness(part.lab, rotation, translation, part.camera, drawing)
    return Fit(
        rotation,
        translation,
        hessian,
        found.rms(),
        _size_px(part, drawing, translation),
        inliers,
        inliers / max(found.looked, 1),
        likeness,
        _mirrored(part, drawing, rotation, translation),
        _overlap(part, drawing, rotation, translation),
        tilt,
    )


def _refine(part, drawing, pose, stages):
    return fit.fit(part.lab, *pose, part.camera, drawing.edges, drawing, part.up, stages)


def _other_tilt(part, drawing, rotation, translation):
    """A flat thing seen from afar also fits tipped the other way."""
    pixels = project(drawing.corners(), rotation, translation, part.camera)[0]
    _, turns, places, _ = cv2.solvePnPGeneric(drawing.corners(), pixels, part.camera, None, flags=cv2.SOLVEPNP_IPPE)
    others = [(cv2.Rodrigues(r)[0], t.ravel()) for r, t in zip(turns, places, strict=True)]
    return max(others, key=lambda pose: np.arccos(np.clip(pose[0][:, 2] @ rotation[:, 2], -1, 1)))


def _edges_want_another_tilt(part, drawing, best):
    """Whether the edges, left free of the known tilt, find a clearly better place at another tilt.

    Held to a wrong tilt the fit settles beside the pad, where one step from there does not see far enough back.
    """
    pose = (best.rotation, best.translation)
    pose = fit.fit(part.lab, *pose, part.camera, drawing.edges.every(2), drawing, None, fit.coarse(best.size_px))
    pose = fit.fit(part.lab, *pose, part.camera, drawing.edges, drawing, None, fit.FINE)
    if pose[0][:, 2] @ part.up >= np.cos(MAX_TILT_RAD):
        return False
    free = judge(replace(part, up=None), drawing, *pose)
    return free is not None and free.score > best.score + RIVAL_MARGIN


def _beside(part, drawing, best):
    """The widest strip of the box beside this pad, if most of another of its size would fit in it, else None."""
    pixels, depth = project(drawing.corners(), best.rotation, best.translation, part.camera)
    if (depth <= 0.05).any():
        return None
    (x0, y0), (x1, y1) = pixels.min(0), pixels.max(0)
    left, top, right, bottom = part.box

    def area(strip):
        return max(strip[2] - strip[0], 0) * max(strip[3] - strip[1], 0)

    strips = [(left, top, min(right, x0), bottom), (max(left, x1), top, right, bottom)]
    strips += [(left, top, right, min(bottom, y0)), (left, max(top, y1), right, bottom)]
    widest = max(strips, key=area)
    return widest if area(widest) > 0.5 * (x1 - x0) * (y1 - y0) else None


def _apart(result):
    """From how many metres on two places are two and not one."""
    return max(0.1, 0.04 * np.linalg.norm(result.translation))


def _covariance(part, best):
    sigma = max(best.rms, 0.6)
    covariance = np.linalg.inv(best.hessian + np.diag([1e-3] * 6)) * sigma**2
    distance = np.linalg.norm(best.translation)
    focal = part.camera.diagonal()[:2].mean()
    ray = np.outer(best.translation, best.translation) / distance**2
    covariance[:3, :3] += (distance * GROW_PER_RMS * best.rms / best.size_px) ** 2 * ray
    covariance[:3, :3] += (distance * SHIFT_PX / focal) ** 2 * (np.eye(3) - ray)
    return FACTOR**2 * (covariance + covariance.T) / 2


def find(part, drawing, last=None):
    """A Place, or why there is none: 'not_found' or 'doubtful'.

    `last` is the pose from the last picture, in this camera's axes: tried first, and dropped if it no longer fits.
    """
    good = []

    def keep(pose):
        result = judge(part, drawing, *pose)
        if result is not None and result.passes():
            good.append(result)

    def settled():
        return any(result.score >= GOOD_SCORE for result in good)

    if last is not None:
        keep(_refine(part, drawing, last, ((8.0, 1.0, 4, False), *fit.FINE)))

    def search(where, done):
        for guess in first_poses(where, drawing):
            stages = fit.coarse(_size_px(part, drawing, guess[1]))
            pose = fit.fit(part.lab, *guess, part.camera, drawing.edges.every(2), drawing, part.up, stages)
            if fit.likeness(part.lab, *pose, part.camera, drawing) < 0.35:
                continue
            keep(_refine(part, drawing, pose, fit.FINE))
            if done():
                break

    if not settled():
        search(part, settled)
    if not good:
        return 'not_found'
    first = max(good, key=lambda result: result.score)
    rest = _beside(part, drawing, first)
    if rest is not None:  # A box that holds more than this pad may hold another like it.
        far = _apart(first)
        search(
            replace(part, box=rest), lambda: any(np.linalg.norm(r.translation - first.translation) > far for r in good)
        )
    best = max(good, key=lambda result: result.score)
    if best.likeness < SURE_LIKENESS:  # Look a little nearer and farther: there the outline meets the rim's other edge.
        for scale in (0.88, 1.14):
            keep(_refine(part, drawing, (best.rotation, best.translation * scale), ((8.0, 1.0, 4, False), *fit.FINE)))
        best = max(good, key=lambda result: result.score)
    if part.up is None:  # Nothing but the picture says which way the pad is tipped.
        keep(_refine(part, drawing, _other_tilt(part, drawing, best.rotation, best.translation), fit.FINE))
        best = max(good, key=lambda result: result.score)
    elif _edges_want_another_tilt(part, drawing, best):
        return 'doubtful'

    # Another place that fits nearly as well makes this one doubtful; another heading makes the heading doubtful.
    heading_known = drawing.turns == 1
    for other in good:
        if other.score < best.score - RIVAL_MARGIN:
            continue
        if np.linalg.norm(other.translation - best.translation) > _apart(best):
            return 'doubtful'
        if np.trace(other.rotation.T @ best.rotation) < 2.8:  # more than about 26 degrees apart
            heading_known = False
    return Place(best.rotation, best.translation, _covariance(part, best), heading_known, best)
