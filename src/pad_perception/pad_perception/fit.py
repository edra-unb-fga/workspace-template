"""Fit the pose of a drawn pad to a part of a picture: move it until the drawing's edges lie on the picture's.

Colours are only ever read inside the drawing, or right at its rim: the ground around a pad says nothing about it.
"""

from dataclasses import dataclass

import cv2
import numpy as np

from .start import COLOUR_WEIGHTS, project

SIDEWAYS_PX = 1.0  # What one unit of residual is worth, so that the known tilt can be weighed against edges.
TILT_SIGMA_RAD = np.radians(1.0)  # How well the drone's tilt is known.
# Stages of (search px, step px, rounds, fine): coarse finds the edges from far, fine sits on them.
FINE = ((4.5, 0.5, 5, True), (2.5, 0.5, 4, True))


def coarse(size_px):
    """From a rough guess: the larger the pad looks, the farther its edges may be from where the guess puts them."""
    reach = max(16.0, 0.07 * size_px)
    return ((reach, reach / 11, 5, False), (reach / 2, 1.0, 4, False))


@dataclass
class Step:
    """The edges that were found near their places, linearised around the pose."""

    jacobian: np.ndarray  # (M, 6): translation and turn, both in camera axes
    residual: np.ndarray  # (M,) pixels across the edge
    weight: np.ndarray  # (M,)
    looked: int  # places that could be seen

    def normal_equations(self):
        weighted = self.jacobian * self.weight[:, None]
        return weighted.T @ self.jacobian, weighted.T @ self.residual

    def rms(self):
        return float(np.sqrt((self.weight * self.residual**2).sum() / max(self.weight.sum(), 1e-9)))


def _sample(image, pixels):
    at = pixels.astype(np.float32)
    return cv2.remap(image, at[..., 0], at[..., 1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)


def _samples_seen(lab, rotation, translation, camera, drawing):
    pixels, depth = project(drawing.samples, rotation, translation, camera)
    rows, columns = lab.shape[:2]
    seen = (depth > 0.12) & (pixels >= 2).all(1) & (pixels < (columns - 3, rows - 3)).all(1)
    return pixels[seen], drawing.sample_lab[seen], seen


def colours(lab, rotation, translation, camera, drawing):
    """How the light changed the drawing's colours here: seen = gain * drawn + offset, per channel."""
    gain, offset = np.ones(3), np.zeros(3)
    pixels, drawn, _ = _samples_seen(lab, rotation, translation, camera, drawing)
    if len(pixels) < 24:
        return gain, offset
    seen = _sample(lab, pixels[None])[0]
    for channel in range(3):
        x, y = drawn[:, channel], seen[:, channel]
        keep = np.ones(len(x), bool)
        for _ in range(2):  # Again without what does not fit: a shadow, something lying on the pad.
            if x[keep].std() >= 3.5:
                dx = x[keep] - x[keep].mean()
                gain[channel] = np.clip(dx @ y[keep] / (dx @ dx), 0.22, 1.85)
            else:
                gain[channel] = 1
            offset[channel] = np.median(y[keep] - gain[channel] * x[keep])
            error = np.abs(y - gain[channel] * x - offset[channel])
            keep = error <= 2.5 * max(3.0, 1.4826 * np.median(error))
    return gain, offset


def likeness(lab, rotation, translation, camera, drawing):
    """Correlation of the picture inside the pad with the drawing, and how much of the pad is seen."""
    pixels, drawn, seen = _samples_seen(lab, rotation, translation, camera, drawing)
    if len(pixels) < 24:
        return -1.0, float(seen.mean())
    a = _sample(lab, pixels[None])[0] * COLOUR_WEIGHTS
    b = drawn * COLOUR_WEIGHTS
    a, b = a - a.mean(0), b - b.mean(0)
    norm = np.sqrt((a * a).sum() * (b * b).sum())
    return float((a * b).sum() / norm) if norm > 1e-3 else -1.0, float(seen.mean())


def look(lab, rotation, translation, camera, edges, light, search, step, fine):
    """Search each edge across its own direction, near where this pose puts it. None if too few are found."""
    gain, offset = light
    pixels, depth = project(edges.points, rotation, translation, camera)
    along = np.column_stack([-edges.normals[:, 1], edges.normals[:, 0], edges.normals[:, 2]])
    along = project(edges.points + 0.012 * along, rotation, translation, camera)[0] - pixels
    across = project(edges.points + 0.012 * edges.normals, rotation, translation, camera)[0] - pixels
    normal = np.column_stack([-along[:, 1], along[:, 0]]) / np.maximum(np.linalg.norm(along, axis=1), 1e-6)[:, None]
    normal *= np.where((normal * across).sum(1) < 0, -1, 1)[:, None]
    rows, columns = lab.shape[:2]
    room = edges.clearance * camera[0, 0] / np.maximum(depth, 1e-6)  # pixels to the next edge
    use = (depth > 0.12) & (pixels >= 3).all(1) & (pixels <= (columns - 4, rows - 4)).all(1) & (room >= 0.8)
    if use.sum() < 10:
        return None
    pixels, depth, normal, room = pixels[use], depth[use], normal[use], room[use]
    rim = edges.rim[use]

    offsets = np.arange(-search, search + 1e-6, step)
    lines = pixels[:, None] + offsets[None, :, None] * normal[:, None]
    profile = _sample(lab, lines) * COLOUR_WEIGHTS  # (N, S, 3)
    inner = (edges.inner[use] * gain + offset) * COLOUR_WEIGHTS
    outer = (edges.outer[use] * gain + offset) * COLOUR_WEIGHTS
    if rim.any():  # The ground: take what the far end of the search line shows.
        outer[rim] = np.median(profile[rim, -max(2, len(offsets) // 5) :], axis=1)
    contrast = np.linalg.norm(outer - inner, axis=1)
    direction = (outer - inner) / np.maximum(contrast, 1e-6)[:, None]
    value = np.einsum('nsc,nc->ns', profile, direction)
    rise = np.maximum(0.5 * (value[:, 2:] - value[:, :-2]), 0)  # only the change the drawing expects
    middle = offsets[1:-1]
    limit = np.full(len(pixels), search - step)
    if fine:  # Never past the next edge.
        limit = np.minimum(limit, np.maximum(2.0, 0.85 * room))
    at = pixels[:, None] + middle[None, :, None] * normal[:, None]
    allowed = (np.abs(middle) <= limit[:, None]) & (at >= 1).all(2) & (at <= (columns - 2, rows - 2)).all(2)
    rise = np.where(allowed, rise, 0)
    near = 0.75 + 0.25 * np.exp(-0.5 * (middle / max(0.75 * search, 1.5)) ** 2) if fine else 1.0
    best = np.argmax(rise * near, axis=1)
    # The exact place: the centre of the rise around the best step.
    reach = max(1, round(2 / step))
    window = np.abs(np.arange(len(middle))[None] - best[:, None]) <= reach
    lobe = np.where(window & (rise >= 0.24 * rise[np.arange(len(best)), best][:, None]), rise, 0)
    total = lobe.sum(1)
    found = (lobe * middle).sum(1) / np.maximum(total, 1e-9)
    least = np.maximum(1.8, 0.075 * contrast)
    matched = (contrast >= 7) & (total >= 1.3 * least) & (np.abs(found) <= limit - 0.35 * step)
    if matched.sum() < 8:
        return None

    normal, found, rim = normal[matched], found[matched], rim[matched]
    point = edges.points[use][matched] @ rotation.T
    seen = point + translation
    focal = camera.diagonal()[:2]
    by_position = np.column_stack([normal * focal, -(normal * focal * seen[:, :2]).sum(1) / seen[:, 2]])
    by_position /= seen[:, 2:]
    jacobian = np.hstack([by_position, np.cross(point, by_position)])
    size = np.abs(found)
    if fine:  # Tukey: what is far off does not count at all.
        weight = np.where(size < 2.8, (1 - (size / 2.8) ** 2) ** 2, 0.0)
    else:  # Huber
        weight = np.minimum(1.0, 2.5 / np.maximum(size, 1e-6))
    return Step(jacobian, found, weight * np.where(rim, 0.8, 1.0), int(use.sum()))


def tilt_equations(rotation, up):
    """What the known tilt adds: the pad's own up should be the world's up."""
    n = rotation[:, 2]
    jacobian = np.zeros((3, 6))
    jacobian[:, 3:] = -np.array([[0, -n[2], n[1]], [n[2], 0, -n[0]], [-n[1], n[0], 0]])
    weight = (SIDEWAYS_PX / TILT_SIGMA_RAD) ** 2
    return weight * jacobian.T @ jacobian, weight * jacobian.T @ (up - n)


def fit(lab, rotation, translation, camera, edges, drawing, up, stages):
    """Levenberg-Marquardt over the stages. Returns the pose."""
    damping = 1e-2
    for search, step, rounds, fine in stages:
        light = colours(lab, rotation, translation, camera, drawing)
        for _ in range(rounds):
            found = look(lab, rotation, translation, camera, edges, light, search, step, fine)
            if found is None or (found.weight > 1e-4).sum() < 8:
                return rotation, translation
            hessian, gradient = found.normal_equations()
            if up is not None:
                extra = tilt_equations(rotation, up)
                hessian, gradient = hessian + extra[0], gradient + extra[1]
            floor = np.diag([1e-6] * 3 + [1e-5] * 3)
            change = np.linalg.solve(hessian + damping * np.diag(np.maximum(np.diag(hessian), 1e-6)) + floor, gradient)
            moved, turned = np.linalg.norm(change[:3]), np.linalg.norm(change[3:])
            change *= min(1.0, 0.25 * max(translation[2], 0.5) / max(moved, 1e-9), 0.22 / max(turned, 1e-9))
            new_rotation = cv2.Rodrigues(change[3:])[0] @ rotation
            new_translation = translation + change[:3]
            if new_translation[2] <= 0.12 or new_rotation[:, 2] @ new_translation >= -0.05:  # behind, or from below
                damping = min(damping * 10, 1e3)
                continue
            rotation, translation = new_rotation, new_translation
            damping = max(damping * 0.5, 1e-4)
            if moved < 3e-4 and turned < 3e-4:
                break
    return rotation, translation
