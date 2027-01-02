"""A pad's drawing, prepared once: what to look for in a camera picture.

Pad axes, everywhere in this package: x to the right in the drawing, y to its top, z out of the pad.
"""

from dataclasses import dataclass, fields

import cv2
import numpy as np

LONG_SIDE_PX = 480  # The drawing is prepared from a picture of this size.
EDGE_POINTS = 360  # About how many places on inner edges are followed.


@dataclass
class Edges:
    """Places where the colour changes, as N points on the pad."""

    points: np.ndarray  # (N, 3) metres
    normals: np.ndarray  # (N, 3) unit vector in the pad plane, from the inner colour to the outer one
    inner: np.ndarray  # (N, 3) Lab
    outer: np.ndarray  # (N, 3) Lab; unknown on the rim, where the ground is outside
    clearance: np.ndarray  # (N,) metres to the next edge
    rim: np.ndarray  # (N,) bool: on the border of the pad

    def every(self, step):
        return Edges(*(getattr(self, field.name)[::step] for field in fields(self)))


@dataclass
class Drawing:
    width: float  # metres
    height: float
    turns: int  # How often it looks the same in one full turn: 1, 2 or 4.
    edges: Edges
    samples: np.ndarray  # (M, 3) points spread over the pad, for colours and likeness
    sample_lab: np.ndarray  # (M, 3)
    soft_lab: np.ndarray  # (M, 3) the same, blurred as much as the samples are apart
    views: list  # [(points (K, 3), ORB descriptors)] of the drawing at several sizes

    def corners(self):
        w, h = self.width / 2, self.height / 2
        return np.array([[-w, h, 0], [w, h, 0], [w, -h, 0], [-w, -h, 0]])


def _metres(pixels, shape, width, height):
    """Pixel indices (u, v) of the prepared picture as points on the pad."""
    x = ((pixels[:, 0] + 0.5) / shape[1] - 0.5) * width
    y = (0.5 - (pixels[:, 1] + 0.5) / shape[0]) * height
    return np.column_stack([x, y, np.zeros(len(x))])


def _lookup(image, pixels):
    u = np.clip(np.rint(pixels[..., 0]), 0, image.shape[1] - 1).astype(int)
    v = np.clip(np.rint(pixels[..., 1]), 0, image.shape[0] - 1).astype(int)
    return image[v, u]


def _rim(lab, width, height):
    """Points along the four sides."""
    rows, columns = lab.shape[:2]
    short = min(width, height)
    margin, step = 0.035 * short, max(0.025, short / 30)
    inside = max(0.01, 4 * width / columns)
    points, normals = [], []
    for normal, length, depth in (((0, 1), width, height), ((1, 0), height, width)):
        along = np.linspace(-length / 2 + margin, length / 2 - margin, max(4, round((length - 2 * margin) / step) + 1))
        for side in (-1, 1):
            out = side * np.array(normal, float)
            points.append(np.outer(along, np.abs(out[::-1])) + out * depth / 2)
            normals.append(np.tile(out, (len(along), 1)))
    points, normals = np.concatenate(points), np.concatenate(normals)
    near = points - inside * normals
    pixels = np.column_stack([(near[:, 0] / width + 0.5) * columns, (0.5 - near[:, 1] / height) * rows]) - 0.5
    three = np.zeros((len(points), 3))
    three[:, :2] = points
    out = np.zeros((len(points), 3))
    out[:, :2] = normals
    count = len(points)
    return Edges(
        three, out, _lookup(lab, pixels), np.zeros((count, 3)), np.full(count, 0.055 * short), np.ones(count, bool)
    )


def _inner_edges(lab, width, height):
    """Points on the edges inside the drawing, each with the colour on both sides and the room around it."""
    rows, columns = lab.shape[:2]
    smooth = cv2.GaussianBlur(lab, (0, 0), 1.1)
    found = cv2.Canny(smooth.astype(np.uint8), 20, 50, L2gradient=True)
    gx = cv2.Sobel(smooth, cv2.CV_32F, 1, 0)
    gy = cv2.Sobel(smooth, cv2.CV_32F, 0, 1)
    angle = 0.5 * np.arctan2(2 * (gx * gy).sum(2), (gx * gx - gy * gy).sum(2))  # Across the edge, in any channel.
    rim = 8
    v, u = np.nonzero(found[rim:-rim, rim:-rim])
    at = np.column_stack([u + rim, v + rim]).astype(float)
    if not len(at):
        return None
    across = np.column_stack([np.cos(angle[v + rim, u + rim]), np.sin(angle[v + rim, u + rim])])
    along = across[:, ::-1] * (-1, 1)
    # How far to the next edge, on either side.
    thick = cv2.dilate(found, np.ones((3, 3), np.uint8))
    reach = max(8, round(0.08 * min(rows, columns)))
    steps = np.arange(4, reach + 1)
    room = np.full(len(at), float(reach))
    for side in (-1, 1):
        ray = at[:, None, :] + side * steps[None, :, None] * across[:, None, :]
        inside = (ray >= 1).all(2) & (ray[..., 0] < columns - 1) & (ray[..., 1] < rows - 1)
        hit = (_lookup(thick, ray) > 0) | ~inside
        room = np.minimum(room, np.where(hit.any(1), steps[hit.argmax(1)], reach))
    # The colour on each side, at three places along the edge.
    depth = np.clip(0.45 * room, 2.5, 6.0)[:, None, None]
    offsets = np.array([-2.0, 0.0, 2.0])[None, :, None] * along[:, None, :]
    inner = _lookup(smooth, at[:, None, :] - depth * across[:, None, :] + offsets)
    outer = _lookup(smooth, at[:, None, :] + depth * across[:, None, :] + offsets)
    step = np.linalg.norm(outer.mean(1) - inner.mean(1), axis=1)
    uneven = np.maximum(
        np.linalg.norm(inner - inner.mean(1)[:, None], axis=2).max(1),
        np.linalg.norm(outer - outer.mean(1)[:, None], axis=2).max(1),
    )
    good = np.flatnonzero((step >= 14) & (uneven <= 0.55 * step))
    if not len(good):
        return None
    # The strongest of each square cell, with cells so large that about EDGE_POINTS remain.
    good = good[np.argsort(-step[good], kind='stable')]
    for cell in range(5, 40):
        _, first = np.unique(at[good].astype(int) // cell, axis=0, return_index=True)
        if len(first) <= EDGE_POINTS:
            break
    keep = good[np.sort(first)]
    normals = np.zeros((len(keep), 3))
    normals[:, :2] = across[keep] * (1, -1)  # Picture rows run down, the pad's y runs up.
    room = np.clip(room[keep] * width / columns, 0.014, 0.075 * min(width, height))
    return Edges(
        _metres(at[keep], lab.shape, width, height),
        normals,
        inner.mean(1)[keep],
        outer.mean(1)[keep],
        room,
        np.zeros(len(keep), bool),
    )


def _turns(lab, square):
    soft = cv2.GaussianBlur(lab, (0, 0), 3)

    def same(other):
        return (np.abs(soft - other).max(2) > 25).mean() < 0.004

    if not same(soft[::-1, ::-1]):
        return 1
    return 4 if square and same(np.rot90(soft)) else 2


def prepare(picture, width, height):
    """`picture` is the drawing in BGR, upright, with LONG_SIDE_PX on its longer side."""
    lab = cv2.cvtColor(picture, cv2.COLOR_BGR2LAB).astype(np.float32)
    rim, inner = _rim(lab, width, height), _inner_edges(lab, width, height)
    edges = (
        rim
        if inner is None
        else Edges(*(np.concatenate([getattr(rim, f.name), getattr(inner, f.name)]) for f in fields(Edges)))
    )
    # An even grid for colours and likeness.
    across, down = max(14, round(24 * width / height)), 24
    x, y = np.meshgrid(np.linspace(-0.475, 0.475, across) * width, np.linspace(-0.475, 0.475, down) * height)
    samples = np.column_stack([x.ravel(), y.ravel(), np.zeros(x.size)])
    rows, columns = lab.shape[:2]
    pixels = np.column_stack([(samples[:, 0] / width + 0.5) * columns, (0.5 - samples[:, 1] / height) * rows]) - 0.5
    sample_lab = _lookup(cv2.GaussianBlur(lab, (0, 0), 1.1), pixels)
    soft_lab = _lookup(cv2.GaussianBlur(lab, (0, 0), 0.02 * LONG_SIDE_PX), pixels)
    # Features of the drawing as large as it is prepared, and as small as it looks from far.
    orb = cv2.ORB_create(nfeatures=800, scaleFactor=1.15, nlevels=8, edgeThreshold=15, fastThreshold=10)
    gray = cv2.cvtColor(picture, cv2.COLOR_BGR2GRAY)
    views = []
    for side in (LONG_SIDE_PX, 200, 110):
        scale = side / max(gray.shape)
        small = gray if scale >= 1 else cv2.resize(gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        keypoints, descriptors = orb.detectAndCompute(small, None)
        if descriptors is not None and len(keypoints) >= 4:
            at = np.array([k.pt for k in keypoints])
            views.append((_metres(at, small.shape, width, height), descriptors))
    turns = _turns(lab, abs(width - height) < 0.01 * width)
    return Drawing(width, height, turns, edges, samples, sample_lab, soft_lab, views)
