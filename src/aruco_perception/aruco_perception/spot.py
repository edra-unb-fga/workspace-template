"""Example of a second detector: a bright round spot. It knows what and where, not which way it faces."""

import math

import cv2
import numpy as np

from camera_tools.detections import make_detection
from camera_tools.detector import DetectorNode, Findings, run
from camera_tools.parameters import fixed

MIN_DIAMETER_PX = 12.0  # Smaller than this, a square looks round.
EDGE_ERROR_PX = 1.0  # The outline follows whole pixels.


class SpotNode(DetectorNode):
    def __init__(self):
        super().__init__('spot_observer', '/perception/spot')

    def setup(self):
        self.diameter = float(fixed(self, 'diameter_m', 0.3))
        self.threshold = int(fixed(self, 'threshold', 200))

    def detect(self, frame, info):
        bright = cv2.threshold(frame, self.threshold, 255, cv2.THRESH_BINARY)[1]
        detections = []
        for outline in cv2.findContours(bright, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0]:
            if min(cv2.boundingRect(outline)[2:]) >= MIN_DIAMETER_PX and _is_round(outline):
                detections.append(self._describe(outline, info))
        return Findings(detections)

    def _describe(self, outline, info):
        matrix = np.asarray(info.k, dtype=np.float64).reshape(3, 3)
        focal = (matrix[0, 0] + matrix[1, 1]) / 2
        points = cv2.undistortPoints(outline.astype(np.float64), matrix, np.asarray(info.d, dtype=np.float64))
        rays = np.concatenate([points.reshape(-1, 2), np.ones((len(points), 1))], axis=1)
        rays /= np.linalg.norm(rays, axis=1)[:, None]
        ray = rays.mean(axis=0)
        ray /= np.linalg.norm(ray)
        # A tilted disc looks narrower, but never longer: the longest radius gives the distance.
        radius_rad = math.acos((rays @ ray).min()) + 0.5 / focal  # From pixel centres to the edge.
        distance = self.diameter / 2 / math.tan(radius_rad)
        # One pixel moves the spot sideways a little and changes its distance a lot. A tilted
        # spot, and the tilt is not known, looks shifted by up to radius^2 / (2 * distance).
        tilt = (self.diameter / 2) ** 2 / (2 * distance)
        across = math.hypot(distance * EDGE_ERROR_PX / focal, tilt)
        along = math.hypot(distance * EDGE_ERROR_PX / (2 * radius_rad * focal), tilt)
        covariance = across**2 * np.eye(3) + (along**2 - across**2) * np.outer(ray, ray)
        return make_detection('bright_spot', 0.5, distance * ray, covariance, size=[self.diameter] * 3)


def _is_round(outline):
    """Return whether every point is on the ellipse that fits the outline best, to about a pixel."""
    (x, y), axes, angle = cv2.fitEllipse(outline)
    if not min(axes) >= MIN_DIAMETER_PX:
        return False
    turn = np.deg2rad(angle)
    points = (outline.reshape(-1, 2) - (x, y)) @ [[np.cos(turn), -np.sin(turn)], [np.sin(turn), np.cos(turn)]]
    radii = np.linalg.norm(points / (np.array(axes) / 2), axis=1)
    return np.abs(radii - 1).max() * min(axes) / 2 <= EDGE_ERROR_PX


def main():
    run(SpotNode)
