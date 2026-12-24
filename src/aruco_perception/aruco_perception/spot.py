"""Example of a second detector: a bright round spot. It knows what and where, not which way it faces."""

import math

import cv2
import numpy as np

from camera_tools.detections import make_detection
from camera_tools.detector import DetectorNode, Findings, run

MIN_DIAMETER_PX = 8.0
EDGE_ERROR_PX = 1.0  # The outline follows whole pixels.


class SpotNode(DetectorNode):
    def __init__(self):
        super().__init__('spot_observer', '/perception/spot')

    def setup(self):
        self.diameter = float(self.declare_parameter('diameter_m', 0.3).value)
        self.threshold = int(self.declare_parameter('threshold', 200).value)

    def detect(self, frame, info):
        height, width = frame.shape
        bright = cv2.threshold(frame, self.threshold, 255, cv2.THRESH_BINARY)[1]
        detections = []
        for outline in cv2.findContours(bright, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0]:
            x, y, w, h = cv2.boundingRect(outline)
            if min(w, h) < MIN_DIAMETER_PX or x == 0 or y == 0 or x + w == width or y + h == height:
                continue  # Too small, or cut off by the edge of the image.
            axes = cv2.fitEllipse(outline)[1]
            if abs(cv2.contourArea(outline) / (math.pi / 4 * axes[0] * axes[1]) - 1) > 0.1:
                continue  # Not round.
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


def main():
    run(SpotNode)
