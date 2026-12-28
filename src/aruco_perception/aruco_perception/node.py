"""Finds ArUco markers of one size and reports them by the rules in docs/detections.md."""

import math

import cv2
import numpy as np
from visualization_msgs.msg import Marker, MarkerArray

from camera_tools.detections import make_detection
from camera_tools.detector import DetectorNode, Findings, run
from camera_tools.qos import OBSERVATIONS

from .geometry import CORNER_ERROR_PX, pose_candidates, pose_covariance, quaternion_from_matrix


def format_decode_counts(counts):
    return ','.join(f'{marker_id}:{count}' for marker_id, count in sorted(counts.items()))


def diagnostic_fields(error, visible_ids, decode_counts=None, rejected_ids=()):
    rejected = (('rejected_marker_ids', ','.join(map(str, rejected_ids))),) if rejected_ids else ()
    return (
        *rejected,
        ('reprojection_error_px', str(error)),
        ('visible_marker_ids', ','.join(map(str, visible_ids))),
        ('decoded_marker_counts', format_decode_counts(decode_counts or {})),
    )


class ArucoNode(DetectorNode):
    distortion_models = (*DetectorNode.distortion_models, 'equidistant')

    def __init__(self):
        super().__init__('aruco_observer', '/perception/aruco')

    def setup(self):
        self.size = float(self.declare_parameter('marker_size_m', 0.5).value)
        self.corner_error = float(self.declare_parameter('corner_error_px', CORNER_ERROR_PX).value)
        if not 0.0 < self.corner_error < math.inf:
            raise ValueError('corner_error_px must be a positive number of pixels')
        self.dictionary_name = self.declare_parameter('dictionary', 'DICT_4X4_50').value
        target = int(self.declare_parameter('target_id', 7).value)
        self.targets = set(self.declare_parameter('target_ids', [target]).value or ())
        if not self.targets:
            raise ValueError('target_ids is empty: name at least one marker, or leave it out to use target_id')
        dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, self.dictionary_name))
        parameters = cv2.aruco.DetectorParameters()
        parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.detector = cv2.aruco.ArucoDetector(dictionary, parameters)
        self.markers = self.create_publisher(MarkerArray, '/perception/aruco/markers', OBSERVATIONS)
        self._decode_counts: dict[int, int] = {}

    @property
    def last_error(self):
        return float(dict(self.snapshot.extra)['reprojection_error_px'])

    def no_findings(self):
        return diagnostic_fields(float('inf'), (), self._decode_counts)

    def detect(self, frame, info):
        corners, ids, _ = self.detector.detectMarkers(frame)
        visible_ids = list(map(int, ids.flatten())) if ids is not None else []
        with self._state_lock:
            for marker_id in set(visible_ids):
                self._decode_counts[marker_id] = self._decode_counts.get(marker_id, 0) + 1
            decode_counts = dict(self._decode_counts)
        matrix = np.asarray(info.k, dtype=np.float64).reshape(3, 3)
        distortion = np.asarray(info.d, dtype=np.float64)
        detections, errors, rejected_ids = [], [], []
        for square, marker_id in zip(corners, visible_ids, strict=True):
            if marker_id not in self.targets:
                continue
            candidates = pose_candidates(square, self.size, matrix, distortion, distortion_model=info.distortion_model)
            if not candidates:
                rejected_ids.append(marker_id)
                continue
            error, rotation, translation = candidates[0]
            detections.append(
                make_detection(
                    f'{self.dictionary_name}:{marker_id}',
                    1.0,
                    translation,
                    pose_covariance(
                        candidates,
                        self.size,
                        matrix,
                        distortion,
                        self.corner_error,
                        distortion_model=info.distortion_model,
                    ),
                    orientation=quaternion_from_matrix(cv2.Rodrigues(rotation)[0]),
                    size=(self.size, self.size, 0.0),
                )
            )
            errors.append(error)
        return Findings(
            detections,
            nothing='pose_rejected' if rejected_ids else 'missing',
            extra=diagnostic_fields(
                max(errors, default=float('inf')), sorted(visible_ids), decode_counts, sorted(rejected_ids)
            ),
        )

    def show(self, header, detections):
        drawing = MarkerArray(markers=[Marker(action=Marker.DELETEALL)])
        for index, detection in enumerate(detections):
            marker = Marker(header=header, id=index, ns='aruco', type=Marker.CUBE, action=Marker.ADD)
            marker.pose = detection.bbox.center
            marker.scale.x = marker.scale.y = self.size
            marker.scale.z = 0.005
            marker.color.g = 1.0
            marker.color.a = 0.65
            marker.lifetime.sec = 1
            drawing.markers.append(marker)
        self.markers.publish(drawing)


def main():
    run(ArucoNode)
