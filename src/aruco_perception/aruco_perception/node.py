"""Latest-frame calibrated observations in optical/body frames; never commands PX4."""

import copy
import threading
import time
from collections import deque
from dataclasses import replace

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.clock import Clock, ClockType
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from tf2_geometry_msgs import do_transform_pose
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose
from visualization_msgs.msg import Marker, MarkerArray

from camera_tools.perception import (
    DiagnosticSnapshot,
    LatestSlot,
    build_diagnostic_array,
    evaluate_freshness,
    stamp_ns,
)
from camera_tools.topics import CAMERA_IMAGE_TOPIC, CAMERA_INFO_TOPIC, OPTICAL_FRAME
from camera_tools.validation import calibration_error, image_error

from .geometry import pose_candidates, quaternion_from_matrix


def clear_markers():
    return MarkerArray(markers=[Marker(action=Marker.DELETEALL)])


def format_decode_counts(counts):
    return ','.join(f'{marker_id}:{count}' for marker_id, count in sorted(counts.items()))


def diagnostic_fields(error, visible_ids, decode_counts=None):
    return (
        ('reprojection_error_px', str(error)),
        ('visible_marker_ids', ','.join(map(str, visible_ids))),
        ('decoded_marker_counts', format_decode_counts(decode_counts or {})),
    )


class ArucoNode(Node):
    def __init__(self):
        super().__init__('aruco_observer')
        self.size = float(self.declare_parameter('marker_size_m', 0.5).value)
        self.dictionary_name = self.declare_parameter('dictionary', 'DICT_4X4_50').value
        self.target = int(self.declare_parameter('target_id', 7).value)
        self.max_age = float(self.declare_parameter('max_age_s', 0.5).value)
        self.optical_frame = self.declare_parameter('optical_frame', OPTICAL_FRAME).value
        self.body_frame = self.declare_parameter('body_frame', 'base_link').value
        dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, self.dictionary_name))
        parameters = cv2.aruco.DetectorParameters()
        parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.detector = cv2.aruco.ArucoDetector(dictionary, parameters)
        self.bridge = CvBridge()
        self.latest = LatestSlot()
        self.infos = deque(maxlen=64)
        self._state_lock = threading.RLock()
        self._stopped = False
        self._last_error = float('inf')
        self._decode_counts: dict[int, int] = {}
        started = time.monotonic()
        self._snapshot = DiagnosticSnapshot(
            state='waiting',
            last_accepted_stamp_ns=0,
            last_accepted_wall_s=started,
            last_received_wall_s=started,
            count=0,
            stale_results=0,
            dropped_frames=0,
            extra=diagnostic_fields(self._last_error, (), self._decode_counts),
        )
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.optical = self.create_publisher(Detection3DArray, '/perception/aruco/optical', 10)
        self.body = self.create_publisher(Detection3DArray, '/perception/aruco/body', 10)
        self.markers = self.create_publisher(MarkerArray, '/perception/aruco/markers', 10)
        self.diagnostics = self.create_publisher(DiagnosticArray, '/diagnostics', 10)
        self.create_subscription(Image, CAMERA_IMAGE_TOPIC, self.image, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, CAMERA_INFO_TOPIC, self.info, qos_profile_sensor_data)
        self.wall_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.2, self.health, clock=self.wall_clock)
        self.worker = threading.Thread(target=self.work, daemon=True)
        self.worker.start()

    @property
    def snapshot(self):
        with self._state_lock:
            return self._snapshot

    @property
    def state(self):
        return self.snapshot.state

    @property
    def count(self):
        return self.snapshot.count

    @property
    def stale_results(self):
        return self.snapshot.stale_results

    @property
    def last_stamp(self):
        return self.snapshot.last_accepted_stamp_ns

    @property
    def last_error(self):
        with self._state_lock:
            return self._last_error

    @property
    def last_wall(self):
        return self.snapshot.last_received_wall_s

    @last_wall.setter
    def last_wall(self, value):
        with self._state_lock:
            self._snapshot = replace(self._snapshot, last_received_wall_s=value)

    def _valid_image(self, msg, received):
        error = image_error(msg, depth=False, allow_mono8=True)
        if error:
            self._commit('rejected: ' + error, received)
            return False
        return True

    def image(self, msg):
        received = time.monotonic()
        with self._state_lock:
            if self._stopped or not self._valid_image(msg, received):
                return
            self.latest.put(msg, received)
            self._snapshot = replace(
                self._snapshot,
                last_received_wall_s=received,
                dropped_frames=self.latest.dropped_count,
            )

    def info(self, msg):
        with self._state_lock:
            self.infos.append(msg)

    def _safe_publish(self, publisher, message):
        with self._state_lock:
            if not self._stopped:
                publisher.publish(message)

    def health(self):
        # Never clear a newer observation's markers using an older health decision.
        with self._state_lock:
            if self._stopped:
                return
            snapshot = self._snapshot
            now = self.get_clock().now()
            out, state = build_diagnostic_array(
                'aruco_observer',
                'camera',
                snapshot,
                now_sim_ns=now.nanoseconds,
                now_wall_s=time.monotonic(),
                max_age_s=self.max_age,
                now_msg=now.to_msg(),
            )
            self._safe_publish(self.diagnostics, out)
            if state != 'observed':
                self._safe_publish(self.markers, clear_markers())

    def work(self):
        while not self.latest.is_closed:
            item = self.latest.take()
            if item is None:
                continue
            image, received = item
            with self._state_lock:
                infos = list(self.infos)
            try:
                self.process(image, infos, received)
            except Exception as exc:
                with self._state_lock:
                    if self._stopped:
                        return
                    state = 'rejected: ' + str(exc)
                    self._commit(state, received)
                    self.get_logger().warning(state)

    def _is_fresh(self, stamp, received):
        return evaluate_freshness(
            stamp,
            self.get_clock().now().nanoseconds,
            received,
            time.monotonic(),
            max_age_s=self.max_age,
        ).is_fresh

    def _commit(self, state, received, *, stamp=None, visible_ids=(), error=float('inf')):
        with self._state_lock:
            previous = self._snapshot
            self._snapshot = replace(
                previous,
                state=state,
                last_accepted_stamp_ns=previous.last_accepted_stamp_ns if stamp is None else stamp,
                last_accepted_wall_s=previous.last_accepted_wall_s if stamp is None else received,
                # Another image may have arrived while we were processing this one.
                last_received_wall_s=max(received, previous.last_received_wall_s),
                count=previous.count + (state == 'observed'),
                stale_results=previous.stale_results + (state == 'stale_result'),
                extra=diagnostic_fields(error, visible_ids, self._decode_counts),
            )
            self._last_error = error

    def process(self, image, infos, received_wall_s=None):
        received = time.monotonic() if received_wall_s is None else received_wall_s
        stamp = stamp_ns(image.header)
        with self._state_lock:
            if self._stopped:
                return
            if not self._is_fresh(stamp, received):
                self._commit('stale', received)
                return
        if image.header.frame_id != self.optical_frame:
            self._commit('unexpected_frame', received)
            return
        matching = [
            i
            for i in infos
            if i.header.frame_id == image.header.frame_id
            and i.width == image.width
            and i.height == image.height
            and abs(stamp_ns(i.header) - stamp) <= 50_000_000
        ]
        if not matching:
            self._commit('camera_info_mismatch', received)
            return
        info = min(matching, key=lambda i: abs(stamp_ns(i.header) - stamp))
        if calibration_error(info):
            self._commit('invalid_calibration', received)
            return
        if info.distortion_model not in ('plumb_bob', 'rational_polynomial', ''):
            self._commit('unsupported_distortion', received)
            return

        if not self._valid_image(image, received):
            return
        frame = self.bridge.imgmsg_to_cv2(image, desired_encoding='mono8')
        corners, ids, _ = self.detector.detectMarkers(frame)
        visible_ids = list(map(int, ids.flatten())) if ids is not None else []
        with self._state_lock:
            if self._stopped:
                return
            for marker_id in set(visible_ids):
                self._decode_counts[marker_id] = self._decode_counts.get(marker_id, 0) + 1
        optical = Detection3DArray(header=image.header)
        body = Detection3DArray(header=copy.deepcopy(image.header))
        body.header.frame_id = self.body_frame
        markers = clear_markers()
        state, error = 'missing', float('inf')
        if visible_ids.count(self.target) > 1:
            state = 'ambiguous_identity'
        elif self.target in visible_ids:
            square = corners[visible_ids.index(self.target)]
            state, error = self._estimate_pose(square, info, optical, body, markers)

        with self._state_lock:
            if self._stopped:
                return
            if not self._is_fresh(stamp, received):
                self._commit('stale_result', received)
                return
            self._commit(state, received, stamp=stamp, visible_ids=sorted(visible_ids), error=error)
            self._safe_publish(self.optical, optical)
            self._safe_publish(self.body, body)
            self._safe_publish(self.markers, markers)

    def _estimate_pose(self, square, info, optical, body, markers):
        k = np.asarray(info.k, dtype=np.float64).reshape(3, 3)
        d = np.asarray(info.d, dtype=np.float64)
        candidates = pose_candidates(square, self.size, k, d)
        if not candidates:
            return 'pose_rejected', float('inf')
        error, rotation, translation = candidates[0]
        r1 = cv2.Rodrigues(rotation)[0]
        if len(candidates) > 1 and candidates[1][0] - error < 0.1:
            r2 = cv2.Rodrigues(candidates[1][1])[0]
            angle = np.arccos(np.clip((np.trace(r1.T @ r2) - 1) / 2, -1, 1))
            if angle > np.deg2rad(15):
                return 'ambiguous_pose', float('inf')

        try:
            transform = self.tf.lookup_transform(
                self.body_frame,
                optical.header.frame_id,
                rclpy.time.Time.from_msg(optical.header.stamp),
                timeout=Duration(seconds=0.1),
            )
        except TransformException:
            return 'tf_unavailable', float('inf')

        detection = Detection3D(header=optical.header, id=str(self.target))
        result = ObjectHypothesisWithPose()
        result.hypothesis.class_id = f'{self.dictionary_name}:{self.target}'
        result.hypothesis.score = 1.0
        pose = result.pose.pose
        pose.position.x, pose.position.y, pose.position.z = map(float, translation)
        q = quaternion_from_matrix(r1)
        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = q
        detection.results = [result]
        detection.bbox.center = pose
        detection.bbox.size.x = detection.bbox.size.y = self.size
        converted = copy.deepcopy(detection)
        converted.header = body.header
        converted.results[0].pose.pose = do_transform_pose(pose, transform)
        converted.bbox.center = converted.results[0].pose.pose
        optical.detections.append(detection)
        body.detections.append(converted)

        marker = Marker(header=body.header, id=self.target, ns='aruco', type=Marker.CUBE, action=Marker.ADD)
        marker.pose = converted.bbox.center
        marker.scale.x = marker.scale.y = self.size
        marker.scale.z = 0.005
        marker.color.g = 1.0
        marker.color.a = 0.65
        marker.lifetime.sec = 1
        markers.markers.append(marker)
        return 'observed', error

    def destroy_node(self):
        with self._state_lock:
            self._stopped = True
            self.latest.close()
        self.worker.join(timeout=2)
        return super().destroy_node()


def main():
    rclpy.init()
    node = ArucoNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
