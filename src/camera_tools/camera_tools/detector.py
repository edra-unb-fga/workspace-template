"""The part every camera detector shares: which image to look at, and when to stay silent."""

import copy
import threading
import time
from collections import deque
from dataclasses import dataclass, replace

import rclpy
from cv_bridge import CvBridge
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.duration import Duration
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection3DArray

from camera_tools.detections import check_detection, in_frame
from camera_tools.perception import (
    DiagnosticSnapshot,
    LatestSlot,
    build_diagnostic_array,
    evaluate_freshness,
    stamp_ns,
)
from camera_tools.topics import CAMERA_IMAGE_TOPIC, CAMERA_INFO_TOPIC, OPTICAL_FRAME
from camera_tools.validation import calibration_error, image_error
from node_tools.parameters import fixed
from node_tools.qos import OBSERVATIONS, SENSOR
from node_tools.runtime import run as run, timer_clock

# A lens does not change from one image to the next, so the calibration of a recent image is as good as its own.
CALIBRATION_MAX_AGE_NS = 1_000_000_000


def calibration_for(image, infos):
    """Return the calibration that holds for an image, or None and the diagnostic state that says why not.

    A camera driver may publish it after the image, and this never waits: without the image's own calibration
    it takes the newest one, as long as all recent ones say the same.
    """
    stamp = stamp_ns(image.header)
    recent = [
        info
        for info in infos
        if info.header.frame_id == image.header.frame_id
        and (info.width, info.height) == (image.width, image.height)
        and abs(stamp_ns(info.header) - stamp) <= CALIBRATION_MAX_AGE_NS
    ]
    if not recent:
        return None, 'camera_info_mismatch'
    for info in recent:
        if stamp_ns(info.header) == stamp:
            return info, ''
    newest = max(recent, key=lambda info: stamp_ns(info.header))
    if any(_lens(info) != _lens(newest) for info in recent):
        return None, 'camera_info_changed'
    return newest, ''


def _lens(info):
    """All a CameraInfo says except when it was sent."""
    roi = info.roi
    return (
        info.distortion_model,
        *(tuple(values) for values in (info.d, info.k, info.r, info.p)),
        (info.binning_x, info.binning_y),
        (roi.x_offset, roi.y_offset, roi.width, roi.height, roi.do_rectify),
    )


@dataclass(frozen=True)
class Findings:
    """What ``detect`` saw in one image. No detections means that it looked and saw nothing."""

    detections: list
    nothing: str = 'missing'  # Diagnostic state that says why there are no detections.
    extra: tuple[tuple[str, str], ...] = ()


class DetectorNode(Node):
    """Show the newest image to ``detect`` and publish the findings; never commands PX4.

    A detector overrides ``setup`` and ``detect``. This class sets time and frame, pairs the
    image with its calibration, and publishes nothing for an image that was not looked at.
    """

    distortion_models = ('plumb_bob', 'rational_polynomial', '')
    encoding = 'mono8'  # What detect() gets. A detector that needs colour sets 'bgr8'.

    def __init__(self, name, topic):
        super().__init__(name)
        self.max_age = float(fixed(self, 'max_age_s', 0.5))
        self.optical_frame = fixed(self, 'optical_frame', OPTICAL_FRAME)
        self.body_frame = fixed(self, 'body_frame', 'base_link')
        self.bridge = CvBridge()
        self.latest = LatestSlot()
        self.infos = deque(maxlen=64)
        self._state_lock = threading.RLock()
        self._stopped = False
        self.worker = threading.Thread(target=self.work, daemon=True)
        self.setup()
        started = time.monotonic()
        self._snapshot = DiagnosticSnapshot(
            state='waiting',
            last_accepted_stamp_ns=0,
            last_accepted_wall_s=started,
            last_received_wall_s=started,
            count=0,
            stale_results=0,
            dropped_frames=0,
            extra=self.no_findings(),
        )
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.optical = self.create_publisher(Detection3DArray, f'{topic}/optical', OBSERVATIONS)
        self.body = self.create_publisher(Detection3DArray, f'{topic}/body', OBSERVATIONS)
        self.diagnostics = self.create_publisher(DiagnosticArray, '/diagnostics', OBSERVATIONS)
        self.create_subscription(Image, CAMERA_IMAGE_TOPIC, self.image, SENSOR)
        self.create_subscription(CameraInfo, CAMERA_INFO_TOPIC, self.info, SENSOR)
        self.create_timer(0.2, self.health, clock=timer_clock(self))
        self.worker.start()

    def setup(self):
        """Declare what to look for. Runs before the first image can arrive."""

    def detect(self, frame, info):
        """Return the Findings in one image. Raise if the image cannot be judged."""
        raise NotImplementedError

    def no_findings(self):
        """Extra diagnostic values while there is no result."""
        return ()

    def show(self, header, detections):
        """Draw the detections in the body frame. An empty list clears the drawing; its header may be None."""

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

    def health(self):
        # Never clear a newer observation's drawing using an older health decision.
        with self._state_lock:
            if self._stopped:
                return
            now = self.get_clock().now()
            out, state = build_diagnostic_array(
                self.get_name(),
                'camera',
                self._snapshot,
                now_sim_ns=now.nanoseconds,
                now_wall_s=time.monotonic(),
                max_age_s=self.max_age,
                now_msg=now.to_msg(),
            )
            self.diagnostics.publish(out)
            if state != 'observed':
                self.show(None, [])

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

    def _commit(self, state, received, *, stamp=None, extra=None):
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
                extra=self.no_findings() if extra is None else extra,
            )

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
        info, why = calibration_for(image, infos)
        if info is None:
            self._commit(why, received)
            return
        if calibration_error(info) or (info.distortion_model == 'equidistant' and len(info.d) != 4):
            self._commit('invalid_calibration', received)
            return
        if info.distortion_model not in self.distortion_models:
            self._commit('unsupported_distortion', received)
            return
        if not self._valid_image(image, received):
            return

        findings = self.detect(self.bridge.imgmsg_to_cv2(image, desired_encoding=self.encoding), info)
        for number, detection in enumerate(findings.detections, start=1):
            detection.header = image.header
            try:
                check_detection(detection)
            except ValueError as error:
                raise ValueError(f'detection {number}: {error}') from error
        optical = Detection3DArray(header=image.header, detections=findings.detections)
        state = 'observed' if optical.detections else findings.nothing
        body = self._in_body(optical)
        if body is None:
            state = 'tf_unavailable'

        with self._state_lock:
            if self._stopped:
                return
            if not self._is_fresh(stamp, received):
                self._commit('stale_result', received)
                return
            self._commit(state, received, stamp=stamp, extra=findings.extra)
            self.optical.publish(optical)
            # Without the mount there is no body position. An empty array would say "saw nothing".
            if body is not None:
                self.body.publish(body)
                self.show(body.header, body.detections)
            else:
                self.show(None, [])

    def _in_body(self, optical):
        header = copy.deepcopy(optical.header)
        header.frame_id = self.body_frame
        body = Detection3DArray(header=header)
        # Also for an image with nothing in it: silence must not depend on what was seen.
        try:
            transform = self.tf.lookup_transform(
                self.body_frame,
                optical.header.frame_id,
                rclpy.time.Time.from_msg(optical.header.stamp),
                timeout=Duration(seconds=0.1),
            )
        except TransformException:
            return None
        body.detections = [in_frame(detection, transform, header) for detection in optical.detections]
        return body

    def destroy_node(self):
        with self._state_lock:
            self._stopped = True
            self.latest.close()
        if self.worker.is_alive():  # It never started when setup() failed.
            self.worker.join(timeout=2)
        return super().destroy_node()
