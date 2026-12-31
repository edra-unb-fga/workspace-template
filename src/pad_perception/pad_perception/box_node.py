"""Boxes of what a trained model sees in the camera picture, for pad_node.

In: camera pictures. Out: vision_msgs/Detection2DArray with the picture's stamp, one for every picture looked at,
also an empty one, in the coordinates of the camera's own picture.
"""

import threading
import time
from collections import deque
from dataclasses import replace

from cv_bridge import CvBridge
from diagnostic_msgs.msg import DiagnosticArray, KeyValue
from rclpy.node import Node
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

from camera_tools.perception import (
    DiagnosticSnapshot,
    LatestSlot,
    build_diagnostic_array,
    evaluate_freshness,
    stamp_ns,
)
from camera_tools.topics import CAMERA_IMAGE_TOPIC
from camera_tools.validation import image_error
from node_tools.parameters import fixed
from node_tools.qos import OBSERVATIONS, SENSOR
from node_tools.runtime import run, timer_clock

from .model import CPU, THREADS, Model

# The target map counts a sighting at most every 0.2 s, and a descent wants one younger than 0.5 s.
RATE_HZ = 5.0
RECENT_S = 5.0  # The rate on /diagnostics is over this long.


def message(header, boxes):
    out = Detection2DArray(header=header)
    for class_id, score, (left, top, right, bottom) in boxes:
        item = Detection2D(header=header)
        item.bbox.center.position.x, item.bbox.center.position.y = (left + right) / 2, (top + bottom) / 2
        item.bbox.size_x, item.bbox.size_y = right - left, bottom - top
        result = ObjectHypothesisWithPose()
        result.hypothesis.class_id, result.hypothesis.score = class_id, score
        item.results.append(result)
        out.detections.append(item)
    return out


class BoxNode(Node):
    def __init__(self):
        super().__init__('box_detector')
        # First what destroy_node() needs: it also runs when a wrong setting stops the start.
        self.latest = LatestSlot()
        self.worker = threading.Thread(target=self.work, daemon=True)
        self.model = Model(fixed(self, 'model', ''), fixed(self, 'provider', CPU), fixed(self, 'threads', THREADS))
        rate = float(fixed(self, 'rate_hz', RATE_HZ))
        if not rate > 0:
            raise ValueError(f'rate_hz must be above 0, not {rate}')
        self.apart_ns = 0.9e9 / rate  # A tenth early: camera stamps are not evenly spaced.
        self.max_age = float(fixed(self, 'max_age_s', 0.5))  # As in every detector: an older picture is no use.
        self.quiet_s = 1 / rate + self.max_age  # So long without a picture looked at and /diagnostics says stale.
        self.bridge = CvBridge()
        self.looked_ns = None
        self.times = deque(maxlen=400)  # (when, milliseconds) of the pictures looked at
        self.snapshot = DiagnosticSnapshot('waiting', 0, time.monotonic(), time.monotonic(), 0, 0, 0)
        self.publisher = self.create_publisher(
            Detection2DArray, fixed(self, 'boxes_topic', '/perception/pads/boxes'), OBSERVATIONS
        )
        self.diagnostics = self.create_publisher(DiagnosticArray, '/diagnostics', OBSERVATIONS)
        self.create_subscription(Image, CAMERA_IMAGE_TOPIC, self.image, SENSOR)
        self.create_timer(0.2, self.health, clock=timer_clock(self))
        self.get_logger().info(
            f'{self.model.name} sha256 {self.model.checksum} on {self.model.provider}, '
            f'classes {", ".join(self.model.names)}, above {self.model.confidence}'
        )
        self.worker.start()

    def image(self, msg):
        self.latest.put(msg)

    def work(self):
        while not self.latest.is_closed:
            item = self.latest.take()
            if item is not None:
                self.process(*item)

    def no_use(self, stamp, received):
        """Whether this picture is of no use by now: it has no time stamp, or is older than max_age_s."""
        now = self.get_clock().now().nanoseconds
        age = evaluate_freshness(stamp, now, received, time.monotonic(), max_age_s=self.max_age)
        # A stamp a little ahead of this node's clock is not old: the clock topic can lag behind the camera.
        return age.reason not in ('ok', 'clock_rewind')

    def process(self, picture, received):
        """Look at this picture, unless it is too soon after the last one."""
        stamp = stamp_ns(picture.header)
        if self.looked_ns is not None and 0 <= stamp - self.looked_ns < self.apart_ns:
            return
        if self.no_use(stamp, received):
            self.snapshot = replace(self.snapshot, state='stale', last_received_wall_s=received)
            return
        self.looked_ns = stamp
        started = time.monotonic()
        try:
            if error := image_error(picture, depth=False, allow_mono8=True):
                raise ValueError(error)
            boxes = self.model.boxes(self.bridge.imgmsg_to_cv2(picture, desired_encoding='bgr8'))
            self.times.append((time.monotonic(), 1000 * (time.monotonic() - started)))
            if self.no_use(stamp, received):  # The model took too long for this one.
                stale = self.snapshot.stale_results + 1
                self.snapshot = replace(
                    self.snapshot, state='stale_result', stale_results=stale, last_received_wall_s=received
                )
                return
            self.publisher.publish(message(picture.header, boxes))
        except Exception as exc:  # This picture gets no answer; the next one may.
            state = f'rejected: {exc}'
            self.get_logger().warning(state, throttle_duration_sec=5.0)
            self.snapshot = replace(self.snapshot, state=state, last_received_wall_s=received)
            return
        self.snapshot = replace(
            self.snapshot,
            state='observed' if boxes else 'missing',
            last_accepted_stamp_ns=stamp,
            last_accepted_wall_s=received,
            last_received_wall_s=received,
            count=self.snapshot.count + bool(boxes),
            dropped_frames=self.latest.dropped_count,
        )

    def health(self):
        now = self.get_clock().now()
        out, _ = build_diagnostic_array(
            self.get_name(),
            'camera',
            self.snapshot,
            now_sim_ns=now.nanoseconds,
            now_wall_s=time.monotonic(),
            max_age_s=self.quiet_s,
            now_msg=now.to_msg(),
        )
        recent = sorted(ms for when, ms in list(self.times) if time.monotonic() - when < RECENT_S)
        values = {
            'pictures_per_s': f'{len(recent) / RECENT_S:.1f}',
            'time_ms': f'{recent[len(recent) // 2]:.1f}' if recent else '',
            'provider': self.model.provider,
            'threads': str(self.model.threads),
            'model': self.model.name,
            'sha256': self.model.checksum,
            'classes': ','.join(self.model.names),
        }
        out.status[0].values += [KeyValue(key=key, value=value) for key, value in values.items()]
        self.diagnostics.publish(out)

    def destroy_node(self):
        self.latest.close()
        if self.worker.is_alive():  # It never started when the start failed.
            self.worker.join(timeout=2)
        return super().destroy_node()


def main():
    try:
        run(BoxNode)
    except ValueError as exc:  # A wrong model or setting: one line says what to do.
        raise SystemExit(f'box_node: {exc}') from exc
