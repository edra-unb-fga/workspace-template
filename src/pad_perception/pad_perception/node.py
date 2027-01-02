"""Reports the place of each pad that a detector boxed, from the pad's drawing and real size.

In: camera pictures, their calibration and boxes with a class (vision_msgs/Detection2DArray with the
picture's stamp). Out: Detection3DArray by the rules in docs/detections.md, on /perception/pads/.
"""

import json
import math
import os
import sys
import time
from collections import deque
from dataclasses import replace

import cv2
import numpy as np
import rclpy
from rclpy.duration import Duration
from tf2_ros import TransformException
from vision_msgs.msg import Detection2DArray

from camera_tools.detections import make_detection
from camera_tools.detector import DetectorNode, Findings, run
from camera_tools.perception import stamp_ns
from node_tools.parameters import fixed
from node_tools.qos import OBSERVATIONS

from . import drawn, place

# The platform reads drawings the same way for the simulator and here.
sys.path.append(os.path.join(os.environ.get('REFERENCE_PLATFORM_ROOT', '/opt/reference'), 'tools'))
import drawing

REMEMBER_NS = 1_000_000_000  # A pad's last place is tried first for this long.
QUIET_S = 5.0  # So long without an input and /diagnostics says which one.


def load(pads):
    """{class: Drawing} from a JSON string or list of {class, file, size_m} entries."""
    if isinstance(pads, str):
        if not pads:
            raise ValueError('pads must be a non-empty list of {class, file, size_m}')
        try:
            pads = json.loads(pads)
        except ValueError as exc:
            raise ValueError(f'pads: invalid JSON: {exc}') from exc
    if not isinstance(pads, list) or not pads:
        raise ValueError('pads must be a non-empty list of {class, file, size_m}')
    drawings = {}
    for index, item in enumerate(pads):
        if not isinstance(item, dict) or set(item) != {'class', 'file', 'size_m'}:
            raise ValueError(f'pads[{index}]: expected class, file and size_m')
        class_id, name, size = item['class'], item['file'], item['size_m']
        if not isinstance(class_id, str) or not class_id:
            raise ValueError(f'pads[{index}].class: must be a non-empty string')
        if class_id in drawings:
            raise ValueError(f'pads[{index}].class: duplicate class {class_id!r}')
        if not isinstance(name, str) or not name:
            raise ValueError(f'pads[{index}].file: must be a drawing file name')
        if (
            not isinstance(size, list)
            or len(size) != 2
            or any(
                isinstance(side, bool) or not isinstance(side, (int, float)) or not 0 < side < math.inf for side in size
            )
        ):
            raise ValueError(f'pads[{index}].size_m: must be [width, height] in metres above 0')
        sides = (float(size[0]), float(size[1]))
        picture = drawing.picture(drawing.find(name), sides, drawn.LONG_SIDE_PX / max(sides))
        drawings[class_id] = drawn.prepare(picture, *sides)
    return drawings


def straight_box(corners, camera, lens, size):
    """The box around a box once the lens is taken out, within the picture: from its corners and edge middles."""
    (left, top), (right, bottom) = corners
    around = [(x, y) for x in (left, (left + right) / 2, right) for y in (top, (top + bottom) / 2, bottom)]
    moved = cv2.undistortPoints(np.array(around)[:, None], camera, lens, P=camera)[:, 0]
    return np.clip([moved.min(0), moved.max(0)], -0.5, np.array(size) - 0.5)


def quaternion(rotation):
    vector = cv2.Rodrigues(rotation)[0].ravel()
    angle = np.linalg.norm(vector)
    return (*(0.5 * np.sinc(angle / (2 * np.pi)) * vector), math.cos(angle / 2))


def rotation_matrix(q):
    cross = np.array([[0.0, -q.z, q.y], [q.z, 0.0, -q.x], [-q.y, q.x, 0.0]])
    return np.eye(3) + 2 * q.w * cross + 2 * cross @ cross


class PadNode(DetectorNode):
    encoding = 'bgr8'

    def __init__(self):
        super().__init__('pad_observer', '/perception/pads')

    def setup(self):
        self.drawings = load(fixed(self, 'pads', ''))
        self.level_frame = fixed(self, 'level_frame', 'map')  # A level frame gives the tilt; '' for none.
        self.pictures = deque(maxlen=30)  # waiting for their boxes
        self.boxes = deque(maxlen=30)  # waiting for their picture
        self.paired = {}  # picture stamp -> boxes
        self.newest = 0  # the stamp of the newest picture handed on: nothing older is looked at after it
        self.heard = dict.fromkeys(('pictures', 'boxes', 'pairs'), time.monotonic())
        self.last = {}  # class -> (stamp, level frame known, poses), in the level frame if it is
        self.header, self.received = None, 0.0
        self.create_subscription(
            Detection2DArray, fixed(self, 'boxes_topic', '/perception/pads/boxes'), self.boxed, OBSERVATIONS
        )

    # A picture is looked at once its boxes are there, not before.
    def image(self, msg):
        with self._state_lock:
            self.heard['pictures'] = time.monotonic()
            self.pictures.append(msg)
            self._pair()

    def boxed(self, msg):
        with self._state_lock:
            self.heard['boxes'] = time.monotonic()
            self.boxes.append(msg)
            self._pair()

    def _pair(self):
        """Hand on the newest picture that has its boxes, each once, and never one older than the last."""
        now = self.get_clock().now().nanoseconds
        if 0 < now < self.newest - REMEMBER_NS:  # The clock was set back. 0 is no clock yet.
            self.newest = 0
        waiting = {stamp_ns(boxes.header): boxes for boxes in self.boxes}
        for picture in reversed(self.pictures):
            stamp = stamp_ns(picture.header)
            if stamp in waiting and stamp > self.newest:
                self.newest = stamp
                self.heard['pairs'] = time.monotonic()
                self.paired[stamp] = waiting[stamp]
                while len(self.paired) > 4:  # A picture that a newer one replaced leaves its boxes behind.
                    del self.paired[next(iter(self.paired))]
                super().image(picture)
                break
        for queue in (self.pictures, self.boxes):
            newer = [msg for msg in queue if stamp_ns(msg.header) > self.newest]
            queue.clear()
            queue.extend(newer)

    def health(self):
        with self._state_lock:
            now = time.monotonic()
            missing = [name for name in ('pictures', 'boxes') if now - self.heard[name] > QUIET_S]
            if not missing and now - self.heard['pairs'] > QUIET_S:
                missing = ['matching_stamps']
            kept = tuple(value for value in self._snapshot.extra if value[0] != 'missing_input')
            self._snapshot = replace(self._snapshot, extra=(*kept, ('missing_input', ','.join(missing))))
        super().health()

    def process(self, image, infos, received_wall_s=None):
        self.header = image.header
        self.received = time.monotonic() if received_wall_s is None else received_wall_s
        super().process(image, infos, self.received)

    def _spent_s(self, stamp):
        """How much of the picture's age limit has gone: by the clock of the pictures or of the computer."""
        return max(time.monotonic() - self.received, (self.get_clock().now().nanoseconds - stamp) / 1e9)

    def _level(self):
        """(rotation, translation) from the level frame to the camera when the picture was taken, or None."""
        if not self.level_frame:
            return None
        try:
            found = self.tf.lookup_transform(
                self.optical_frame,
                self.level_frame,
                rclpy.time.Time.from_msg(self.header.stamp),
                timeout=Duration(seconds=0.05),
            ).transform
        except TransformException:
            return None
        shift = found.translation
        return rotation_matrix(found.rotation), np.array([shift.x, shift.y, shift.z])

    def detect(self, frame, info):
        stamp = stamp_ns(self.header)
        with self._state_lock:
            boxes = self.paired.pop(stamp, None)
        if boxes is None:
            raise ValueError('no boxes for this picture')
        camera = np.array(info.k, float).reshape(3, 3)
        lens = np.array(info.d, float)
        distorted = lens.size > 0 and lens.any()
        if distorted:
            frame = cv2.undistort(frame, camera, lens)
        level = self._level()
        turn, shift = level if level else (np.eye(3), np.zeros(3))
        up = turn[:, 2] if level else None

        wanted, unknown = [], []
        for item in boxes.detections:
            best = max(item.results, key=lambda result: result.hypothesis.score, default=None)
            if best is None:
                continue
            if best.hypothesis.class_id in self.drawings:
                wanted.append((best.hypothesis, item.bbox))
            else:
                unknown.append(f'{best.hypothesis.class_id}:unknown_class')
        wanted.sort(key=lambda pair: -pair[0].score)

        detections, rejected, places = [], [], {}
        for number, (hypothesis, box) in enumerate(wanted):
            class_id, model = hypothesis.class_id, self.drawings[hypothesis.class_id]
            # Too late, nothing of this picture would be published.
            if number and self._spent_s(stamp) > 0.7 * self.max_age:
                rejected.append(f'{class_id}:no_time')
                continue
            x, y = box.center.position.x, box.center.position.y
            corners = np.array([[x - box.size_x / 2, y - box.size_y / 2], [x + box.size_x / 2, y + box.size_y / 2]])
            corners -= 0.5  # Boxes count from the edge of the first pixel, OpenCV from its middle.
            if distorted:
                corners = straight_box(corners, camera, lens, (info.width, info.height))
            part = place.cut(frame, camera, (*corners[0], *corners[1]), up)
            last = self._last_place(class_id, stamp, level, camera, corners.mean(0))
            found = 'not_found' if part is None else place.find(part, model, last)
            poses = places.setdefault(class_id, [])
            if isinstance(found, str):
                rejected.append(f'{class_id}:{found}')
                continue
            poses.append((turn.T @ found.rotation, turn.T @ (found.translation - shift)))
            known = found.heading_known
            detections.append(
                make_detection(
                    class_id,
                    min(1.0, max(hypothesis.score, 1e-3)),
                    found.translation,
                    found.covariance if known else found.covariance[:3, :3],
                    orientation=quaternion(found.rotation) if known else None,
                    outline=None if known else quaternion(found.rotation),
                    size=(model.width, model.height, 0.0),
                )
            )
        for class_id, poses in places.items():
            self.last[class_id] = (stamp, level is not None, poses)
        return Findings(
            detections,
            nothing='pose_rejected' if rejected else 'missing',
            # A detector may know more than pads: such a box does not make the picture 'pose_rejected'.
            extra=(('rejected', ','.join(rejected + unknown)), ('tilt_known', str(level is not None).lower())),
        )

    def _last_place(self, class_id, stamp, level, camera, centre):
        """Of this class's places in the last picture, the one seen nearest to the box, in this camera's axes."""
        then, leveled, poses = self.last.get(class_id, (0, False, ()))
        # A place from the camera's own axes says nothing in the level frame, and the other way round.
        if not 0 <= stamp - then < REMEMBER_NS or leveled != (level is not None):
            return None
        turn, shift = level if level else (np.eye(3), np.zeros(3))
        near = [(turn @ rotation, turn @ translation + shift) for rotation, translation in poses]
        near = [pose for pose in near if pose[1][2] > 0]
        return min(near, key=lambda pose: np.linalg.norm((camera @ pose[1])[:2] / pose[1][2] - centre), default=None)

    def no_findings(self):
        return (('rejected', ''), ('tilt_known', 'false'))


def main():
    run(PadNode)
