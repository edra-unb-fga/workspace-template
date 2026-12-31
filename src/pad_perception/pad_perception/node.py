"""Reports the place of each pad that a detector boxed, from the pad's drawing and real size.

In: camera pictures, their calibration and boxes with a class (vision_msgs/Detection2DArray with the
picture's stamp). Out: Detection3DArray by the rules in docs/detections.md, on /perception/pads/.
"""

import math
import os
import sys
from collections import deque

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


def load(classes, files, widths, heights):
    """{class: Drawing} from the four parameter lists."""
    if not classes or not len(classes) == len(files) == len(widths) == len(heights):
        raise ValueError('classes, drawings, widths_m and heights_m must be lists of one length, not empty')
    drawings = {}
    for class_id, name, width, height in zip(classes, files, widths, heights, strict=True):
        size = (float(width), float(height))
        if not all(0 < side < math.inf for side in size):
            raise ValueError(f'{class_id}: widths_m and heights_m must be positive numbers of metres')
        picture = drawing.picture(drawing.find(name), size, drawn.LONG_SIDE_PX / max(size))
        drawings[class_id] = drawn.prepare(picture, *size)
    return drawings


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
        self.drawings = load(
            *(
                list(fixed(self, name, default))
                for name, default in (('classes', ['']), ('drawings', ['']), ('widths_m', [0.0]), ('heights_m', [0.0]))
            )
        )
        self.level_frame = fixed(self, 'level_frame', 'map')  # A level frame gives the tilt; '' for none.
        self.pictures = deque(maxlen=30)  # waiting for their boxes
        self.boxes = deque(maxlen=30)  # waiting for their picture
        self.paired = {}  # picture stamp -> boxes
        self.last = {}  # class -> (stamp, rotation, translation) in the level frame, if there is one
        self.header = None
        self.create_subscription(
            Detection2DArray, fixed(self, 'boxes_topic', '/perception/pads/boxes'), self.boxed, OBSERVATIONS
        )

    # A picture is looked at once its boxes are there, not before.
    def image(self, msg):
        with self._state_lock:
            self.pictures.append(msg)
            self._pair()

    def boxed(self, msg):
        with self._state_lock:
            self.boxes.append(msg)
            self._pair()

    def _pair(self):
        for boxes in list(self.boxes):
            for picture in self.pictures:
                if picture.header.stamp == boxes.header.stamp:
                    self.boxes.remove(boxes)
                    stamp = stamp_ns(picture.header)
                    self.paired = {old: value for old, value in self.paired.items() if stamp - old < REMEMBER_NS}
                    self.paired[stamp] = boxes
                    super().image(picture)
                    break

    def process(self, image, infos, received_wall_s=None):
        self.header = image.header
        super().process(image, infos, received_wall_s)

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
        boxes = self.paired.get(stamp)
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

        detections, rejected = [], []
        for item in boxes.detections:
            best = max(item.results, key=lambda result: result.hypothesis.score, default=None)
            if best is None or best.hypothesis.class_id not in self.drawings:
                continue
            class_id, model = best.hypothesis.class_id, self.drawings[best.hypothesis.class_id]
            box = item.bbox
            x, y = box.center.position.x, box.center.position.y
            corners = np.array([[x - box.size_x / 2, y - box.size_y / 2], [x + box.size_x / 2, y + box.size_y / 2]])
            corners -= 0.5  # Boxes count from the edge of the first pixel, OpenCV from its middle.
            if distorted:
                corners = cv2.undistortPoints(corners[:, None], camera, lens, P=camera)[:, 0]
            part = place.cut(frame, camera, (*corners[0], *corners[1]), up)
            last = self.last.get(class_id)
            if last is not None and stamp - last[0] < REMEMBER_NS:
                last = (turn @ last[1], turn @ last[2] + shift)
            else:
                last = None
            found = 'not_found' if part is None else place.find(part, model, last)
            if isinstance(found, str):
                rejected.append(f'{class_id}:{found}')
                self.last.pop(class_id, None)
                continue
            self.last[class_id] = (stamp, turn.T @ found.rotation, turn.T @ (found.translation - shift))
            known = found.heading_known
            detections.append(
                make_detection(
                    class_id,
                    min(1.0, max(best.hypothesis.score, 1e-3)),
                    found.translation,
                    found.covariance if known else found.covariance[:3, :3],
                    orientation=quaternion(found.rotation) if known else None,
                    size=(model.width, model.height, 0.0),
                )
            )
        return Findings(
            detections,
            nothing='pose_rejected' if rejected else 'missing',
            extra=(('rejected', ','.join(rejected)), ('tilt_known', str(level is not None).lower())),
        )

    def no_findings(self):
        return (('rejected', ''), ('tilt_known', 'false'))


def main():
    run(PadNode)
