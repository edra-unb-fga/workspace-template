"""Observe actual frames and CameraInfo, not merely names in the ROS graph."""

import argparse
import bisect
import json
import time
from collections import defaultdict, deque

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from camera_tools.perception import stamp_ns
from camera_tools.topics import (
    CAMERA_IMAGE_TOPIC,
    CAMERA_INFO_TOPIC,
    DEPTH_IMAGE_TOPIC,
    DEPTH_INFO_TOPIC,
    OPTICAL_FRAME,
)
from camera_tools.validation import calibration_error, image_error

ASSOCIATION_TOLERANCE_NS = 50_000_000
CALIBRATION_READY_TIMEOUT_S = 5.0
# BEST_AVAILABLE resolves when the subscription is created, so create it only after the publisher is discovered:
# it negotiates RELIABLE with the bridge and still matches BEST_EFFORT hardware drivers.
CAMERA_INFO_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_AVAILABLE,
    durability=DurabilityPolicy.VOLATILE,
    history=HistoryPolicy.KEEP_LAST,
    depth=128,
)


def for_camera(topic_or_frame, name):
    """The constants belong to the camera called `camera`. Another one has its name in that place."""
    return topic_or_frame.replace('camera', name, 1)


def wait_for_topic_publishers(node, topics, timeout_s):
    """Spin until every requested topic has a discovered publisher; return the topics still missing."""
    requested = set(topics)
    deadline = time.monotonic() + timeout_s
    missing = set(requested)
    while True:
        if not rclpy.ok():
            return missing
        missing = {topic for topic in requested if not node.get_publishers_info_by_topic(topic)}
        remaining = deadline - time.monotonic()
        if not missing or remaining <= 0:
            return missing
        rclpy.spin_once(node, timeout_sec=min(0.1, remaining))


def _nearest_stamp(sorted_stamps, target_ns):
    if not sorted_stamps:
        return None, None, None
    idx = bisect.bisect_left(sorted_stamps, target_ns)
    prev_ns = sorted_stamps[idx - 1] if idx > 0 else None
    next_ns = sorted_stamps[idx] if idx < len(sorted_stamps) else None
    candidates = []
    if prev_ns is not None:
        candidates.append(prev_ns - target_ns)
    if next_ns is not None:
        candidates.append(next_ns - target_ns)
    nearest_delta = min(candidates, key=lambda delta: (abs(delta), delta))
    return prev_ns, next_ns, nearest_delta


def analyze_association(
    images,
    calibrations,
    *,
    tolerance_ns=ASSOCIATION_TOLERANCE_NS,
    max_samples=5,
    info_regressions=0,
    drain_timed_out=False,
):
    """Associate image and calibration timestamps strictly in integer nanoseconds."""
    all_info_stamps = sorted(info_ns for info_ns, _, _ in calibrations)
    by_dim = defaultdict(list)
    for info_ns, width, height in calibrations:
        by_dim[(width, height)].append(info_ns)
    for stamps in by_dim.values():
        stamps.sort()
    max_info_gap_ns = (
        max(all_info_stamps[i] - all_info_stamps[i - 1] for i in range(1, len(all_info_stamps)))
        if len(all_info_stamps) >= 2
        else 0
    )
    first_info_ns = all_info_stamps[0] if all_info_stamps else None
    last_info_ns = all_info_stamps[-1] if all_info_stamps else None
    unmatched_count = 0
    samples = []

    for img_ns, img_w, img_h in images:
        prev_ns, next_ns, nearest_delta = _nearest_stamp(by_dim.get((img_w, img_h), ()), img_ns)
        if nearest_delta is not None and abs(nearest_delta) <= tolerance_ns:
            continue
        unmatched_count += 1
        if len(samples) >= max_samples:
            continue
        if first_info_ns is None:
            position = 'no_info'
        elif img_ns < first_info_ns:
            position = 'leading'
        elif img_ns > last_info_ns:
            position = 'trailing'
        else:
            position = 'interior'
        wrong_dims = sorted(
            [
                [iw, ih]
                for (iw, ih), stamps in by_dim.items()
                if (iw, ih) != (img_w, img_h)
                and (delta := _nearest_stamp(stamps, img_ns)[2]) is not None
                and abs(delta) <= tolerance_ns
            ]
        )
        samples.append(
            {
                'stamp_ns': img_ns,
                'width': img_w,
                'height': img_h,
                'position': position,
                'prev_same_dim_ns': prev_ns,
                'next_same_dim_ns': next_ns,
                'nearest_same_dim_delta_ns': nearest_delta,
                'wrong_dim_within_tol': wrong_dims,
            }
        )

    return {
        'total_images': len(images),
        'total_calibrations': len(calibrations),
        'unmatched_count': unmatched_count,
        'first_image_ns': images[0][0] if images else None,
        'last_image_ns': images[-1][0] if images else None,
        'first_info_ns': first_info_ns,
        'last_info_ns': last_info_ns,
        'max_info_gap_ns': max_info_gap_ns,
        'info_regressions': info_regressions,
        'drain_timed_out': bool(drain_timed_out),
        'samples': samples,
    }


def unmatched_frames(images, calibrations, *, tolerance_ns=ASSOCIATION_TOLERANCE_NS):
    return analyze_association(images, calibrations, tolerance_ns=tolerance_ns, max_samples=0)['unmatched_count']


class Probe(Node):
    def __init__(self, frame, depth=False, camera='camera'):
        super().__init__(f'{camera}_probe')
        self.frame = frame
        self.camera = camera
        self.image_count = self.info_count = self.depth_count = 0
        self.first_image_stamp = self.last_image_stamp = None
        self.last_info_stamp = self.last_depth_info_stamp = None
        self.info_regressions = self.depth_info_regressions = 0
        self.rgb_drain_timed_out = self.depth_drain_timed_out = False
        self.errors = []
        self.images, self.calibrations = deque(maxlen=4096), deque(maxlen=4096)
        self.depth_images, self.depth_calibrations = deque(maxlen=4096), deque(maxlen=4096)
        self.depth_required = depth
        self.calibration_subscriptions = []

    def subscribe_calibration(self):
        """Create CameraInfo subscriptions; call after publisher discovery so BEST_AVAILABLE resolves RELIABLE."""
        if self.calibration_subscriptions:
            return
        self.calibration_subscriptions.append(
            self.create_subscription(CameraInfo, for_camera(CAMERA_INFO_TOPIC, self.camera), self.info, CAMERA_INFO_QOS)
        )
        if self.depth_required:
            self.calibration_subscriptions.append(
                self.create_subscription(
                    CameraInfo, for_camera(DEPTH_INFO_TOPIC, self.camera), self.depth_info, CAMERA_INFO_QOS
                )
            )

    def check(self, msg):
        stamp = stamp_ns(msg.header)
        if not msg.header.frame_id or self.frame != msg.header.frame_id:
            self.errors.append(f'unexpected frame {msg.header.frame_id}')
        return stamp

    def image(self, msg):
        stamp = self.check(msg)
        if self.first_image_stamp is None:
            self.first_image_stamp = stamp
        if self.last_image_stamp is not None and stamp <= self.last_image_stamp:
            self.errors.append('image timestamp did not advance')
        self.last_image_stamp = stamp
        error = image_error(msg, depth=False)
        if error:
            self.errors.append(error)
        self.image_count += 1
        self.images.append((stamp, msg.width, msg.height))

    def info(self, msg):
        stamp = self.check(msg)
        if self.last_info_stamp is not None and stamp <= self.last_info_stamp:
            self.info_regressions += 1
        self.last_info_stamp = stamp
        error = calibration_error(msg)
        if error:
            self.errors.append(error)
        self.info_count += 1
        self.calibrations.append((stamp, msg.width, msg.height))

    def depth(self, msg):
        stamp = self.check(msg)
        if self.depth_images and stamp <= self.depth_images[-1][0]:
            self.errors.append('depth timestamp did not advance')
        error = image_error(msg, depth=True)
        if error:
            self.errors.append(error)
        self.depth_count += 1
        self.depth_images.append((stamp, msg.width, msg.height))

    def depth_info(self, msg):
        stamp = self.check(msg)
        if self.last_depth_info_stamp is not None and stamp <= self.last_depth_info_stamp:
            self.depth_info_regressions += 1
        self.last_depth_info_stamp = stamp
        error = calibration_error(msg)
        if error:
            self.errors.append('depth ' + error)
        self.depth_calibrations.append((stamp, msg.width, msg.height))


def observe(node, seconds, camera='camera'):
    image_topic, info_topic = for_camera(CAMERA_IMAGE_TOPIC, camera), for_camera(CAMERA_INFO_TOPIC, camera)
    depth_topic, depth_info_topic = for_camera(DEPTH_IMAGE_TOPIC, camera), for_camera(DEPTH_INFO_TOPIC, camera)

    # Image and CameraInfo have independent DDS discovery and delivery. Require
    # calibration readiness, give it a brief lead-in to buffer lagged leading
    # frames, then freeze the image window before draining trailing calibration.
    def ready():
        return node.calibrations and (not node.depth_required or node.depth_calibrations)

    def caught_up(images, infos):
        return not images or (infos and infos[-1][0] >= images[-1][0])

    def spin_until(done, duration):
        deadline = time.monotonic() + duration
        while rclpy.ok() and not done():
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                break
            rclpy.spin_once(node, timeout_sec=min(0.2, remaining))

    # One shared deadline covers publisher discovery and the first calibration messages. BEST_AVAILABLE resolves
    # at subscription time, so CameraInfo is only subscribed after its publisher(s) are discovered.
    ready_deadline = time.monotonic() + CALIBRATION_READY_TIMEOUT_S
    calibration_topics = [info_topic, *([depth_info_topic] if node.depth_required else [])]
    missing = wait_for_topic_publishers(node, calibration_topics, CALIBRATION_READY_TIMEOUT_S)
    if not rclpy.ok():
        return
    if missing:
        if info_topic in missing:
            node.errors.append('RGB calibration readiness timed out')
        if node.depth_required and depth_info_topic in missing:
            node.errors.append('depth calibration readiness timed out')
        return
    node.subscribe_calibration()
    spin_until(ready, max(0.0, ready_deadline - time.monotonic()))
    if not rclpy.ok():
        return
    if not ready():
        if not node.calibrations:
            node.errors.append('RGB calibration readiness timed out')
        if node.depth_required and not node.depth_calibrations:
            node.errors.append('depth calibration readiness timed out')
        return
    spin_until(lambda: False, 0.5)
    if not rclpy.ok():
        return
    subscriptions = [node.create_subscription(Image, image_topic, node.image, qos_profile_sensor_data)]
    if node.depth_required:
        subscriptions.append(node.create_subscription(Image, depth_topic, node.depth, qos_profile_sensor_data))
    spin_until(lambda: False, seconds)
    for subscription in subscriptions:
        node.destroy_subscription(subscription)
    spin_until(
        lambda: caught_up(node.images, node.calibrations) and caught_up(node.depth_images, node.depth_calibrations),
        1.0,
    )
    node.rgb_drain_timed_out = not caught_up(node.images, node.calibrations)
    node.depth_drain_timed_out = node.depth_required and not caught_up(node.depth_images, node.depth_calibrations)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--camera', default='camera', help='name of the camera in the vehicle file')
    parser.add_argument('--frame', help='expected frame, normally <camera>_optical_frame')
    parser.add_argument('--depth', action='store_true')
    parser.add_argument('--seconds', type=float, default=15)
    args = parser.parse_args()
    rclpy.init()
    node = Probe(args.frame or for_camera(OPTICAL_FRAME, args.camera), args.depth, args.camera)
    observe(node, args.seconds, args.camera)
    rgb_diag = analyze_association(
        node.images,
        node.calibrations,
        info_regressions=node.info_regressions,
        drain_timed_out=node.rgb_drain_timed_out,
    )
    if rgb_diag['unmatched_count']:
        node.errors.append('RGB image/calibration dimensions or timestamps do not associate')
        print(f'rgb_association_diag={json.dumps(rgb_diag, sort_keys=True)}')
    if args.depth:
        depth_diag = analyze_association(
            node.depth_images,
            node.depth_calibrations,
            info_regressions=node.depth_info_regressions,
            drain_timed_out=node.depth_drain_timed_out,
        )
        if depth_diag['unmatched_count']:
            node.errors.append('depth image/calibration dimensions or timestamps do not associate')
            print(f'depth_association_diag={json.dumps(depth_diag, sort_keys=True)}')
    ok = (
        node.image_count >= 2
        and node.info_count >= 1
        and (not args.depth or node.depth_count >= 2)
        and node.first_image_stamp is not None
        and node.last_image_stamp > node.first_image_stamp
        and not node.errors
    )
    duration = (node.last_image_stamp - node.first_image_stamp) / 1e9 if node.first_image_stamp is not None else 0
    fps = (node.image_count - 1) / duration if duration > 0 else 0
    print(
        f'image={node.image_count} info={node.info_count} depth={node.depth_count} depth_info={len(node.depth_calibrations)} fps={fps:.1f} errors={sorted(set(node.errors))}'
    )
    node.destroy_node()
    rclpy.try_shutdown()
    raise SystemExit(0 if ok else 1)
