"""Add deliberate errors to a simulated detector stream. See docs/detections.md."""

import json
import math
import random
import sys
from contextlib import suppress
from copy import deepcopy


def apply_errors(message, plan, number, elapsed_s):
    """Return a Detection3DArray and (place in the image, x shift in metres) pairs.

    number counts the images that show something, from 1. elapsed_s starts at the first of them.
    Errors carries both from image to image. The input stays as it is.
    """
    start, end = plan.get('between_s', (0, math.inf))
    if not start <= elapsed_s < end:
        return message, []
    kind = plan['kind']
    every = plan.get('every', 1)
    dx = float(plan.get('x_m', 0))
    if kind == 'drift':
        dx = float(plan['x_m_s'] * (elapsed_s - start))
    out = deepcopy(message)
    originals, out.detections = out.detections, []
    changes = []
    for index, original in enumerate(originals):
        if 'share' in plan:
            selected = random.Random(f'{plan.get("seed", 0)}:{number}:{index}').random() < plan['share']
        else:
            # Count back from each multiple of every, including that image. All it shows is changed: with
            # sightings counted instead, every second one of two markers would always be the same marker.
            selected = -number % every < plan.get('burst', 1)
        if not selected or kind == 'duplicate':
            out.detections.append(original)
        if not selected:
            continue
        changes.append((index, dx))
        if kind == 'drop':
            continue
        changed = deepcopy(original) if kind == 'duplicate' else original
        poses = [changed.bbox.center, *(result.pose.pose for result in changed.results)]
        if kind == 'no_orientation':
            for pose in poses:
                q = pose.orientation
                q.x = q.y = q.z = q.w = math.nan
            for result in changed.results:
                for axis in range(3, 6):
                    result.pose.covariance[7 * axis] = math.inf
        else:
            for pose in poses:
                pose.position.x += dx
        out.detections.append(changed)
    return out, changes


class Errors:
    """The errors of one stream of images, for the relay and for replays."""

    def __init__(self, plan, warn):
        self.plan, self.warn = plan, warn
        self.last = None
        self._start_again()

    def _start_again(self):
        self.first, self.number, self.changed = None, 0, False

    def change(self, message):
        stamp = message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
        if self.last is not None and stamp < self.last:
            self.warn(f'image time went back by {(self.last - stamp) / 1e9:.2f} s: counting starts again')
            self._start_again()
        self.last = stamp
        if self.first is None:
            if not message.detections:
                return message, []
            self.first = stamp
            self.warn(f'first sighting at stamp_ns={stamp}: times count from here')
        self.number += bool(message.detections)
        elapsed = (stamp - self.first) / 1e9
        out, changes = apply_errors(message, self.plan, self.number, elapsed)
        self.changed = self.changed or bool(changes)
        if not self.changed and elapsed >= self.plan.get('between_s', (0, math.inf))[1]:
            self.warn('between_s is over and no sighting was changed')
            self.changed = True  # said once
        return out, changes


def main():
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import qos_profile_sensor_data
    from vision_msgs.msg import Detection3DArray

    source, output, settings = sys.argv[1:4]
    plan = json.loads(settings)
    with rclpy.init():
        node = rclpy.create_node('detection_errors')
        if not node.get_parameter('use_sim_time').value:
            raise ValueError('detection_errors requires use_sim_time')
        log = node.get_logger()
        log.warning(f'Adding simulated detection errors from {source} to {output}: {settings}')
        publisher = node.create_publisher(Detection3DArray, output, 50)
        errors = Errors(plan, log.warning)

        def relay(message):
            if not node.get_clock().ros_time_is_active or not node.get_clock().now().nanoseconds:
                return
            out, changes = errors.change(message)
            for index, dx in changes:
                log.info(f'stamp_ns={errors.last} image={errors.number} marker={index} {plan["kind"]} dx_m={dx}')
            publisher.publish(out)

        node.create_subscription(Detection3DArray, source, relay, qos_profile_sensor_data)
        with suppress(KeyboardInterrupt, ExternalShutdownException):
            rclpy.spin(node)


if __name__ == '__main__':
    main()
