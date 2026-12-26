"""Add deliberate errors to a simulated detector stream. See docs/detections.md."""

import json
import math
import random
import sys
from contextlib import suppress
from copy import deepcopy


def apply_errors(message, plan, seen, elapsed_s):
    """Return a Detection3DArray and (sighting number, x shift in metres) pairs.

    seen counts original detections before this image. elapsed_s uses image stamps.
    No ROS runtime, mutable random state or changes to the input are needed for replay.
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
    for number, original in enumerate(originals, seen + 1):
        if 'share' in plan:
            selected = random.Random(f'{plan.get("seed", 0)}:{number}').random() < plan['share']
        else:
            # Count back from each multiple of every, including that sighting.
            selected = -number % every < plan.get('burst', 1)
        if not selected or kind == 'duplicate':
            out.detections.append(original)
        if not selected:
            continue
        changes.append((number, dx))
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


def main():
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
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
        first = None
        seen = 0

        def relay(message):
            nonlocal first, seen
            if not node.get_clock().ros_time_is_active or not node.get_clock().now().nanoseconds:
                return
            stamp = Time.from_msg(message.header.stamp).nanoseconds
            if first is None:
                first = stamp
            out, changes = apply_errors(message, plan, seen, (stamp - first) / 1e9)
            seen += len(message.detections)
            for number, dx in changes:
                log.info(f'stamp_ns={stamp} sighting={number} {plan["kind"]} dx_m={dx}')
            publisher.publish(out)

        node.create_subscription(Detection3DArray, source, relay, qos_profile_sensor_data)
        with suppress(KeyboardInterrupt, ExternalShutdownException):
            rclpy.spin(node)


if __name__ == '__main__':
    main()
