"""Where the drone was when a camera image was taken. NOT IN USE YET, like flight_node, which sends what this reads.

TF alone would answer too often. It draws a straight line between any two poses that it has, also across a gap, and
in the one step where the map jumps that line is wrong. So this looks at the poses and jumps around the image first.

Ask for the ``mission`` frame and keep only that. Its origin moves with every jump, so what was worked out before a
jump is still right after it. A place kept in ``map`` is not.
"""

import math
from bisect import bisect_left
from collections import deque

from flight_interfaces_next.msg import VehicleState
from nav_msgs.msg import Odometry
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

GAP = 0.1  # s, between the two poses around the image
NEAR_JUMP = 0.1  # s. The contract's limit for a detection near a jump
KEPT = 10.0  # s, as long as TF keeps its transforms


class NoPose(Exception):
    """Nobody can say where the drone was. The text says why."""


class ImagePose:
    def __init__(self, node):
        self.poses = deque()  # (stamp, whether PX4 knew the pose), oldest first
        self.jumps = set()
        self.state_at = 0.0  # up to here every jump is known
        self.buffer = Buffer(node=node)
        self.listener = TransformListener(self.buffer, node)
        node.create_subscription(Odometry, 'flight/odometry', self._on_odometry, 50)
        node.create_subscription(VehicleState, 'flight/state', self._on_state, 50)

    def _on_odometry(self, msg):
        stamp = _seconds(msg.header.stamp)
        if self.poses and stamp < self.poses[-1][0]:
            self.poses.clear()  # the clock ran backwards
            self.jumps.clear()
        self.poses.append((stamp, math.isfinite(msg.pose.pose.position.x)))
        while self.poses[0][0] < stamp - KEPT:
            self.poses.popleft()

    def _on_state(self, msg):
        self.state_at = _seconds(msg.header.stamp)
        if jump := _seconds(msg.last_jump):
            self.jumps = {at for at in self.jumps if at > self.state_at - KEPT} | {jump}

    def look_up(self, frame, camera_frame, stamp):
        """The transform from ``camera_frame`` at ``stamp`` (of the image) to ``frame``. Raises NoPose."""
        at = _seconds(stamp)
        after = bisect_left(self.poses, (at, False))
        if self.state_at < at + NEAR_JUMP or after == len(self.poses):
            raise NoPose('too early to tell: ask again in a moment')
        after = self.poses[after]
        before = max((pose for pose in self.poses if pose[0] <= at), default=None)
        if before is None or after[0] - before[0] > GAP:
            raise NoPose('no pose from the time of the image')
        if not (before[1] and after[1]):
            raise NoPose('PX4 did not know its position at the time of the image')
        if any(abs(jump - at) <= NEAR_JUMP for jump in self.jumps):
            raise NoPose('the map jumped at the time of the image')
        try:
            return self.buffer.lookup_transform(frame, camera_frame, Time.from_msg(stamp))
        except TransformException as error:
            raise NoPose(str(error)) from error


def _seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9
