"""Where the drone was when a camera image was taken. NOT IN USE YET, like flight_node, which sends what this reads.

TF alone would answer too often. It draws a straight line between any two transforms that it has: across a gap, across
a jump of the map, and from one mission into the next. So this looks at the two around the image first.

Ask for the ``mission`` frame and keep only that. Its origin moves with every jump, so what was worked out before a
jump is still right after it. A place kept in ``map`` is not. The camera must be fixed to the drone: only
``/tf_static`` says where it sits.
"""

import math
from bisect import bisect_left
from collections import deque
from operator import itemgetter

from flight_interfaces_next.msg import VehicleState
from nav_msgs.msg import Odometry
from rclpy.time import Time
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException, TransformListener

# In whole nanoseconds, as the stamps are.
GAP = 100_000_000  # between the two transforms around the image
NEAR_JUMP = 100_000_000  # the contract's limit for a detection near a jump
KEPT = 10_000_000_000  # as long as TF keeps its transforms

when = itemgetter(0)


class NoPose(Exception):
    """Nobody can say where the drone was. The text says why."""


class ImagePose:
    def __init__(self, node):
        # Each: (stamp, something), oldest first.
        self.sent = deque()  # flight_node's transforms, by the name of their frame
        self.poses = deque()  # whether PX4 knew the pose
        self.missions = deque()  # from here on, the mission has this ID
        self.jumps = set()
        self.state_at = 0  # up to here every jump and mission is known
        self.buffer = Buffer(node=node)
        self.listener = TransformListener(self.buffer, node, static_only=True)
        # The same message goes into the buffer and into our own list, so they cannot have different gaps.
        node.create_subscription(TFMessage, '/tf', self._on_tf, 100)
        node.create_subscription(Odometry, 'flight/odometry', self._on_odometry, 50)
        node.create_subscription(VehicleState, 'flight/state', self._on_state, 50)

    def _on_tf(self, msg):
        frames = {item.child_frame_id: item for item in msg.transforms}
        if 'base_link' in frames:
            self._remember(self.sent, _nanoseconds(frames['base_link'].header.stamp), frames)
        for item in msg.transforms:
            self.buffer.set_transform(item, 'flight_node')

    def _on_odometry(self, msg):
        self._remember(self.poses, _nanoseconds(msg.header.stamp), math.isfinite(msg.pose.pose.position.x))

    def _on_state(self, msg):
        self.state_at = _nanoseconds(msg.header.stamp)
        if not self.missions or self.missions[-1][1] != msg.mission_id:
            self._remember(self.missions, self.state_at, msg.mission_id)
        if jump := _nanoseconds(msg.last_jump):
            self.jumps = {at for at in self.jumps if at > self.state_at - KEPT} | {jump}

    def _remember(self, history, stamp, item):
        if history and stamp < history[-1][0]:  # the clock ran backwards
            for old in (self.sent, self.poses, self.missions, self.jumps, self.buffer):
                old.clear()
        history.append((stamp, item))
        while len(history) > 1 and history[1][0] < stamp - KEPT:
            history.popleft()

    def look_up(self, frame, camera_frame, stamp):
        """The transform from ``camera_frame`` at ``stamp`` (of the image) to ``frame``. Raises NoPose."""
        at = _nanoseconds(stamp)
        self._check(frame, at)
        try:
            return self.buffer.lookup_transform(frame, camera_frame, Time.from_msg(stamp))
        except TransformException as error:
            raise NoPose(str(error)) from error

    def _check(self, frame, at):
        # Both: a state may be younger than the newest pose, and then it does not know yet what comes with that.
        if min(self.state_at, self.poses[-1][0] if self.poses else 0) < at + NEAR_JUMP:
            raise NoPose('too early to tell: ask again in a moment')
        (first, _), (last, _) = _around(self.poses, at)
        if not all(known for stamp, known in self.poses if first <= stamp <= last):
            raise NoPose('PX4 did not know its position at the time of the image')
        (first, before), (last, after) = _around(self.sent, at)
        if not all(known for stamp, known in self.poses if first <= stamp <= last):
            raise NoPose('PX4 did not know its position at the time of the image')
        missions = {name for stamp, name in self.missions if first < stamp <= at + NEAR_JUMP}
        missions |= {name for _, name in [pair for pair in self.missions if pair[0] <= first][-1:]}
        if len(missions) != 1 or not all(frame in ('map', *sample) for sample in (before, after)):
            raise NoPose('no mission, or more than one, at the time of the image')
        if any(abs(jump - at) <= NEAR_JUMP for jump in self.jumps) or _origin(before) != _origin(after):
            raise NoPose('the map jumped at the time of the image')


def _around(history, at):
    """The last one up to this moment and the first one from it on. The same one twice if it fits exactly."""
    index = bisect_left(history, at, key=when)
    if index == len(history):
        raise NoPose('too early to tell: ask again in a moment')
    after = history[index]
    before = after if after[0] == at else history[index - 1] if index else None
    if before is None or after[0] - before[0] > GAP:
        raise NoPose('no pose from the time of the image')
    return before, after


def _origin(frames):
    """Where the mission began, in map. It only moves when the map jumps."""
    return frames['mission'].transform.translation if 'mission' in frames else None


def _nanoseconds(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec
