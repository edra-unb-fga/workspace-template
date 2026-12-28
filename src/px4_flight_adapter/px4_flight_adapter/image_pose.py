"""Where the drone was when a camera image was taken. flight_node sends what this reads.

TF alone would answer too often. It draws a straight line between any two transforms that it has: across a gap, across
a jump of the map, and from one mission into the next. So this looks at the two around the image first.

Ask for the ``mission`` frame and keep only that. Its origin moves with every jump, so what was worked out before a
jump is still right after it. A place kept in ``map`` is not. The camera must be fixed to the drone: only
``/tf_static`` says where it sits.
"""

from bisect import bisect_left, bisect_right
from collections import deque
from operator import itemgetter

from flight_interfaces.msg import VehicleState
from rclpy.time import Time
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException

from camera_tools.qos import FLIGHT_HISTORY, STATIC_TF, TF

# In whole nanoseconds, as the stamps are.
GAP = 100_000_000  # between the two transforms around the image. Not above NEAR_JUMP: the states must reach as far
NEAR_JUMP = 100_000_000  # the contract's limit for a detection near a jump
KEPT = 10_000_000_000  # as long as TF keeps its transforms

when = itemgetter(0)


class NoPose(Exception):
    """Nobody can say where the drone was. The text says why."""


class NotYet(NoPose):
    """A later state can still supply the missing history."""


class ImagePose:
    """Both histories count in the time when PX4 measured the position: that is the stamp of a state, too."""

    def __init__(self, node):
        # Each: (stamp, something), oldest first.
        self.sent = deque()  # flight_node's transforms, by the name of their frame
        self.states = deque()  # from here on: (the mission's ID, whether PX4 knew its position)
        self.jumps = set()
        self.late = set()  # the histories whose newest message came too late
        self.buffer = Buffer(node=node)
        self.fixed = {}  # what /tf_static said. Each comes only once, and clearing the buffer loses them
        node.create_subscription(
            TFMessage,
            '/tf_static',
            self._on_tf_static,
            STATIC_TF,
        )
        # The same message goes into the buffer and into our own list, so they cannot have different gaps.
        node.create_subscription(TFMessage, '/tf', self._on_tf, TF)
        node.create_subscription(VehicleState, 'flight/state', self._on_state, FLIGHT_HISTORY)

    def _on_tf_static(self, msg):
        self.fixed |= {item.child_frame_id: item for item in msg.transforms}
        for item in self.fixed.values():
            self.buffer.set_transform_static(item, 'tf_static')

    def _on_tf(self, msg):
        frames = {item.child_frame_id: item for item in msg.transforms}
        if 'base_link' in frames and not self._remember(self.sent, frames['base_link'].header.stamp, frames):
            return
        for item in msg.transforms:
            self.buffer.set_transform(item, 'flight_node')

    def _on_state(self, msg):
        # Without a stamp there is no position yet.
        if _nanoseconds(msg.header.stamp) and self._remember(
            self.states, msg.header.stamp, (msg.mission_id, msg.position_valid)
        ):
            oldest = self.states[-1][0] - KEPT
            # A time of 0 means that there was no jump.
            self.jumps = {at for at in (*self.jumps, _nanoseconds(msg.last_jump)) if at and at > oldest}

    def _remember(self, history, stamp, item):
        """Returns False for a late one. After two in a row what was before is void: the stamps now count differently.

        Either the clock was set back, or a message from PX4 that was faster than all before it has corrected "now".
        """
        stamp = _nanoseconds(stamp)
        if not history or stamp >= history[-1][0]:
            self.late.discard(id(history))
        elif id(history) not in self.late:
            self.late.add(id(history))
            return False
        else:
            for old in (self.sent, self.states, self.jumps, self.late, self.buffer):
                old.clear()
            self._on_tf_static(TFMessage())
        history.append((stamp, item))
        while len(history) > 1 and history[1][0] < stamp - KEPT:
            history.popleft()
        return True

    def look_up(self, frame, camera_frame, stamp):
        """The transform from ``camera_frame`` at ``stamp`` (of the image) to ``frame``. Raises NoPose."""
        at = _nanoseconds(stamp)
        self._check(frame, at)
        try:
            return self.buffer.lookup_transform(frame, camera_frame, Time.from_msg(stamp))
        except TransformException as error:
            raise NoPose(str(error)) from error

    def _check(self, frame, at):
        if not self.states or self.states[-1][0] < at + NEAR_JUMP:
            raise NotYet('too early to tell: ask again in a moment')
        self._check_states(frame, at, at)  # while PX4 knows no position there are no transforms to look at
        (first, before), (last, after) = _around(self.sent, at)
        self._check_states(frame, first, last)
        if not all(frame in ('map', *sample) for sample in (before, after)):
            raise NoPose('no mission, or more than one, at the time of the image')
        if any(abs(jump - at) <= NEAR_JUMP for jump in self.jumps) or _origin(before) != _origin(after):
            raise NoPose('the map jumped at the time of the image')

    def _check_states(self, frame, first, last):
        """One mission and a known position, from the last state up to ``first`` to the first one from ``last`` on.

        There is a state for every change. Several can have the stamp of one position: then all of them count.
        """
        start, end = bisect_right(self.states, first, key=when), bisect_left(self.states, last, key=when)
        end = bisect_right(self.states, self.states[end][0], key=when)
        if not start:
            raise NoPose('no pose from the time of the image')
        start = bisect_left(self.states, self.states[start - 1][0], key=when)
        around = [item for _, item in list(self.states)[start:end]]
        if not all(known for _, known in around):
            raise NoPose('PX4 did not know its position at the time of the image')
        missions = {mission for mission, _ in around}
        if frame != 'map' and (len(missions) > 1 or '' in missions):
            raise NoPose('no mission, or more than one, at the time of the image')


def _around(history, at):
    """The last one up to this moment and the first one from it on. The same one twice if it fits exactly."""
    index = bisect_left(history, at, key=when)
    if index == len(history):
        raise NotYet('too early to tell: ask again in a moment')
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
