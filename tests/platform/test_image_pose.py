"""When ``ImagePose`` may answer, message by message. Whole flights are in test_flight_poses."""

import math
import sys

import pytest
import rclpy
from flight_interfaces_next.msg import VehicleState
from nav_msgs.msg import Odometry
from rclpy.time import Time
from tf2_msgs.msg import TFMessage

import edra_pytest

sys.path.insert(0, str(edra_pytest.repo_root() / 'src/px4_flight_adapter'))
from px4_flight_adapter.flight_messages import level, transform
from px4_flight_adapter.image_pose import ImagePose, NoPose

MS = 1_000_000


class Sent:
    """What flight_node sends. Times are ms after the start, and the start is a wall clock's: large numbers."""

    START = 1_700_000_000_000_000_000

    def __init__(self, node):
        self.poses = ImagePose(node)
        self.state(0)

    def stamp(self, ms, extra=0):
        return Time(nanoseconds=self.START + ms * MS + extra).to_msg()

    def state(self, ms, mission='a', jump=None, extra=0):
        msg = VehicleState(mission_id=mission)
        msg.header.stamp = self.stamp(ms)
        if jump is not None:
            msg.last_jump = self.stamp(jump, extra)
        self.poses._on_state(msg)

    def pose(self, ms, x, origin=0.0, known=True, tf=True):
        """The drone at x, and the mission's origin at ``origin``, both in map."""
        msg = Odometry()
        msg.header.stamp = self.stamp(ms)
        msg.pose.pose.position.x = float(x) if known else math.nan
        self.poses._on_odometry(msg)
        if tf and known:
            places = {'base_link': x} | ({} if origin is None else {'mission': origin, 'takeoff': origin})
            sent = [transform(child, 0.0, (float(at), 0.0, 0.0), level(0.0)) for child, at in places.items()]
            for item in sent:
                item.header.stamp = msg.header.stamp
            self.poses._on_tf(TFMessage(transforms=sent))

    def later(self, ms, **state):
        """Time goes on, so that nothing is too early."""
        self.pose(ms, 0.0)
        self.state(ms, **state)

    def x(self, ms, frame='mission', extra=0):
        return self.poses.look_up(frame, 'base_link', self.stamp(ms, extra)).transform.translation.x


@pytest.fixture
def sent():
    rclpy.init(domain_id=178)
    node = rclpy.create_node('images')
    try:
        yield Sent(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_between_two_good_poses(sent):
    for ms in range(0, 200, 10):
        sent.pose(ms, 5.0 + ms / 100, origin=5.0)
    sent.state(300)
    assert sent.x(55) == pytest.approx(0.55, abs=1e-6)
    assert sent.x(60) == pytest.approx(0.6, abs=1e-6)
    assert sent.x(55, 'map') == pytest.approx(5.55, abs=1e-6)
    with pytest.raises(NoPose, match='too early'):
        sent.x(91)
    with pytest.raises(NoPose, match='no pose from the time'):
        sent.x(-1)


def test_not_from_one_mission_into_the_next(sent):
    sent.pose(0, 4.0, origin=0.0)
    sent.state(5, mission='')
    sent.pose(20, 4.0, origin=None)
    sent.state(25, mission='b')
    sent.pose(40, 4.0, origin=4.0)
    sent.later(500, mission='b')
    for ms in (2, 10, 20, 22, 30, 39):
        with pytest.raises(NoPose, match='mission'):
            sent.x(ms)


def test_not_long_after_one_mission_and_long_before_the_next(sent):
    sent.pose(0, 4.0, origin=0.0)
    sent.state(5, mission='')
    for ms in range(10, 1000, 10):
        sent.pose(ms, 4.0, origin=None)
    sent.state(1000, mission='b')
    sent.pose(1005, 4.0, origin=4.0)
    sent.state(1500, mission='b')
    with pytest.raises(NoPose, match='no mission'):
        sent.x(500)
    assert sent.x(500, 'map') == pytest.approx(4.0)


def test_not_when_the_next_mission_begins_at_the_same_place(sent):
    """Nothing in the transforms changes."""
    sent.pose(0, 4.0)
    sent.state(5, mission='')
    sent.state(6, mission='b')
    sent.pose(20, 4.0)
    sent.later(500, mission='b')
    with pytest.raises(NoPose, match='mission'):
        sent.x(10)


def test_not_across_a_gap_in_the_transforms_alone(sent):
    """Every pose is there, but some of the transforms got lost."""
    for ms in range(0, 400, 10):
        sent.pose(ms, 1.0 if 100 < ms < 300 else 0.0, tf=not 100 < ms < 300)
    sent.state(600)
    with pytest.raises(NoPose, match='no pose from the time'):
        sent.x(200)
    assert sent.x(95) == pytest.approx(0.0)


def test_the_gap_may_be_a_tenth_of_a_second_and_no_nanosecond_more(sent):
    sent.pose(0, 0.0)
    sent.pose(100, 1.0)
    sent.pose(201, 1.0)
    sent.later(600)
    assert sent.x(50) == pytest.approx(0.5, abs=1e-6)
    with pytest.raises(NoPose, match='no pose from the time'):
        sent.x(150)


def test_not_when_px4_did_not_know_one_pose_in_between(sent):
    sent.pose(0, 0.0)
    sent.pose(10, 0.0, known=False)
    sent.pose(20, 0.0)
    sent.later(600)
    for ms in (5, 10, 15):
        with pytest.raises(NoPose, match='did not know'):
            sent.x(ms)
    sent.pose(700, 0.0)
    sent.pose(710, 0.0, tf=False)  # these transforms got lost, so 700 and 730 are the two around 705
    sent.pose(720, 0.0, known=False)
    sent.pose(730, 0.0)
    sent.later(1300)
    with pytest.raises(NoPose, match='did not know'):
        sent.x(705)


@pytest.mark.parametrize('side', [-1, 1])
def test_a_jump_a_tenth_of_a_second_away_is_near(sent, side):
    for ms in range(0, 600, 10):
        sent.pose(ms, 0.0)
    sent.state(700, jump=300)
    with pytest.raises(NoPose, match='jumped'):
        sent.x(300 + side * 100)
    assert sent.x(300 + side * 100, extra=side) == pytest.approx(0.0)


def test_the_answer_waits_until_a_jump_right_after_the_image_is_known(sent):
    """A state may be younger than the newest pose. Then it does not know yet what that pose will bring."""
    for ms in range(0, 400, 10):
        sent.pose(ms, 0.0)
    sent.state(399)
    with pytest.raises(NoPose, match='too early'):
        sent.x(300)
    sent.state(401)
    with pytest.raises(NoPose, match='too early'):
        sent.x(300)
    sent.pose(400, 5.0, origin=5.0)
    assert sent.x(300) == pytest.approx(0.0)
    sent.state(410, jump=400)
    with pytest.raises(NoPose, match='jumped'):
        sent.x(300)


def test_not_when_the_mission_ends_right_after_the_image(sent):
    for ms in range(0, 600, 10):
        sent.pose(ms, 0.0)
    sent.state(300, mission='')
    sent.state(600, mission='')
    assert sent.x(199) == pytest.approx(0.0)
    with pytest.raises(NoPose, match='mission'):
        sent.x(200)


def test_not_across_a_moved_origin(sent):
    """The map jumped between two poses, and the state that says so did not arrive."""
    sent.pose(0, 0.0, origin=0.0)
    sent.pose(20, 3.0, origin=3.0)
    sent.later(600)
    with pytest.raises(NoPose, match='jumped'):
        sent.x(10)


def test_goes_on_after_the_clock_ran_backwards(sent):
    for ms in range(50000, 50100, 10):
        sent.pose(ms, 9.0)
    for ms in range(100, 300, 10):
        sent.state(ms)
        sent.pose(ms, 2.0)
    sent.later(400)
    assert sent.x(255) == pytest.approx(2.0)
    with pytest.raises(NoPose):
        sent.x(50050)
