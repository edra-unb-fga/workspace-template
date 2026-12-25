"""When ``ImagePose`` may answer, message by message. Whole flights are in test_flight_poses."""

import sys

import pytest
import rclpy
from flight_interfaces_next.msg import VehicleState
from rclpy.time import Time
from tf2_msgs.msg import TFMessage
from tf2_ros import StaticTransformBroadcaster

import edra_pytest

sys.path.insert(0, str(edra_pytest.repo_root() / 'src/px4_flight_adapter'))
from px4_flight_adapter.flight_messages import level, transform
from px4_flight_adapter.image_pose import ImagePose, NoPose

MS = 1_000_000


class Sent:
    """What flight_node sends. Times are ms after the start, and the start is a wall clock's: large numbers.

    A state has the time of the newest position in it, as a pose has.
    """

    START = 1_700_000_000_000_000_000

    def __init__(self, node):
        self.node = node
        self.poses = ImagePose(node)
        self.state(0)

    def stamp(self, ms, extra=0):
        return Time(nanoseconds=self.START + ms * MS + extra).to_msg()

    def state(self, ms, mission='a', jump=None, extra=0, known=True):
        msg = VehicleState(mission_id=mission, position_valid=known)
        msg.header.stamp = self.stamp(ms)
        if jump is not None:
            msg.last_jump = self.stamp(jump, extra)
        self.poses._on_state(msg)

    def pose(self, ms, x, origin=0.0):
        """The drone at x, and the mission's origin at ``origin``, both in map."""
        places = {'base_link': x} | ({} if origin is None else {'mission': origin, 'takeoff': origin})
        sent = [transform(child, 0.0, (float(at), 0.0, 0.0), level(0.0)) for child, at in places.items()]
        for item in sent:
            item.header.stamp = self.stamp(ms)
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


def test_the_place_of_the_camera_survives_a_clock_that_was_set_back(sent):
    """It comes once, over /tf_static, and nobody sends it again."""
    node, buffer = sent.node, sent.poses.buffer
    camera = transform('camera', 0.0, (0.5, 0.0, 0.0), level(0.0))
    camera.header.frame_id = 'base_link'
    sender = StaticTransformBroadcaster(node)
    sender.sendTransform(camera)
    for _ in range(50):
        if buffer.can_transform('base_link', 'camera', Time()):
            break
        rclpy.spin_once(node, timeout_sec=0.1)

    def x(ms):
        return sent.poses.look_up('mission', 'camera', sent.stamp(ms)).transform.translation.x

    sent.pose(5000, 1.0)
    sent.later(5200)
    assert x(5000) == pytest.approx(1.5)
    for ms in (100, 110, 120):
        sent.pose(ms, 2.0)
        sent.state(ms)
    sent.later(300)
    assert x(120) == pytest.approx(2.5)


def test_between_two_good_poses(sent):
    for ms in range(0, 200, 10):
        sent.pose(ms, 5.0 + ms / 100, origin=5.0)
    sent.state(300)
    assert sent.x(55) == pytest.approx(0.55, abs=1e-6)
    assert sent.x(60) == pytest.approx(0.6, abs=1e-6)
    assert sent.x(55, 'map') == pytest.approx(5.55, abs=1e-6)
    with pytest.raises(NoPose, match='too early'):
        sent.x(201)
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


def test_not_when_nobody_said_that_the_first_mission_ended(sent):
    sent.pose(0, 4.0)
    sent.pose(20, 4.0)
    sent.state(20, mission='b')
    sent.later(500, mission='b')
    with pytest.raises(NoPose, match='more than one'):
        sent.x(10)


@pytest.mark.parametrize('last', [{'mission': ''}, {'known': False}])
def test_all_states_with_the_time_of_the_second_pose_count(sent, last):
    sent.pose(0, 4.0)
    sent.pose(20, 4.0)
    sent.state(20)
    sent.state(20, **last)
    sent.later(500)
    with pytest.raises(NoPose):
        sent.x(10)


def test_no_jump_is_not_a_jump_at_the_start_of_the_clock(sent):
    """In simulation the clock begins at 0."""
    sent.START = 0
    sent.poses.states.clear()
    for ms in range(10, 200, 10):
        sent.pose(ms, 4.0)
    sent.state(10)
    sent.later(500)
    assert sent.x(55) == pytest.approx(4.0)


def test_not_when_the_next_mission_begins_at_the_same_place(sent):
    """Nothing in the transforms changes."""
    sent.pose(0, 4.0)
    sent.state(5, mission='')
    sent.state(6, mission='b')
    sent.pose(20, 4.0)
    sent.later(500, mission='b')
    with pytest.raises(NoPose, match='mission'):
        sent.x(10)


def test_not_before_the_mission_began(sent):
    """It begins on the ground, where the drone does not move: the poses alone look the same before and after."""
    sent.state(1000, mission='')
    sent.pose(1010, 4.0)
    sent.state(1020, mission='b')
    sent.pose(1030, 4.0)
    sent.pose(1040, 4.0)
    sent.later(1200, mission='b')
    for ms in (1010, 1011, 1020, 1029):
        with pytest.raises(NoPose, match='mission'):
            sent.x(ms)
    assert sent.x(1031) == pytest.approx(4.0)


def test_not_between_two_positions_when_the_mission_begins_there(sent):
    """Both states know no newer position than the one at 20."""
    sent.pose(0, 4.0)
    sent.pose(20, 4.0)
    sent.state(20, mission='')
    sent.state(20, mission='b')
    sent.pose(40, 4.0)
    sent.later(500, mission='b')
    with pytest.raises(NoPose, match='mission'):
        sent.x(30)


def test_an_image_from_before_the_end_of_a_mission_still_counts(sent):
    """What the state says is true from its own position on, whenever it was sent."""
    for ms in range(0, 300, 10):
        sent.pose(ms, 1.0)
    sent.state(160)
    sent.state(200, mission='')
    sent.state(400, mission='')
    assert sent.x(155) == pytest.approx(1.0)
    with pytest.raises(NoPose, match='mission'):
        sent.x(205)


def test_not_across_a_gap_in_the_transforms_alone(sent):
    """PX4 knew its position all the time, but some of the transforms got lost."""
    for ms in (*range(0, 110, 10), *range(300, 400, 10)):
        sent.pose(ms, 0.0)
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


def test_not_when_px4_did_not_know_one_position_in_between(sent):
    sent.pose(0, 0.0)
    sent.state(10, known=False)
    sent.state(20)
    sent.pose(20, 0.0)
    sent.pose(30, 0.0)
    sent.state(100)
    sent.state(200, known=False)  # and then for longer
    sent.state(400, known=False)
    for ms in (5, 10, 15, 210, 300):
        with pytest.raises(NoPose, match='did not know'):
            sent.x(ms)
    assert sent.x(25) == pytest.approx(0.0)


@pytest.mark.parametrize('side', [-1, 1])
def test_a_jump_a_tenth_of_a_second_away_is_near(sent, side):
    for ms in range(0, 600, 10):
        sent.pose(ms, 0.0)
    sent.state(700, jump=300)
    with pytest.raises(NoPose, match='jumped'):
        sent.x(300 + side * 100)
    assert sent.x(300 + side * 100, extra=side) == pytest.approx(0.0)


def test_the_answer_waits_until_a_jump_right_after_the_image_is_known(sent):
    """The poses are ahead, and the state is behind. Only that says that the map has jumped, or its heading."""
    for ms in range(0, 400, 10):
        sent.pose(ms, 0.0)
    sent.state(399)
    with pytest.raises(NoPose, match='too early'):
        sent.x(300)
    sent.state(400, jump=400)
    with pytest.raises(NoPose, match='jumped'):
        sent.x(300)
    assert sent.x(299) == pytest.approx(0.0)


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


def test_one_late_message_does_not_make_the_rest_void(sent):
    for ms in range(1000, 1300, 20):
        sent.pose(ms, 4.0)
        sent.state(ms)
    sent.pose(1010, 9.0)
    sent.state(1100, mission='b')
    sent.pose(1300, 4.0)
    sent.state(1400)
    assert sent.x(1010) == pytest.approx(4.0)
    assert sent.x(1105) == pytest.approx(4.0)


def test_a_state_without_a_position_says_nothing(sent):
    """The node has just started, or PX4 has."""
    sent.pose(0, 1.0)
    sent.pose(20, 1.0)
    sent.poses._on_state(VehicleState(mission_id=''))
    sent.poses._on_state(VehicleState(mission_id=''))
    sent.later(200)
    assert sent.x(10) == pytest.approx(1.0)


def test_nothing_from_before_the_clock_was_set_back_counts(sent):
    """The next mission is first heard of at 130, and nobody knows what was before."""
    for ms in (1000, 1010, 1020):
        sent.pose(ms, 4.0)
        sent.state(ms)
    for ms in (100, 110, 120, 220, 230):
        sent.pose(ms, 2.0)
    for ms in (130, 230, 330):
        sent.state(ms, mission='b')
    with pytest.raises(NoPose):
        sent.x(115)
