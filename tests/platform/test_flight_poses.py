"""Poses of the flight node: which ones it sends, in what order it hears PX4, and where a delayed image was taken."""

import math
import re
import sys
import time
from dataclasses import replace

import numpy as np
import pytest
import rclpy
from flight_interfaces.action import GoTo, Hold
from flight_samples import STEP, position
from flight_world import Px4, Rig, ft
from geometry_msgs.msg import TransformStamped
from px4_msgs.msg import (
    BatteryStatus,
    EstimatorStatusFlags,
    FailsafeFlags,
    VehicleLandDetected,
    VehicleLocalPosition,
    VehicleOdometry,
    VehicleStatus,
)
from rclpy.clock import ClockType
from rclpy.parameter import Parameter
from rclpy.time import Time
from rclpy.timer import TimerInfo
from tf2_ros import StaticTransformBroadcaster

import edra_pytest

sys.path.insert(0, str(edra_pytest.repo_root() / 'src/px4_flight_adapter'))
from px4_flight_adapter import flight_node, topics
from px4_flight_adapter.image_pose import ImagePose, NoPose

DOMAIN = 174


# ---- inside the node ----
class Inside:
    """The node in this process, with a clock that the test sets and PX4's messages handed to its callbacks."""

    def __init__(self, *parameters):
        rclpy.init(domain_id=DOMAIN, args=['--ros-args', *(word for text in parameters for word in ('-p', text))])
        self.node = flight_node.FlightNode()
        self.px4, self.poses, self.sent = Px4(), [], []
        self.node.time = flight_node.SimulatorTime(lambda: self.px4.time)
        self.node.odometry_pub.publish = self.poses.append
        self.node.tf.sendTransform = self.sent.append

    def close(self):
        self.node.destroy_node()
        rclpy.shutdown()

    def position(self, at, **changes):
        """at: ms after 100 s."""
        self.px4.time = 100.0 + at / 1000
        values = {
            'xy_valid': True,
            'z_valid': True,
            'v_xy_valid': True,
            'v_z_valid': True,
            'x': 1.0,
            'y': 2.0,
            'z': -3.0,
        }
        values |= {'delta_xy': [0.0, 5.0], 'timestamp_sample': 100_000_000 + at * 1000}
        self.node._on_position(VehicleLocalPosition(**(values | changes)))

    def odometry(self, at, east=2.0):
        values = {'pose_frame': 1, 'velocity_frame': 1, 'position': [1.0, east, -3.0], 'q': [1.0, 0.0, 0.0, 0.0]}
        self.node._on_odometry(VehicleOdometry(timestamp_sample=100_000_000 + round(at * 1000), **values))

    def stamps(self):
        """ms after 100 s."""
        return [(p.header.stamp.sec - 100) * 1000 + p.header.stamp.nanosec // 1_000_000 for p in self.poses]


@pytest.fixture
def inside(request):
    made = Inside(*getattr(request, 'param', ()))
    try:
        yield made
    finally:
        made.close()


def test_every_px4_topic_of_the_node_carries_its_message_version(inside):
    ends = [(end.topic_name, end.msg_type) for end in (*inside.node.publishers, *inside.node.subscriptions)]
    ends = [(topic, kind) for topic, kind in ends if topic.startswith('/fmu/')]
    assert len(ends) == 12
    for topic, kind in ends:
        name = re.sub('(?<!^)(?=[A-Z])', '_', kind.__name__).lower()
        version = getattr(kind, 'MESSAGE_VERSION', 0)
        assert topic.split('/')[3] == name + (f'_v{version}' if version else '')


def test_a_pose_waits_until_px4_says_whether_the_map_jumped(inside):
    inside.position(0)
    inside.odometry(0)
    inside.odometry(10)
    assert inside.stamps() == [0]
    inside.odometry(20)
    inside.position(20)
    assert inside.stamps() == [0, 10, 20]
    # The map jumps 5 m east between 20 and 40. Nobody can tell on which side the pose at 30 is.
    inside.odometry(30, east=7.0)
    inside.odometry(40, east=7.0)
    inside.position(40, xy_reset_counter=1, y=7.0)
    assert inside.stamps() == [0, 10, 20, 40]
    inside.odometry(50, east=7.0)
    inside.position(60, xy_reset_counter=1, y=7.0)
    assert inside.stamps() == [0, 10, 20, 40, 50]


def test_a_waiting_pose_does_not_end_the_node_when_the_stamps_become_unreadable(inside):
    """The node has to live on to name the wrong setting."""
    inside.position(0)
    inside.node._on_status(VehicleStatus(timestamp=1_700_000_000_000_000))
    inside.odometry(0)
    assert not inside.poses and 'UXRCE_DDS_SYNCT' in inside.node.time.unreadable


def test_transforms_have_the_exact_stamp_of_their_pose(inside):
    """ImagePose looks for both. With a wall clock, seconds as a float are only right to 0.2 us."""
    inside.node.time.to_ros = lambda flight: flight + 1_700_000_000.1234567
    inside.position(0)
    for n in range(1, 40):
        inside.odometry(n * 0.337)
    inside.position(20)
    assert len(inside.sent) == 39
    assert [[item.header.stamp for item in sent] for sent in inside.sent] == [
        [pose.header.stamp] * len(sent) for pose, sent in zip(inside.poses, inside.sent, strict=True)
    ]


def test_a_new_px4_does_not_inherit_what_the_old_one_said(inside):
    node = inside.node
    node._on_status(VehicleStatus(timestamp=100_000_000, latest_arming_reason=1))
    node._on_estimator(EstimatorStatusFlags(cs_yaw_align=True))
    node._on_battery(BatteryStatus(connected=True))
    inside.position(10)
    node._on_failsafe_flags(FailsafeFlags(timestamp=100_010_000))
    assert node.core.position.heading_aligned and node.core.battery.level == ft.BatteryLevel.OK
    node._on_status(VehicleStatus(timestamp=100_020_000, latest_arming_reason=0))
    inside.position(30)
    node._on_failsafe_flags(FailsafeFlags(timestamp=100_030_000))
    assert not node.core.position.heading_aligned and node.core.battery.level == ft.BatteryLevel.UNKNOWN


def test_the_mission_moves_with_the_map_in_the_same_message(inside):
    inside.position(0)
    inside.node.core.mission = ft_mission(inside.node.core)
    for at, resets, east in ((20, 0, 2.0), (40, 1, 7.0)):
        inside.odometry(at, east=east)
        inside.position(at, xy_reset_counter=resets, y=east)
    gaps = [
        sent[0].transform.translation.x - sent[2].transform.translation.x
        for sent in inside.sent
        if [t.child_frame_id for t in sent] == ['base_link', 'body_level', 'mission', 'takeoff']
    ]
    assert gaps == pytest.approx([0.0, 0.0])
    assert inside.sent[-1][2].transform.translation.x == pytest.approx(7.0)


def ft_mission(core):
    from px4_flight_adapter.flight_core import Mission

    return Mission('m', ft.Limits(), core.position.position, 0.0, core.now)


@pytest.mark.parametrize('wrong', [{'z_valid': False}, {'x': math.nan}, {'vy': math.inf}, {'heading': math.nan}])
def test_a_pose_next_to_an_invalid_position_is_not_known(inside, wrong):
    inside.position(0)
    inside.odometry(10)
    inside.position(20, **wrong)
    assert inside.stamps() == [10] and math.isnan(inside.poses[0].pose.pose.position.x)
    assert not inside.sent


def test_poses_go_on_after_the_clock_ran_backwards(inside):
    """The whole simulator started again. The status says so, and comes at least twice a second."""
    inside.node._on_status(VehicleStatus(timestamp=105_000_000))
    inside.position(5000)
    inside.odometry(5010)
    inside.odometry(0)
    inside.position(0)
    inside.node._on_status(VehicleStatus(timestamp=100_010_000))
    for at in (20, 40):
        inside.odometry(at)
        inside.position(at)
    assert inside.stamps() == [20, 40]


def test_px4s_messages_reach_the_core_in_the_order_they_arrived(inside):
    """They wait while the node is busy. The kinds are mixed, and no two in a row are of the same kind."""
    sender = rclpy.create_node('sender')
    kinds = {
        VehicleStatus: topics.VEHICLE_STATUS_TOPIC,
        VehicleLandDetected: topics.VEHICLE_LAND_DETECTED_TOPIC,
        VehicleLocalPosition: topics.VEHICLE_LOCAL_POSITION_TOPIC,
    }
    pubs = {kind: sender.create_publisher(kind, topic, 10) for kind, topic in kinds.items()}
    executor = flight_node.EventsExecutor()
    executor.add_node(inside.node)
    heard, step = [], inside.node.core.step

    def listen(clock, *inputs):
        heard.extend(type(item).__name__ for item in inputs if not isinstance(item, ft.Tick))
        return step(clock, *inputs)

    inside.node.core.step = listen
    try:
        until = time.monotonic() + 10
        executor.spin_once(timeout_sec=0.05)  # it listens from its first turn on
        while any(pub.get_subscription_count() == 0 for pub in pubs.values()) and time.monotonic() < until:
            executor.spin_once(timeout_sec=0.05)
        order = [VehicleLocalPosition, VehicleLandDetected, VehicleLocalPosition, VehicleStatus] * 5
        for n, kind in enumerate(order, 1):
            pubs[kind].publish(kind(timestamp=99_000_000 + n))
            time.sleep(0.005)
        while len(heard) < len(order) and time.monotonic() < until:
            executor.spin_once(timeout_sec=0.05)
    finally:
        executor.shutdown()
        sender.destroy_node()
    names = {VehicleLocalPosition: 'Position', VehicleLandDetected: 'Landed', VehicleStatus: 'Status'}
    assert heard == [names[kind] for kind in order]


@pytest.mark.parametrize('inside', [('max_radius:=12.0', 'hover_limit:=0.0')], indirect=True)
def test_a_vehicle_brings_its_own_numbers(inside):
    numbers = inside.node.core.numbers
    assert (numbers.max_radius, numbers.hover_limit, numbers.max_height) == (12.0, None, 20.0)
    # Not while it runs. The clocks were chosen at the start, too.
    for name, value in (('max_radius', 99.0), ('use_sim_time', True)):
        changed = inside.node.set_parameters([Parameter(name, value=value)])
        assert not changed[0].successful and 'read-only' in changed[0].reason
    assert not inside.node.get_clock().ros_time_is_active


@pytest.mark.parametrize(
    'wrong, sentence',
    [
        ('supervisor:=radio', 'not built yet'),
        ('mission_dead_after:=.nan', 'mission_dead_after is nan: it must be a finite number'),
        ('mission_dead_after:=-5.0', 'mission_dead_after is -5.0: it must be a finite number and not negative'),
        ('hover_limit:=.inf', 'hover_limit is inf'),
        ('position_max_age:=.nan', 'position_max_age is nan'),
        ('max_height:=-.inf', 'max_height is -inf'),
    ],
)
def test_a_wrong_number_is_refused_at_the_start(wrong, sentence):
    try:
        with pytest.raises(ValueError, match=re.escape(sentence)):
            Inside(wrong)
    finally:
        rclpy.shutdown()


# ---- the clock of a real drone ----
WALL = 1_700_000_000.0


class RealDrone(Rig):
    """The real node, flying the simulated PX4 of flight_world. It gets PX4's status as a message, and the rest not."""

    def __init__(self, node):
        super().__init__()
        self.run(6)
        assert self.begin().accepted
        self.takeoff()
        self.run(20)
        assert self.phase == ft.Phase.HOVERING
        for name in ('armed_since', 'mode_since'):  # a message has them in us
            setattr(self.core.flight, name, round(getattr(self.core.flight, name) * 1e6))
        self.node, self.wall, self.beats, node.core = node, WALL, [], self.core
        node.time = flight_node.ComputerTime(lambda: self.wall)
        node.time.now = lambda: self.now
        node.to_px4[flight_node.OffboardControlMode].publish = self.beats.append

    def tell(self, failsafe=False, wrong_setting=False):
        """PX4 started 50 s after this computer."""
        self.px4.time += 0.02
        status = self.status()
        msg = VehicleStatus(
            arming_state=2,
            nav_state=status.nav,
            nav_state_user_intention=status.selected_mode,
            latest_arming_reason=status.arm_reason,
            armed_time=round(status.armed_since * 1e6),
            nav_state_timestamp=round(status.mode_since * 1e6),
            failsafe=failsafe,
        )
        msg.timestamp = round((self.wall if wrong_setting else self.now - 50.0) * 1e6)
        self.node._on_status(msg)


@pytest.mark.parametrize('step', [0.0, 3600.0, -3600.0, 1.0, -1.0])
def test_a_failsafe_is_heard_right_after_a_step_of_the_wall_clock(inside, step):
    drone = RealDrone(inside.node)
    drone.tell()
    drone.wall += step
    inside.node._tick()
    assert drone.beats and drone.phase == ft.Phase.HOVERING  # the step itself does nothing
    drone.tell(failsafe=True)
    drone.beats.clear()
    inside.node._tick()
    assert drone.phase == ft.Phase.HANDED_OVER and not drone.beats


def test_no_heartbeat_when_px4_stamps_with_a_wall_clock(inside):
    drone = RealDrone(inside.node)
    drone.tell(wrong_setting=True)
    inside.node._tick()
    assert drone.phase == ft.Phase.HANDED_OVER and not drone.beats
    assert 'UXRCE_DDS_SYNCT' in drone.core.vehicle_state().not_ready_reason


class Handle:
    """As much of a ROS goal as the node needs."""

    def __init__(self, request):
        self.request, self.answer = request, None

    def execute(self, finish):
        self.finish = finish

    def publish_feedback(self, feedback):
        pass

    def ended(self):
        """Its answer, or None. Without ROS around it."""
        try:
            self.finish(self).send(None)
        except StopIteration as done:
            return done.value
        return None

    is_cancel_requested = False

    def abort(self):
        pass

    succeed = canceled = abort


def goals(node, count, first=100):
    made = [Handle(Hold.Goal(mission_id='m1', sequence=first + n, duration=1.0)) for n in range(count)]
    for handle in made:
        node._on_goal(handle)
    return made


def timer(ms):
    """The timer's word that this tick had to wait so long."""
    return TimerInfo(expected_call_time=10**9, actual_call_time=10**9 + ms * 10**6, clock_type=ClockType.STEADY_TIME)


def test_a_tick_that_comes_too_late_sends_nothing(inside):
    drone = RealDrone(inside.node)
    drone.tell()
    inside.node._on_timer(timer(190))
    assert len(drone.beats) == 1
    inside.node._on_timer(timer(210))
    assert len(drone.beats) == 1
    inside.node._on_timer(timer(0))
    assert len(drone.beats) == 2


def test_too_many_goals_at_once_are_refused_and_the_flight_goes_on(inside):
    drone = RealDrone(inside.node)
    drone.tell()
    made = goals(inside.node, 53)
    assert made[-4].ended() is None and [handle.ended().code for handle in made[-3:]] == [ft.Code.NOT_READY] * 3
    assert [handle.ended().code for handle in made[:49]] == [ft.Code.REPLACED] * 49
    assert drone.phase == ft.Phase.HOLDING and drone.core.goal.sequence == 149
    inside.node._on_timer(timer(500))  # the line is still long
    assert goals(inside.node, 1, 200)[0].ended().code == ft.Code.NOT_READY
    inside.node._on_timer(timer(0))
    assert goals(inside.node, 1, 200)[0].ended() is None and drone.core.goal.sequence == 200


@pytest.mark.parametrize('phase', [ft.Phase.PREPARING, ft.Phase.HOVERING])
def test_after_a_stop_nothing_goes_to_px4(inside, phase):
    """Also in the middle of what the node is doing. In the first case the next order would be to arm."""
    node, rig, sent = inside.node, Rig().to(phase), []
    rig.run(20.0, until=lambda: phase == ft.Phase.HOVERING or rig.core.state.aimed)
    rig.px4.time += 0.01
    node.core, node.stops = rig.core, []
    node.time.now = lambda: rig.now
    for publisher in node.to_px4.values():
        publisher.publish = sent.append
    expected = {ft.Phase.PREPARING: 'VehicleCommand', ft.Phase.HOVERING: 'GotoSetpoint'}[phase]
    decide, goal = node.core.step, node.core.goal
    node.goals[id(goal)] = goal, Handle(None), None

    def signal_arrives(clock, *inputs):
        out = decide(clock, *inputs)
        node.stops.append(True)
        assert expected in [type(flight_node.translate.to_px4(i)).__name__ for i in out if isinstance(i, ft.TO_PX4)]
        return out

    node.core.step = signal_arrives
    node._tick()
    assert not sent


def test_nothing_of_the_old_px4_makes_a_mission_possible(inside):
    node, now = inside.node, 100.0
    node.core = Rig().to(ft.Phase.IDLE).core
    node.core.now, node.time = None, flight_node.ComputerTime(lambda: WALL)
    begin = node.core.now = node.time.now()
    for item in (node.core.status, node.core.landed, node.core.position):
        object.__setattr__(item, 'stamp', begin)
    node.time.see_status(VehicleStatus(timestamp=round(now * 1e6)))
    node._on_estimator(EstimatorStatusFlags(cs_yaw_align=True))
    for us in (50_000, 250_000):  # the first words of the new one
        node._on_status(VehicleStatus(timestamp=us, arming_state=1))
    state = node.core.vehicle_state()
    assert not (state.position_valid or state.heading_valid or state.px4_connected)
    assert not node.step(ft.BeginMission('after the restart')).accepted
    assert node.heard == flight_node.Heard()


def test_late_words_of_the_old_px4_make_no_mission_possible(inside):
    """Topics have no order among each other, so they can come after the status that shows the restart."""
    node = inside.node
    node.time = flight_node.ComputerTime(lambda: WALL)

    def say(seconds):
        us = round(seconds * 1e6)
        node._on_position(position(us))
        node._on_landed(VehicleLandDetected(timestamp=us, landed=True))
        node._on_estimator(EstimatorStatusFlags(timestamp=us, cs_yaw_align=True))
        node._on_battery(BatteryStatus(timestamp=us, connected=True))
        node._on_odometry(VehicleOdometry(timestamp_sample=us, pose_frame=1, velocity_frame=1))

    node._on_status(VehicleStatus(timestamp=100_000_000, arming_state=1))
    say(100.01)
    node.core.state = Rig().to(ft.Phase.IDLE).core.state
    assert node.core.position and node.core.landed
    node._on_status(VehicleStatus(timestamp=2_000_000, arming_state=1))
    say(100.02)
    assert node.heard == flight_node.Heard() and not (node.core.position or node.core.landed)
    assert not node.step(ft.BeginMission('too early')).accepted
    say(2.01)
    inside.poses.clear()
    say(2.02)
    assert inside.poses and node.step(ft.BeginMission('now')).accepted


def test_a_pose_keeps_the_time_of_an_earlier_position(inside):
    """It comes after the next position, and in between the wall clock was set."""
    inside.position(0)
    inside.node.time.to_ros = lambda flight: flight + 3600.0
    inside.position(20)
    inside.odometry(0)
    assert inside.stamps() == [0]


def test_a_pose_the_state_and_the_end_of_a_goal_name_one_moment_alike(inside):
    """Once a measurement is out with a ROS time, a step of the wall clock does not give it another one."""
    drone, node, states = RealDrone(inside.node), inside.node, []
    node.state_pub.publish = states.append
    drone.tell()
    sample = position(round((drone.now - 50) * 1e6), z=-5.0)
    node._on_position(sample)
    node._on_odometry(VehicleOdometry(timestamp_sample=sample.timestamp_sample, pose_frame=1, velocity_frame=1))
    drone.wall += 3600.0
    leg = Handle(GoTo.Goal(mission_id='m1', sequence=2))
    leg.request.target.header.frame_id, leg.request.target.point.z = 'mission', 5.0
    node._on_goal(leg)
    node.step(ft.Cancel('m1', 2))
    end = leg.ended()
    assert end.code == ft.Code.CANCELLED
    assert end.final_pose.header.stamp == inside.poses[-1].header.stamp == states[-1].header.stamp


def test_no_mission_frames_for_a_pose_from_before_the_mission(inside):
    core = inside.node.core
    inside.position(0)
    core.mission = ft_mission(core)
    inside.odometry(10)
    inside.position(20)
    inside.odometry(20)
    core.mission = replace(core.mission, id='the next one')
    inside.odometry(30)
    inside.position(40)
    inside.odometry(40)
    assert [len(sent) for sent in inside.sent] == [2, 4, 2, 4]


# ---- a delayed image ----
LANDMARK = np.array([4.0, 2.0, 0.0])  # where it really is. The drone began at 0, 0, 0
CAMERA_AT = np.array([0.2, 0.05, -0.1])  # on the drone


def turn(axis, angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array(
        {
            'x': [[1, 0, 0], [0, c, -s], [0, s, c]],
            'y': [[c, 0, s], [0, 1, 0], [-s, 0, c]],
            'z': [[c, -s, 0], [s, c, 0], [0, 0, 1]],
        }[axis]
    )


def px4_quaternion(roll, pitch, yaw):
    """w x y z of yaw, then pitch, then roll, as in any book on aircraft."""
    cr, sr, cp, sp = math.cos(roll / 2), math.sin(roll / 2), math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return [
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ]


class Camera:
    """Sees the landmark from where the drone really is, and remembers it with the time."""

    def __init__(self, world):
        self.world, self.images, self.blind = world, [], False
        self.poses = ImagePose(world.node)
        self.static = StaticTransformBroadcaster(world.node)
        mount = TransformStamped()
        mount.header.frame_id, mount.child_frame_id = 'base_link', 'camera'
        t, q = mount.transform.translation, mount.transform.rotation
        t.x, t.y, t.z = CAMERA_AT
        q.y, q.w = math.sin(math.radians(30)), math.cos(math.radians(30))  # 60 degrees down
        self.static.sendTransform(mount)
        self.start = world.time
        self.jumped = False
        self.position = world.position
        world.position = self.sample
        world.on_step = self.look
        world.silent = {VehicleOdometry}

    def sample(self):
        msg = self.position()
        msg.x = min(self.world.time - self.start, 6.0)
        if self.jumped:
            msg.x -= 0.5
            msg.y += 0.6
            msg.z -= 0.2
            msg.xy_reset_counter = msg.z_reset_counter = 1
            msg.delta_xy, msg.delta_z = [-0.5, 0.6], -0.2
        return msg

    def look(self):
        """A fixed series of banked poses. Half the images fall between samples."""
        world, now = self.world, self.world.time
        roll, pitch, yaw = 0.3 * math.sin(3 * now), 0.25 * math.sin(2 * now + 1), 0.5 * (now - self.start)
        if not self.blind and world.beat % 2 == 0:
            msg, point = world.odometry(), self.sample()
            msg.position = [point.x, point.y, point.z]
            msg.q = px4_quaternion(roll, pitch, yaw)
            world.pubs[VehicleOdometry].publish(msg)
        body = turn('z', math.pi / 2 - yaw) @ turn('y', -pitch) @ turn('x', roll)
        camera = body @ turn('y', math.radians(60))
        place = np.array([0.0, min(now - self.start, 6.0), 3.0])
        self.images.append((now, camera.T @ (LANDMARK - place - body @ CAMERA_AT)))

    def resolve(self, now, seen):
        """Where the landmark is, in mission. Raises NoPose."""
        found = self.poses.look_up('mission', 'camera', Time(nanoseconds=round(now * 1e9)).to_msg()).transform
        x, y, z, w = found.rotation.x, found.rotation.y, found.rotation.z, found.rotation.w
        v, u = np.array(seen), np.array([x, y, z])
        turned = v + 2 * np.cross(u, np.cross(u, v) + w * v)
        return turned + np.array([found.translation.x, found.translation.y, found.translation.z])

    def since(self, at):
        return [image for image in self.images if image[0] >= at]


def test_a_delayed_image_shows_the_right_place(world):
    world.start()
    world.begin()
    world.take_off()
    camera = Camera(world)
    world.run(0.5)
    start = world.time
    world.run(2.0)
    jumped = world.time
    camera.jumped = True
    world.run(2.0)
    with pytest.raises(NoPose, match='too early'):
        camera.resolve(*camera.images[-1])
    last = world.time
    world.run(1.0)
    wrong, refused = [], []
    for at, seen in camera.since(start):
        if at > last:
            break
        try:
            wrong.append((np.linalg.norm(camera.resolve(at, seen) - LANDMARK), at - jumped))
        except NoPose as why:
            refused.append((at - jumped, str(why)))
    print(f'{len(wrong)} images, at most {max(wrong)[0] * 1000:.1f} mm wrong; {len(refused)} refused')
    assert len(wrong) > 300 and max(wrong)[0] < 0.03
    assert min(at for _, at in wrong) < -1.0 and max(at for _, at in wrong) > 1.0  # on both sides
    assert refused and all(-0.13 < at < 0.13 and 'jumped' in why for at, why in refused)
    assert {round(at / STEP) for at, _ in refused} >= set(range(-7, 8))

    # A gap in PX4's poses. TF would draw a line across it.
    camera.blind = True
    gap = world.time
    world.run(0.4)
    camera.blind = False
    world.run(0.6)
    with pytest.raises(NoPose, match='no pose from the time'):
        camera.resolve(*camera.since(gap + 0.2)[0])
    camera.poses.buffer.lookup_transform('mission', 'camera', Time(nanoseconds=round((gap + 0.2) * 1e9)))
    camera.resolve(*camera.since(gap + 0.6)[0])
    with pytest.raises(NoPose, match='no pose from the time'):
        camera.resolve(1.0, (0.0, 0.0, 1.0))  # long ago

    world.valid = False
    lost = world.time
    world.run(0.8)  # the next state is up to 0.3 s away
    with pytest.raises(NoPose, match='did not know'):
        camera.resolve(*camera.since(lost + 0.2)[0])
