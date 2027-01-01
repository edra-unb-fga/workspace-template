"""The node ``target_map``: what it makes of the messages. What the map decides is in test_target_map."""

import json
import math
import signal
import sys
import time

import numpy as np
import pytest
import rclpy
from flight_interfaces.msg import VehicleState
from geometry_msgs.msg import Transform
from rclpy.clock import ClockType
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from target_interfaces.msg import Target, TargetList
from target_interfaces.srv import MarkTarget
from tf2_msgs.msg import TFMessage
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose

import edra_pytest

sys.path.insert(0, str(edra_pytest.repo_root() / 'src/camera_tools'))
sys.path.insert(0, str(edra_pytest.repo_root() / 'src/px4_flight_adapter'))
sys.path.insert(0, str(edra_pytest.repo_root() / 'src/target_map'))
from camera_tools.detections import make_detection
from node_tools.runtime import run
from px4_flight_adapter.flight_messages import level, time_msg, transform
from target_map import map_core
from target_map.node import TargetMapNode, image

PAD = 'DICT_4X4_50:7'
ORIGIN = (10.0, 5.0, 0.0)  # of the mission, in map
DRONE = (3.0, 0.0, 2.0)  # in mission, turned to the north
# The camera sits in the drone's middle and looks down: its x is forward, its y is right.
SEEN = (0.1, 0.2, 1.5)  # where the camera sees the pad, which is 1.5 m under the drone ...
PLACE = (3.2, 0.1, 0.5)  # ... and that is here in mission
QUICK = {'targets': {'default': {'watch_s': 1.0, 'watch_looks': 4, 'watch_looks_found': 3}}}


def detections(t, *found):
    msg = Detection3DArray()
    msg.header.stamp, msg.header.frame_id = time_msg(t), 'camera'
    for name, place in found:
        result = ObjectHypothesisWithPose()
        result.hypothesis.class_id = name
        p = result.pose.pose.position
        p.x, p.y, p.z = place
        covariance = [0.0] * 36
        covariance[0], covariance[7], covariance[14] = 0.0009, 0.0001, 0.0025
        result.pose.covariance = covariance
        msg.detections.append(Detection3D(results=[result]))
    return msg


class Flight:
    """What flight_node and a detector send while the drone hovers beside a pad."""

    def __init__(self, node):
        self.node = node
        self.mission, self.goals, self.phase, self.epoch = 'm1', 0, VehicleState.PHASE_HOLDING, 1
        self.sees = True
        self.late = 0.0  # how long after its time each image is sent
        self.at = DRONE  # where the drone is, in mission
        self.camera = self.placed = True  # does the detector send, and TF?
        self.off = ()  # by how much the times of further images are wrong, in seconds
        self.dead_reckoning = self.ending = False
        self.silent = False
        self.list = None
        self.states = node.create_publisher(VehicleState, 'flight/state', 50)
        self.tf = node.create_publisher(TFMessage, '/tf', 100)
        self.fixed = node.create_publisher(
            TFMessage, '/tf_static', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        )
        self.seen = node.create_publisher(Detection3DArray, '/perception/aruco/optical', 50)
        node.create_subscription(TargetList, 'targets', self.on_list, 10)
        self.marking = node.create_client(MarkTarget, 'targets/mark')
        camera = transform('camera', 0.0, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0))
        camera.header.frame_id = 'base_link'
        self.fixed.publish(TFMessage(transforms=[camera]))

    def on_list(self, msg):
        self.list = msg

    def send(self):
        if self.silent:
            return
        t = time.time()
        north = level(math.pi / 2)
        drone = tuple(o + d for o, d in zip(ORIGIN, self.at, strict=True))
        if self.placed:
            self.tf.publish(
                TFMessage(
                    transforms=[
                        transform('base_link', t, drone, north),
                        transform('mission', t, ORIGIN, level(0.0)),
                        transform('takeoff', t, ORIGIN, north),
                    ]
                )
            )
        state = VehicleState(mission_id=self.mission, last_sequence=self.goals, phase=self.phase, position_valid=True)
        state.estimate_epoch = self.epoch
        state.dead_reckoning, state.mission_ending = self.dead_reckoning, self.ending
        state.header.stamp = time_msg(t)
        self.states.publish(state)
        if not self.camera:
            return
        for off in self.off:
            self.seen.publish(detections(t + off, (PAD, SEEN)))
        self.seen.publish(detections(t - self.late, *([(PAD, SEEN)] if self.sees else [])))


@pytest.mark.parametrize('simulated', [True, False])
def test_timer_clock(simulated):
    rclpy.init(domain_id=177, args=['--ros-args', '-p', f'use_sim_time:={str(simulated).lower()}'])
    node = TargetMapNode()
    try:
        expected = ClockType.ROS_TIME if simulated else ClockType.STEADY_TIME
        assert {timer.clock.clock_type for timer in node.timers} == {expected}
    finally:
        node.destroy_node()
        rclpy.shutdown()


@pytest.fixture
def flight():
    # The settings come as one text, as the launch file passes them.
    rclpy.init(domain_id=177, args=['--ros-args', '-p', f'settings:={json.dumps(json.dumps(QUICK))}'])
    target_map, node = TargetMapNode(), rclpy.create_node('flight_and_detector')
    executor = SingleThreadedExecutor()
    executor.add_node(target_map)
    executor.add_node(node)
    flight = Flight(node)

    def until(done, timeout=10.0):
        """Fly on until ``done`` says so of the newest list."""
        end, send = time.monotonic() + timeout, 0.0
        while time.monotonic() < end:
            if time.monotonic() >= send:
                flight.send()
                send = time.monotonic() + 0.05
            executor.spin_once(timeout_sec=0.01)
            if flight.list is not None and done(flight.list):
                return flight.list
        raise AssertionError(f'not within {timeout} s: {flight.list}')

    def mark(mission, identity, value):
        future = flight.marking.call_async(MarkTarget.Request(mission_id=mission, id=identity, mark=value))
        until(lambda _: future.done())
        return future.result()

    flight.until, flight.mark, flight.map = until, mark, target_map
    try:
        yield flight
    finally:
        executor.shutdown()
        target_map.destroy_node()
        node.destroy_node()
        rclpy.shutdown()


def test_a_parameter_that_nobody_declares_is_refused(monkeypatch):
    monkeypatch.setattr(sys, 'argv', ['target_map', '--ros-args', '-p', 'setting:=x', '-p', 'use_sim_time:=false'])
    monkeypatch.setenv('ROS_DOMAIN_ID', '177')
    before = signal.getsignal(signal.SIGINT)
    try:
        with pytest.raises(ValueError, match=r'unknown parameter: setting$'):
            run(TargetMapNode)
    finally:
        signal.signal(signal.SIGINT, before)


def test_the_messages_say_what_the_map_means():
    assert (Target.MARK_NONE, Target.MARK_VISITED, Target.MARK_SKIPPED) == (
        map_core.NO_MARK,
        map_core.MARK_VISITED,
        map_core.MARK_SKIPPED,
    )
    names = ('OK', 'NOT_USABLE', 'VISITED', 'NOT_FLYING', 'MAY_BE_VISITED', 'NOT_WATCHED', 'OUT_OF_RANGE', 'NOT_SURE')
    assert [getattr(Target, f'CODE_{name}') for name in names] == [getattr(map_core, name) for name in names]


def test_a_sighting_is_turned_into_the_mission_with_its_spread():
    camera = Transform()
    # A camera that looks down, on a drone that is turned to the north.
    camera.rotation.x, camera.rotation.y, camera.rotation.w = math.sqrt(0.5), math.sqrt(0.5), 0.0
    camera.translation.x, camera.translation.y, camera.translation.z = DRONE
    seen = image(detections(5.0, (PAD, SEEN), (PAD, (math.nan, 0.0, 1.0))), camera)
    assert seen.t == 5.0 and seen.at == DRONE
    (one,) = seen.detections  # a number that is none leaves the whole sighting out
    assert one.place == pytest.approx(PLACE)
    assert one.side == pytest.approx((0.0001, 0.0, 0.0009), abs=1e-12)
    assert one.up == pytest.approx(0.0025)


def test_the_turn_of_an_outline_changes_nothing_in_the_map():
    """It is there for RViz. What the map reads must be the same with and without it."""
    turn = transform('camera', 5.0, DRONE, level(0.7)).transform
    plain, outlined = (
        Detection3DArray(
            detections=[make_detection('pad', 0.7, [1.0, 2.0, 3.0], np.diag([0.01, 0.04, 0.09]), outline=outline)]
        )
        for outline in (None, (0.0, 0.0, 0.6, 0.8))
    )
    assert image(plain, turn).detections and image(plain, turn) == image(outlined, turn)


def test_a_target_is_listed_watched_and_marked(flight):
    first = flight.until(lambda m: m.targets)
    assert first.usable and first.mission_id == 'm1' and first.header.frame_id == 'mission'
    assert first.targets[0].code == Target.CODE_NOT_WATCHED and not first.targets[0].may_land

    (pad,) = flight.until(lambda m: m.targets and m.targets[0].may_land).targets
    assert pad.class_id == PAD and pad.code == Target.CODE_OK and pad.mark == Target.MARK_NONE
    assert (pad.place.x, pad.place.y, pad.place.z) == pytest.approx(PLACE, abs=0.01)
    assert 0 < pad.sideways_m <= 0.15 and 0 < pad.height_m <= 0.15
    assert pad.camera_above_m == pytest.approx(DRONE[2] - PLACE[2], abs=0.01)
    assert not pad.has_heading and math.isnan(pad.heading)
    seen, until = (s.sec * 10**9 + s.nanosec for s in (pad.last_seen, pad.may_land_until))
    assert pad.camera_above_time == pad.last_seen
    assert 0 <= time.time_ns() - seen < 10**9 and until - seen == pytest.approx(10**9, abs=2000)

    refused = flight.mark('another', pad.id, Target.MARK_VISITED)
    assert not refused.accepted and refused.message
    accepted = flight.mark('m1', pad.id, Target.MARK_VISITED)
    assert accepted.accepted and accepted.revision > 0 and not accepted.message
    marked = flight.until(lambda m: m.revision >= accepted.revision).targets[0]
    assert marked.mark == Target.MARK_VISITED and marked.verified
    assert marked.code == Target.CODE_VISITED and marked.reason and not marked.may_land


def test_a_jump_and_a_lost_target_end_the_permission(flight):
    first = flight.until(lambda m: m.targets and m.targets[0].may_land).targets[0].landing_watch
    assert first
    flight.epoch += 1
    jumped = flight.until(lambda m: m.estimate_epoch == 2).targets[0]
    assert not jumped.may_land and jumped.reason and not jumped.landing_watch
    assert flight.until(lambda m: m.targets[0].may_land).targets[0].landing_watch not in (0, first)
    flight.sees = False
    lost = flight.until(lambda m: not m.targets[0].may_land, timeout=3.0).targets[0]
    assert lost.code in (Target.CODE_NOT_WATCHED, Target.CODE_NOT_SURE)


def test_what_the_drone_says_about_itself_reaches_the_map(flight):
    flight.until(lambda m: m.targets and m.targets[0].may_land)
    flight.dead_reckoning = True
    unsure = flight.until(lambda m: not m.targets[0].may_land).targets[0]
    assert unsure.code == Target.CODE_NOT_FLYING
    flight.ending = True
    assert flight.until(lambda m: not m.usable).reason == map_core.MISSION_OVER
    flight.mission, flight.goals, flight.ending, flight.dead_reckoning = 'm2', 3, False, False
    late = flight.until(lambda m: m.mission_id == 'm2')  # first heard of after its first goal
    assert not late.usable and late.reason == map_core.MID_MISSION and not late.targets


def test_a_map_that_hears_nothing_from_the_drone_is_not_usable(flight):
    flight.until(lambda m: m.targets)
    flight.silent = True
    quiet = flight.until(lambda m: not m.usable, timeout=3.0)
    assert quiet.reason == map_core.SILENT


@pytest.mark.parametrize('off', [30.0, -30.0])
def test_images_of_another_clock_are_named_and_block_nothing(flight, off):
    flight.until(lambda m: m.targets)
    flight.off = (off,)
    skewed = flight.until(lambda m: not m.usable, timeout=3.0)
    assert skewed.reason == map_core.SKEWED
    flight.off = ()
    flight.until(lambda m: m.usable and m.targets[0].may_land, timeout=4.0)


def test_nobody_is_told_at_takeoff_that_no_image_arrives():
    rclpy.init(domain_id=177)
    try:
        node = TargetMapNode()
        said = []
        node.get_logger().warning = lambda text, **_: said.append(text)
        state = VehicleState(mission_id='m1', position_valid=True, phase=VehicleState.PHASE_WAITING)
        node.on_state(state)
        node.take_images()
        state.phase = VehicleState.PHASE_HOLDING
        node.on_state(state)
        node.take_images()
        assert not said
        node.answered -= 10  # ten seconds in the air without an answer
        node.take_images()
        assert len(said) == 1 and 'nothing arrives' in said[0]
        node.destroy_node()
    finally:
        rclpy.shutdown()


def test_images_that_arrive_late_are_named_to_the_mission(flight):
    flight.until(lambda m: m.targets)
    flight.late = 2.0
    named = flight.until(lambda m: 'images arrive 2.0 s after they were taken' in m.targets[0].reason).targets[0]
    assert named.code == Target.CODE_NOT_WATCHED and not named.may_land


def test_a_drone_that_is_no_longer_above_may_not_land_whatever_the_camera_says(flight):
    flight.until(lambda m: m.targets and m.targets[0].may_land)
    flight.camera, flight.at = False, (4.0, 0.0, 2.0)  # 0.8 m beside the pad, and no image since
    beside = flight.until(lambda m: not m.targets[0].may_land, timeout=0.7).targets[0]
    assert beside.code == Target.CODE_NOT_WATCHED


def test_without_a_present_place_no_landing(flight):
    flight.until(lambda m: m.targets and m.targets[0].may_land)
    flight.placed = False  # TF stops; flight/state goes on
    flight.until(lambda m: 'where the drone is now' in m.targets[0].reason, timeout=3.0)


def test_a_camera_whose_clock_goes_back_is_watched_again(flight):
    flight.until(lambda m: m.targets and m.targets[0].may_land)
    flight.off = (-0.2,)  # before each image, one that is older than the one before it
    flight.until(lambda m: not m.targets[0].may_land, timeout=0.7)


def test_a_lost_position_is_published_at_once(flight):
    flight.until(lambda m: m.targets and m.targets[0].may_land)
    published = []
    flight.map.publisher.publish = published.append
    state = VehicleState(mission_id='m1', phase=VehicleState.PHASE_HOLDING, position_valid=True)
    state.estimate_epoch, state.dead_reckoning = 1, True
    state.header.stamp = time_msg(time.time())
    flight.map.on_state(state)  # no timer runs in between
    assert published and not published[-1].targets[0].may_land


def test_a_permanent_pose_error_does_not_block_the_queue(flight, monkeypatch):
    from px4_flight_adapter.image_pose import NoPose

    def refuse(*args):
        raise NoPose('too early in the mission to have a pose')

    monkeypatch.setattr(flight.map.poses, 'look_up', refuse)
    flight.map.on_detections(detections(flight.map.now()))
    flight.map.take_images()
    assert not flight.map.pending
