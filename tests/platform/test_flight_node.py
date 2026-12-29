"""The flight node as a program of its own, flying the stand-in for PX4 over real ROS topics, services and actions."""

import itertools
import math
import os
import subprocess
import sys

import pytest
from flight_interfaces.action import GoTo, Hold, Land, Takeoff
from flight_interfaces.msg import VehicleState
from flight_interfaces.srv import BeginMission, EndMission, LandNow
from flight_stand_in import StandIn, ft
from px4_msgs.msg import (
    GotoSetpoint,
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleLandDetected,
    VehicleLocalPosition,
    VehicleOdometry,
    VehicleStatus,
)

STARTED_AT = (3.0, 4.0, 1.0)  # where the simulated PX4 says it stands, in map


@pytest.fixture
def world():
    stand_in = StandIn(domain=173, quiet_after_start=0.5)
    try:
        yield stand_in
    finally:
        stand_in.close()


def test_fast_flight_keeps_the_heartbeat_through_commands_and_a_jump(world):
    world.speed = 5.0
    world.start()
    world.begin()
    world.take_off()
    world.px4.jump(sideways=(0.8, 0.0))
    world.run(3.0)
    world.goal(Land).ends('OK')
    beats = [at for at, _ in world.sent(OffboardControlMode)]
    gaps = [b - a for a, b in itertools.pairwise(beats)]
    assert max(gaps) < 0.5
    assert len(beats) > 15 * (beats[-1] - beats[0])
    assert len(world.sent(TrajectorySetpoint)) == 3


def test_all_four_goals_fly_and_answer(world):
    world.start()
    limits = world.begin(max_radius=20.0).limits
    assert (limits.max_radius, limits.max_height, limits.max_horizontal_speed) == (20.0, 20.0, 5.0)
    up = world.take_off(3.0)
    assert up.feedback[-1].height == pytest.approx(3.0, abs=0.5)

    # 4 m north and 2 m east of the start, looking north.
    leg = world.go_to(2.0, 4.0, 3.0, heading_mode=GoTo.Goal.HEADING_ANGLE, heading=math.radians(90))
    pose = leg.ends('OK').result.final_pose
    assert world.px4.place == pytest.approx([2.0, 4.0, 3.0], abs=0.4)
    assert math.degrees(world.px4.heading) == pytest.approx(90, abs=6)
    assert pose.header.frame_id == 'mission'
    assert [pose.pose.position.x, pose.pose.position.y, pose.pose.position.z] == pytest.approx(world.px4.place, abs=0.3)
    assert 2 * math.degrees(math.atan2(pose.pose.orientation.z, pose.pose.orientation.w)) == pytest.approx(90, abs=6)
    assert leg.feedback[0].distance_remaining > 4.0 > leg.feedback[-1].distance_remaining
    assert max(item.speed for item in leg.feedback) > 1.0
    # As PX4 got it: north, east, down, and 0 is north.
    _, last = world.sent(GotoSetpoint)[-1]
    assert list(last.position) == pytest.approx(
        [STARTED_AT[1] + 4.0, STARTED_AT[0] + 2.0, -STARTED_AT[2] - 3.0], abs=1e-3
    )
    assert last.flag_control_heading and last.heading == pytest.approx(0.0, abs=1e-6)

    stay = world.goal(Hold, duration=1.0)
    stay.ends('OK')
    assert stay.feedback[0].remaining == pytest.approx(1.0, abs=0.2) and stay.feedback[0].speed < 0.3
    down = world.goal(Land)
    down.ends('OK')
    assert not world.px4.armed and world.px4.landed
    assert down.feedback[0].height == pytest.approx(3.0, abs=0.5)
    reply = world.call(EndMission, mission_id='m1', completed=True)
    assert reply.accepted and reply.on_ground and reply.code == 0
    assert (world.state.last_mission_id, world.state.last_mission_code) == ('m1', 0)

    # What PX4 got.
    assert not world.sent(TrajectorySetpoint)
    beats = [at for at, _ in world.sent(OffboardControlMode)]
    at, first_command = world.sent(VehicleCommand)[0]
    assert first_command.param2 == 6.0 and at - beats[0] >= 1.15  # Offboard, and the messages took a moment
    assert all(min(abs(at - beat) for beat in beats) < 0.025 for at, _ in world.sent(GotoSetpoint))


def test_a_refusal_is_an_accepted_goal_with_a_code_and_a_sentence(world):
    world.start()
    world.mission_id = 'nobody'
    world.goal(Takeoff, height=3.0).ends('WRONG_MISSION')
    world.goal(Land).ends('WRONG_MISSION')
    world.goal(Hold, duration=1.0).ends('WRONG_MISSION')
    refused = world.go_to(1.0, 0.0, 3.0).ends('WRONG_MISSION')
    assert math.isnan(refused.result.final_pose.pose.position.x)  # not the origin
    world.begin()
    world.go_to(1.0, 0.0, 3.0).ends('WRONG_PHASE')
    world.goal(Takeoff, height=30.0).ends('OUTSIDE_LIMITS')
    world.goal(Takeoff, height=math.nan).ends('INVALID_REQUEST')
    assert not world.call(BeginMission, mission_id='m2').accepted
    assert not world.call(EndMission, mission_id='m2').accepted
    world.take_off()
    flying = world.go_to(8.0, 0.0, 3.0)
    world.go_to(9.0, 0.0, 3.0, frame='').ends('UNKNOWN_FRAME')
    world.go_to(9.0, 0.0, 3.0, frame='body_level').ends('UNKNOWN_FRAME')  # no stamp
    world.go_to(9.0, 0.0, 3.0, frame='body_level', stamp=world.px4.time - 1.0).ends('UNKNOWN_FRAME')
    assert not flying.result.done()  # none of them touched it
    here, heading = world.px4.place[:2], world.px4.heading
    world.go_to(2.0, 1.0, 0.0, frame='body_level', stamp=world.px4.time).ends('OK')
    x, y = (a - b for a, b in zip(world.px4.place, here, strict=False))
    # It moved on for some tenths of a second before the goal counted.
    assert x == pytest.approx(2.0 * math.cos(heading) - 1.0 * math.sin(heading), abs=1.2)
    assert y == pytest.approx(2.0 * math.sin(heading) + 1.0 * math.cos(heading), abs=0.5)
    flying.ends('REPLACED')


def test_cancel_is_answered_at_once_and_the_drone_brakes(world):
    world.start()
    world.begin()
    up = world.goal(Takeoff, height=5.0)
    world.run(10.0, until=lambda: world.px4.place[2] > 1.0)
    assert up.cancel().goals_canceling
    assert up.ends('CANCELLED').status == 5  # STATUS_CANCELED
    leg = world.go_to(15.0, 0.0, 3.0, max_horizontal_speed=3.0)
    world.run(4.0)
    before, x = world.px4.time, world.px4.place[0]
    assert world.px4.velocity[0] > 2.5
    assert leg.cancel().goals_canceling
    assert leg.ends('CANCELLED').status == 5
    assert world.px4.time - before < 1.0 and world.px4.velocity[0] > 0.5  # it is still braking
    # The next goal may come while it brakes. A hold takes the braking over.
    hold = world.goal(Hold, until_replaced=True)
    world.run(5.0)
    assert 0.5 < world.px4.place[0] - x < 5.0 and math.hypot(*world.px4.velocity) < 0.1
    assert hold.feedback[-1].remaining == -1.0
    assert hold.cancel().goals_canceling
    hold.ends('CANCELLED')
    world.run(0.5)
    assert world.state.phase == VehicleState.PHASE_HOVERING
    down = world.goal(Land)
    assert not down.cancel().goals_canceling
    down.ends('OK')


def test_a_goal_that_was_cancelled_by_number_ends_as_cancelled(world):
    """cancelled_through, for a cancel that got lost. ROS itself does not know that anybody cancelled it."""
    world.start()
    world.begin()
    up = world.goal(Takeoff, height=5.0)
    send = world.progress.publish

    def publish(msg):
        msg.cancelled_through = 1
        send(msg)

    world.progress.publish = publish
    assert up.ends('CANCELLED').status == 6  # STATUS_ABORTED


CLIENT = """
import rclpy
from flight_interfaces.action import GoTo
from rclpy.action import ActionClient
rclpy.init()
node = rclpy.create_node('second_client')
client = ActionClient(node, GoTo, 'flight/go_to')
client.wait_for_server()
goal = GoTo.Goal(mission_id='m1', sequence=10)
goal.target.header.frame_id = 'mission'
goal.target.point.x, goal.target.point.z = 6.0, 3.0
future = client.send_goal_async(goal)
rclpy.spin_until_future_complete(node, future)
print('accepted', future.result().accepted, flush=True)
rclpy.spin(node)
"""


def test_two_clients_and_one_that_dies(world):
    world.start()
    world.begin()
    world.take_off()
    mine = world.go_to(-40.0, 0.0, 3.0, max_horizontal_speed=0.5)  # long enough for the other program to start
    env = {**os.environ, 'ROS_DOMAIN_ID': str(world.domain)}
    # A program that starts can hold the node off the processor. The node calls PX4's data lost after 0.5 s of
    # flight time: 0.17 s of real time at this world's usual speed, so meanwhile it flies as fast as real life.
    fast, world.speed = world.speed, 1.0
    other = subprocess.Popen([sys.executable, '-c', CLIENT], env=env, stdout=subprocess.PIPE, text=True)
    try:
        mine.ends('REPLACED')  # by the other client's goal
        world.run(1.0)
    finally:
        other.kill()
        said, _ = other.communicate()
    world.speed = fast
    assert said == 'accepted True\n'
    # Its goal goes on, and the end of it finds nobody. The one who is left can still fly.
    world.run(60.0, until=lambda: world.state.phase == VehicleState.PHASE_HOVERING)
    assert world.px4.place[0] == pytest.approx(6.0, abs=0.5)
    world.go_to(1.0, 0.0, 3.0, sequence=10).ends('OUT_OF_ORDER')
    first, second = world.go_to(1.0, 0.0, 3.0, sequence=11), world.go_to(2.0, 0.0, 3.0, sequence=12)
    first.ends('REPLACED')
    second.ends('OK')


def test_a_dead_mission_program_and_land_now_land_the_drone(world):
    world.start()
    world.begin()
    world.take_off()
    reply = world.call(LandNow, reason='test')
    assert reply.accepted
    world.run(30.0, until=lambda: world.state.last_mission_id == 'm1')
    assert world.state.last_mission_code == ft.Code.LAND_NOW and not world.px4.armed
    world.begin('m2')
    world.take_off()
    hold = world.goal(Hold, until_replaced=True)
    # A warning in the log first, and then an error. ROS refuses both from one place in the code.
    world.px4.battery = ft.BatteryLevel.LOW
    world.run(1.0)
    world.alive = False
    at = world.px4.time
    hold.ends('MISSION_PROGRAM_DEAD')
    assert world.px4.time - at == pytest.approx(5.0, abs=0.7)
    world.run(30.0, until=lambda: world.state.last_mission_id == 'm2')
    assert not world.px4.armed
    code, log = world.flight_node.stop()
    world.flight_node = None
    assert code == 0 and 'the battery is low' in log and 'MISSION_PROGRAM_DEAD' in log, log


def test_px4_restarts_between_two_flights_of_one_mission(world):
    world.start()
    world.begin()
    world.take_off()
    world.goal(Land).ends('OK')
    epoch = world.state.estimate_epoch
    world.run(3.0)
    assert world.state.mission_id == 'm1'  # it could fly again
    world.px4.restart()
    world.run(3.0, until=lambda: world.state.mission_id == '')
    assert (world.state.last_mission_id, world.state.last_mission_code) == ('m1', ft.Code.MAP_LOST)
    assert world.state.estimate_epoch > epoch
    world.goal(Takeoff, height=3.0).ends('WRONG_MISSION')
    world.begin('m2')
    world.take_off()
    assert world.px4.place[2] == pytest.approx(3.0, abs=0.4)


@pytest.mark.parametrize('gone', [0.5, 0.02], ids=['a while', 'less than a tick'])
def test_takeover_by_a_pilot_silences_the_node(world, gone):
    world.start()
    world.begin()
    world.take_off()
    leg = world.go_to(10.0, 0.0, 3.0)
    world.run(1.0)
    world.px4.pilot_takes()
    world.run(gone)
    world.px4.pilot_returns_offboard()
    leg.ends('PILOT_TOOK_OVER')
    world.run(0.3)
    at = world.px4.time
    world.run(3.0)
    assert not world.sent(since=at)
    assert world.state.phase == VehicleState.PHASE_HANDED_OVER
    assert not world.call(LandNow, reason='too late').accepted


@pytest.mark.parametrize('field', ['x', 'vz', 'heading'])
def test_a_position_that_is_not_a_number_silences_the_node(world, monkeypatch, field):
    """PX4 calls it valid all the same."""
    world.start()
    world.begin()
    world.take_off()
    leg = world.go_to(10.0, 0.0, 3.0)
    world.run(1.0)
    translate = world.as_px4

    def broken(item):
        msg = translate(item)
        if isinstance(msg, VehicleLocalPosition):
            setattr(msg, field, math.nan)
        return msg

    monkeypatch.setattr(world, 'as_px4', broken)
    leg.ends('POSITION_LOST')
    world.run(0.3)
    at = world.px4.time
    world.run(1.0)
    assert not world.sent(since=at)
    assert world.state.phase == VehicleState.PHASE_HANDED_OVER and not world.state.position_valid


@pytest.mark.parametrize('sideways', [0.8, 3.0], ids=['small jump', 'large jump'])
def test_after_a_jump_the_node_sends_the_present_state_three_times(world, sideways):
    world.start()
    world.begin()
    world.take_off()
    leg = world.go_to(8.0, 0.0, 3.0)
    world.run(2.0)
    at = world.px4.time
    world.px4.jump(sideways=(sideways, 0.0))
    world.run(1.0)
    kinds = [type(msg) for _, msg in world.sent(GotoSetpoint, TrajectorySetpoint, since=at)]
    first = kinds.index(TrajectorySetpoint)
    assert first <= 2  # goals that were on their way
    assert kinds[first : first + 4] == [TrajectorySetpoint] * 3 + [GotoSetpoint]
    assert TrajectorySetpoint not in kinds[first + 3 :]
    if sideways < 1.0:
        leg.ends('OK')
        assert world.px4.place[0] == pytest.approx(8.0, abs=0.4)  # the same true place
    else:
        leg.ends('POSITION_JUMP')
    assert world.state.last_jump.sec + world.state.last_jump.nanosec / 1e9 == pytest.approx(at, abs=0.05)


def test_unknown_stays_unknown_and_old_stays_old(world):
    world.silent = {VehicleLocalPosition, VehicleStatus, VehicleLandDetected}
    world.start()
    world.run(3.0)
    state = world.state
    assert not (state.px4_connected or state.position_valid or state.heading_valid)
    assert (state.ground, state.control) == (VehicleState.GROUND_UNKNOWN, VehicleState.CONTROL_UNKNOWN)
    assert state.not_ready_reason
    assert not world.seen.odometry and not world.seen.tf  # nobody can say whether it is valid
    world.silent = set()
    world.begin()
    assert world.seen.odometry and world.seen.tf
    world.px4.valid = False
    world.run(0.5)
    _, _, pose = world.seen.odometry[-1]
    numbers = (pose.pose.pose.position.x, pose.pose.pose.orientation.w, pose.twist.twist.linear.x)
    assert all(map(math.isnan, numbers)) and not world.state.position_valid
    transforms = len(world.seen.tf)
    world.run(0.5)
    assert len(world.seen.tf) == transforms
    world.px4.valid = True
    world.run(1.0)
    assert world.state.position_valid

    # PX4 falls silent. Its last words are not repeated with a new stamp.
    world.silent = {VehicleLocalPosition, VehicleStatus, VehicleLandDetected, VehicleOdometry}
    world.run(0.3)
    poses, transforms = len(world.seen.odometry), len(world.seen.tf)
    world.run(1.0)
    assert (len(world.seen.odometry), len(world.seen.tf)) == (poses, transforms)
    assert not world.state.position_valid and not world.state.px4_connected
    stamps = [msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9 for _, _, msg in world.seen.odometry]
    assert all(a < b for a, b in itertools.pairwise(stamps))
