"""The flight node as a program of its own, flying PX4 over real ROS topics, services and actions."""

import itertools
import math
import subprocess
import sys
import time

import pytest
from flight_interfaces.action import GoTo, Hold, Land, Takeoff
from flight_interfaces.msg import VehicleState
from flight_interfaces.srv import BeginMission, EndMission, LandNow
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

from px4_flight_adapter import flight_types as ft


@pytest.mark.flight
def test_fast_flight_keeps_the_heartbeat_through_commands_and_a_jump(world):
    world.filter_position()
    world.start()
    world.begin()
    world.take_off()
    world.jump = (0.8, 0.0)
    world.run(3.0)
    world.goal(Land).ends('OK')
    beats = [at for at, _ in world.sent(OffboardControlMode)]
    gaps = [b - a for a, b in itertools.pairwise(beats)]
    assert max(gaps) < 0.5
    assert len(beats) > 15 * (beats[-1] - beats[0])
    assert len(world.sent(TrajectorySetpoint)) == 3


@pytest.mark.flight
def test_all_four_goals_fly_and_answer(world):
    world.start()
    limits = world.begin(max_radius=20.0).limits
    assert (limits.max_radius, limits.max_height, limits.max_horizontal_speed) == (20.0, 20.0, 5.0)
    up = world.take_off(3.0)
    assert up.feedback[-1].height == pytest.approx(3.0, abs=0.5)
    assert world.goal_log[-1].pose.position.z == pytest.approx(3.0, abs=0.3)
    world.goal_log.clear()

    # 4 m north and 2 m east of the start, looking north.
    leg = world.go_to(2.0, 4.0, 3.0, heading_mode=GoTo.Goal.HEADING_ANGLE, heading=math.radians(90))
    pose = leg.ends('OK').result.final_pose
    assert world.place == pytest.approx([2.0, 4.0, 3.0], abs=0.4)
    assert math.degrees(world.heading) == pytest.approx(90, abs=6)
    assert pose.header.frame_id == 'mission'
    assert [pose.pose.position.x, pose.pose.position.y, pose.pose.position.z] == pytest.approx(world.place, abs=0.3)
    assert 2 * math.degrees(math.atan2(pose.pose.orientation.z, pose.pose.orientation.w)) == pytest.approx(90, abs=6)
    assert leg.feedback[0].distance_remaining > 4.0 > leg.feedback[-1].distance_remaining
    assert max(item.speed for item in leg.feedback) > 1.0
    # As PX4 got it: north, east, down, and 0 is north.
    _, last = world.sent(GotoSetpoint)[-1]
    assert list(last.position) == pytest.approx(
        [world.origin[1] + 4.0, world.origin[0] + 2.0, -world.origin[2] - 3.0], abs=0.2
    )
    assert last.flag_control_heading and last.heading == pytest.approx(0.0, abs=1e-6)

    # For people who watch: the goal while it runs, and nothing after it.
    shown = world.goal_log[-1]
    assert shown.header.frame_id == 'mission' and shown.header.stamp.sec > 0
    assert [shown.pose.position.x, shown.pose.position.y, shown.pose.position.z] == [2.0, 4.0, 3.0]
    assert shown.pose.orientation.z == pytest.approx(math.sin(math.radians(45)))
    world.goal_log.clear()

    stay = world.goal(Hold, duration=1.0)
    stay.ends('OK')
    assert not world.goal_log
    assert stay.feedback[0].remaining == pytest.approx(1.0, abs=0.2) and stay.feedback[0].speed < 0.3
    down = world.goal(Land)
    down.ends('OK')
    world.run(5, until=lambda: not world.armed and world.landed)
    assert down.feedback[0].height == pytest.approx(3.0, abs=0.5)
    reply = world.call(EndMission, mission_id='m1', completed=True)
    assert reply.accepted and reply.on_ground and reply.code == 0
    world.run(3, until=lambda: world.state.last_mission_id == 'm1')
    assert world.state.last_mission_code == 0

    # What PX4 got.
    assert not world.sent(TrajectorySetpoint)
    beats = [at for at, _ in world.sent(OffboardControlMode)]
    at, first_command = world.sent(VehicleCommand)[0]
    assert first_command.param2 == 6.0 and at - beats[0] >= 1.0  # Offboard, and the messages took a moment
    assert all(min(abs(at - beat) for beat in beats) < 0.2 for at, _ in world.sent(GotoSetpoint))


@pytest.mark.flight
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
    world.go_to(9.0, 0.0, 3.0, frame='body_level', stamp=world.time - 1.0).ends('UNKNOWN_FRAME')
    assert not flying.result.done()  # none of them touched it
    here, heading = world.place[:2], world.heading
    world.go_to(2.0, 1.0, 0.0, frame='body_level', stamp=world.time).ends('OK')
    x, y = (a - b for a, b in zip(world.place, here, strict=False))
    # It moved on for some tenths of a second before the goal counted.
    assert x == pytest.approx(2.0 * math.cos(heading) - 1.0 * math.sin(heading), abs=1.2)
    assert y == pytest.approx(2.0 * math.sin(heading) + 1.0 * math.cos(heading), abs=0.5)
    flying.ends('REPLACED')


@pytest.mark.flight
def test_cancel_is_answered_at_once_and_the_drone_brakes(world):
    world.start()
    world.begin()
    up = world.goal(Takeoff, height=5.0)
    world.run(15.0, until=lambda: world.place[2] > 1.5)
    assert up.cancel().goals_canceling
    assert up.ends('CANCELLED').status == 5  # STATUS_CANCELED
    leg = world.go_to(15.0, 0.0, 3.0, max_horizontal_speed=3.0)
    # Cancel in the middle of the leg, after accelerating out of the climb.
    world.run(10, until=lambda: world.place[0] >= 6 and world.velocity[0] > 2.5)
    before, x = world.time, world.place[0]
    assert leg.cancel().goals_canceling
    assert leg.ends('CANCELLED').status == 5
    assert world.time - before < 1.0 and world.velocity[0] > 0.5  # it is still braking
    # The next goal may come while it brakes. A hold takes the braking over.
    hold = world.goal(Hold, until_replaced=True)
    world.run(10.0, until=lambda: math.hypot(*world.velocity) < 0.3)
    assert 0.5 < world.place[0] - x < 5.0 and math.hypot(*world.velocity) < 0.3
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


@pytest.mark.flight
def test_two_clients_and_one_that_dies(world):
    world.start()
    world.begin()
    world.take_off()
    mine = world.go_to(-40.0, 0.0, 3.0, max_horizontal_speed=0.5)  # long enough for the other program to start
    other = subprocess.Popen([sys.executable, '-c', CLIENT], stdout=subprocess.PIPE, text=True)
    try:
        mine.ends('REPLACED')  # by the other client's goal
        heard = time.monotonic()
        world.run(20.0, until=lambda: time.monotonic() - heard > 2.0)  # real time, to hear that it was accepted
    finally:
        other.kill()
        said, _ = other.communicate()
    assert said == 'accepted True\n'
    # Its goal goes on, and the end of it finds nobody. The one who is left can still fly.
    world.run(60.0, until=lambda: world.state.phase == VehicleState.PHASE_HOVERING)
    assert world.place[0] == pytest.approx(6.0, abs=0.5)
    world.go_to(1.0, 0.0, 3.0, sequence=10).ends('OUT_OF_ORDER')
    first, second = world.go_to(1.0, 0.0, 3.0, sequence=11), world.go_to(2.0, 0.0, 3.0, sequence=12)
    first.ends('REPLACED')
    second.ends('OK')


@pytest.mark.flight
def test_a_dead_mission_program_and_land_now_land_the_drone(world):
    world.filter_battery()
    world.start()
    world.begin()
    world.take_off()
    reply = world.call(LandNow, reason='test')
    assert reply.accepted
    world.run(30, until=lambda: world.state.last_mission_id == 'm1' and not world.armed)
    assert world.state.last_mission_code == ft.Code.LAND_NOW
    world.begin('m2')
    world.take_off()
    hold = world.goal(Hold, until_replaced=True)
    # A warning in the log first, and then an error. ROS refuses both from one place in the code.
    world.low = True
    world.run(5, until=lambda: world.state.battery == VehicleState.BATTERY_LOW)
    world.alive = False
    at = world.time
    hold.ends('MISSION_PROGRAM_DEAD')
    assert world.time - at == pytest.approx(5.0, abs=0.7)
    world.run(30, until=lambda: world.state.last_mission_id == 'm2' and not world.armed)
    assert world.state.last_mission_code == ft.Code.MISSION_PROGRAM_DEAD
    code, log = world.stop()
    assert code == 0 and 'the battery is low' in log and 'MISSION_PROGRAM_DEAD' in log, log


@pytest.mark.parametrize('gone', [0.5, 0.02], ids=['a while', 'less than a tick'])
def test_takeover_by_a_pilot_silences_the_node(world, gone):
    world.start()
    world.begin()
    world.take_off()
    leg = world.go_to(10.0, 0.0, 3.0)
    world.run(1.0)
    world.nav = 2
    world.run(gone)
    world.nav = 14
    leg.ends('PILOT_TOOK_OVER')
    world.run(0.3)
    at = world.time
    world.run(3.0)
    assert not world.sent(since=at)
    assert world.state.phase == VehicleState.PHASE_HANDED_OVER
    assert not world.call(LandNow, reason='too late').accepted


@pytest.mark.parametrize('field', ['x', 'vz', 'heading'])
def test_a_position_that_is_not_a_number_silences_the_node(world, field):
    """PX4 calls it valid all the same."""
    world.start()
    world.begin()
    world.take_off()
    leg = world.go_to(10.0, 0.0, 3.0)
    world.run(1.0)
    world.invalid = field
    leg.ends('POSITION_LOST')
    world.run(0.3)
    at = world.time
    world.run(1.0)
    assert not world.sent(since=at)
    assert world.state.phase == VehicleState.PHASE_HANDED_OVER and not world.state.position_valid


@pytest.mark.parametrize('sideways', [0.8, 3.0], ids=['small jump', 'large jump'])
@pytest.mark.flight
def test_after_a_jump_the_node_sends_the_present_state_three_times(world, sideways):
    world.filter_position()
    world.start()
    world.begin()
    world.take_off()
    leg = world.go_to(8.0, 0.0, 3.0)
    world.run(2.0)
    at = world.time
    world.jump = (sideways, 0.0)
    world.run(1.0)
    kinds = [type(msg) for _, msg in world.sent(GotoSetpoint, TrajectorySetpoint, since=at)]
    first = kinds.index(TrajectorySetpoint)
    assert kinds[first : first + 4] == [TrajectorySetpoint] * 3 + [GotoSetpoint]
    assert TrajectorySetpoint not in kinds[first + 3 :]
    if sideways < 1.0:
        leg.ends('OK')
        assert world.place[0] == pytest.approx(8.0, abs=0.4)  # the same true place
    else:
        leg.ends('POSITION_JUMP')
    assert world.state.last_jump.sec + world.state.last_jump.nanosec / 1e9 == pytest.approx(world.jump_at, abs=0.001)


def test_unknown_stays_unknown_and_old_stays_old(world):
    world.silent = {VehicleLocalPosition, VehicleStatus, VehicleLandDetected}
    world.start()
    world.run(3.0)
    state = world.state
    assert not (state.px4_connected or state.position_valid or state.heading_valid)
    assert (state.ground, state.control) == (VehicleState.GROUND_UNKNOWN, VehicleState.CONTROL_UNKNOWN)
    assert state.not_ready_reason
    assert not world.odometry_log and not world.transforms  # nobody can say whether it is valid
    world.silent = set()
    world.begin()
    assert world.odometry_log and world.transforms
    world.valid = False
    world.run(0.5)
    pose = world.odometry_log[-1]
    numbers = (pose.pose.pose.position.x, pose.pose.pose.orientation.w, pose.twist.twist.linear.x)
    assert all(map(math.isnan, numbers)) and not world.state.position_valid
    transforms = len(world.transforms)
    world.run(0.5)
    assert len(world.transforms) == transforms
    world.valid = True
    world.run(1.0)
    assert world.state.position_valid

    # PX4 falls silent. Its last words are not repeated with a new stamp.
    world.silent = {VehicleLocalPosition, VehicleStatus, VehicleLandDetected, VehicleOdometry}
    world.run(0.3)
    poses, transforms = len(world.odometry_log), len(world.transforms)
    world.run(1.0)
    assert (len(world.odometry_log), len(world.transforms)) == (poses, transforms)
    assert not world.state.position_valid and not world.state.px4_connected
    stamps = [msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9 for msg in world.odometry_log]
    assert all(a < b for a, b in itertools.pairwise(stamps))
