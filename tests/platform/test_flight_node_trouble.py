"""The flight node when something breaks: the simulator, the node itself, or somebody else's program."""

import itertools
import os
import signal
import subprocess
import sys
import time

import pytest
from flight_interfaces_next.action import GoTo, Takeoff
from flight_interfaces_next.msg import VehicleState
from flight_interfaces_next.srv import BeginMission
from flight_stand_in import StandIn, spoil
from flight_world import LAND, LANDING
from px4_msgs.msg import OffboardControlMode


@pytest.fixture
def world():
    stand_in = StandIn(domain=176)
    try:
        yield stand_in
    finally:
        stand_in.close()


def test_a_stopped_simulator_keeps_the_state_alive_but_not_the_flight(world):
    world.start()
    world.begin()
    world.take_off()
    leg = world.go_to(15.0, 0.0, 3.0)
    world.run(1.0)
    world.clock_runs = False
    before, start = len(world.seen.states), time.monotonic()
    world.run(27.0)  # 9 s of real time
    assert (len(world.seen.states) - before) / (time.monotonic() - start) > 5
    assert not leg.result.done()
    leg.ends('PX4_DATA_LOST', seconds=20.0)
    beats = len(world.sent(OffboardControlMode))
    world.run(3.0)
    assert len(world.sent(OffboardControlMode)) == beats


# ---- when the node itself fails ----
AFTER_A_WHILE = """
calls = 0
def now_and_then(good, after):
    def run(*args, **kwargs):
        global calls
        calls += 1
        if calls > after:
            fail()
        return good(*args, **kwargs)
    return run
"""
BROKEN = {
    'a tick': 'flight_node.FlightCore._send = now_and_then(flight_node.FlightCore._send, 1500)',
    'a message from the mission': """
flight_node.ft.MissionProgress = now_and_then(flight_node.ft.MissionProgress, 60)
""",
    # ROS itself would log these and go on.
    'a new goal': 'flight_node.translate.point = fail',
    'the end of a goal': 'flight_node.translate.final_pose = fail',
    'a cancel': 'flight_node.ft.Cancel = fail',
}


@pytest.mark.parametrize('where', BROKEN)
def test_a_broken_node_falls_silent_and_px4_lands(world, where):
    world.start(before=spoil(AFTER_A_WHILE + BROKEN[where]))
    ended = world.flight_node.process.poll
    world.begin()
    world.goal(Takeoff, height=3.0)
    world.run(20.0, until=lambda: world.px4.place[2] > 2.0)
    if 'goal' in where or 'cancel' in where:
        world.run(20.0, until=world.phase('HOVERING'))  # before that, a new goal is refused
        goal = GoTo.Goal(mission_id='m1', sequence=5, timeout=0.0 if where == 'a cancel' else 1.0)
        goal.target.header.frame_id = 'mission'
        goal.target.point.x, goal.target.point.z = 9.0, 3.0
        sent = world.actions[GoTo].send_goal_async(goal)
        if where == 'a cancel':
            world.answer(sent).cancel_goal_async()
    world.run(20.0, until=lambda: ended() is not None)
    at = world.px4.time
    world.run(60.0, until=lambda: not world.px4.armed)
    assert not world.sent(since=at + 0.1)
    assert (world.px4.nav, world.px4.disarm_reason) == (world.px4.selected, LANDING)
    code, log = world.flight_node.stop()
    world.flight_node = None
    assert code == 1 and 'broken on purpose' in log


def test_a_killed_node_and_the_next_one(world):
    world.start()
    world.begin()
    world.take_off()
    world.flight_node.stop(signal.SIGKILL)
    at = world.px4.time
    world.run(2.0)
    assert world.px4.nav == LAND and world.px4.failsafe
    assert not world.sent(since=at + 0.1)
    world.start()
    # It comes back while PX4 is landing, and does not touch that.
    assert world.px4.armed and world.state.phase == VehicleState.PHASE_HANDED_OVER
    assert not world.call(BeginMission, mission_id='m2').accepted
    world.run(60.0, until=lambda: not world.px4.armed)
    down = world.px4.time
    world.begin('m3')
    assert world.px4.time - down > 5.0
    assert not world.sent(since=at + 0.1)
    world.take_off()


def test_the_heartbeat_survives_a_slow_subscriber_and_a_flood(world):
    """At the speed of real life. Somebody who reads our topics stops reading, and somebody else asks all the time."""
    world.speed = 1.0
    world.start()
    slow = """
import rclpy, time
from flight_interfaces_next.msg import VehicleState
from nav_msgs.msg import Odometry
rclpy.init()
node = rclpy.create_node('slow')
for kind, name in ((VehicleState, 'flight/state'), (Odometry, 'flight/odometry')):
    node.create_subscription(kind, name, lambda msg: time.sleep(1.0), 1000)
rclpy.spin(node)
"""
    env = {**os.environ, 'ROS_DOMAIN_ID': str(world.domain)}
    reader = subprocess.Popen([sys.executable, '-c', slow], env=env)
    try:
        world.begin()
        world.take_off()
        start = time.monotonic()
        for sequence in range(1000, 1050):
            world.go_to(sequence % 2, 0.0, 3.0, sequence=sequence)
        world.run(3.0)
    finally:
        reader.kill()
        reader.wait()
    beats = [at for _, at, msg in world.seen.sent if isinstance(msg, OffboardControlMode) and at > start]
    longest = max(b - a for a, b in itertools.pairwise(beats))
    print(f'longest gap between two heartbeats: {longest * 1000:.0f} ms, {len(beats)} of them')
    assert longest < 0.3  # PX4 waits 1 s
