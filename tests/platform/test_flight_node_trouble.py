"""The flight node when something breaks: the simulator, the node itself, or somebody else's program."""

import itertools
import os
import signal
import subprocess
import sys
import time

import pytest
from action_msgs.srv import CancelGoal
from flight_interfaces.action import GoTo, Hold, Land, Takeoff
from flight_interfaces.msg import MissionProgress, VehicleState
from flight_interfaces.srv import BeginMission, EndMission
from flight_stand_in import StandIn, spoil
from flight_world import LAND, LANDING, ft
from px4_msgs.msg import OffboardControlMode
from rclpy.action import ActionClient
from rclpy.qos import HistoryPolicy, QoSProfile
from unique_identifier_msgs.msg import UUID

USUAL = QoSProfile(depth=10)
PATIENT = QoSProfile(history=HistoryPolicy.KEEP_ALL)  # a sender that loses nothing on its own side


@pytest.fixture
def world():
    stand_in = StandIn(domain=176, quiet_after_start=0.5)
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


# ---- when a lot arrives at once ----
BLOCK = 0.3  # s
BLOCKED = f"""
step = flight_node.FlightCore.step
def slow(self, clock, *inputs):
    if any(getattr(item, 'completed_ticks', 0) == 900 for item in inputs):
        flight_node.time.sleep({BLOCK})
        print('free', flight_node.time.monotonic(), file=flight_node.traceback.sys.stderr)
    for item in inputs:
        if isinstance(item, (flight_node.ft.EndMission, flight_node.ft.Hold)):
            print(type(item).__name__, flight_node.time.monotonic(), file=flight_node.traceback.sys.stderr)
    return step(self, clock, *inputs)
flight_node.FlightCore.step = slow
"""


@pytest.fixture
def busy(world):
    """A drone that holds, at the speed of real life. ``busy()`` keeps the node at work, so that all waits in line."""
    world.start(before=BLOCKED)
    world.begin()
    world.take_off()
    world.hold = world.goal(Hold, until_replaced=True)
    world.run(0.5)
    world.speed = 1.0
    world.due = time.monotonic()

    def block():
        world.progress.publish(MissionProgress(mission_id='other', completed_ticks=900))
        time.sleep(0.05)

    return block


def end_it(world, first):
    return world.services[EndMission].call_async(EndMission.Request(mission_id='m1' if first else 'other'))


def cancel_it(world, first):
    request = CancelGoal.Request()
    request.goal_info.goal_id = world.hold.handle.goal_id if first else UUID(uuid=[7] * 16)
    return world.cancel.call_async(request)


def land_it(world, first):
    # The numbers of the others were used before.
    return world.actions[Land].send_goal_async(Land.Goal(mission_id='m1', sequence=3 if first else 1))


@pytest.mark.parametrize(
    'order, code',
    [(end_it, 'MISSION_ENDED'), (cancel_it, 'CANCELLED'), (land_it, 'REPLACED')],
    ids=('end', 'cancel', 'land'),
)
@pytest.mark.parametrize('others, sender', [(12, USUAL), (300, PATIENT)], ids=['12', '300'])
def test_no_order_gets_lost_in_a_crowd(world, busy, order, code, others, sender):
    """The one that counts comes first, and a queue that is full drops the oldest."""
    world.cancel = world.node.create_client(CancelGoal, 'flight/hold/_action/cancel_goal', qos_profile=sender)
    world.services[EndMission] = world.node.create_client(EndMission, 'flight/end_mission', qos_profile=sender)
    world.actions[Land] = ActionClient(world.node, Land, 'flight/land', goal_service_qos_profile=sender)
    world.run(1.0)
    busy()
    calls = [order(world, first=n == 0) for n in range(others + 1)]
    world.hold.ends(code, seconds=5.0)
    answers = 10 if sender is USUAL else others + 1  # the usual sender drops the older ones itself
    world.run(5.0, until=lambda: sum(call.done() for call in calls) >= answers)


def test_fifty_waiting_goals_delay_the_end_of_the_mission_by_less_than_a_fifth_of_a_second(world, busy):
    world.actions[Hold] = ActionClient(world.node, Hold, 'flight/hold', goal_service_qos_profile=PATIENT)
    world.run(1.0)

    def crowd():
        for _ in range(50):
            world.sequence += 1
            goal = Hold.Goal(mission_id='m1', sequence=world.sequence, duration=9.0)
            world.last = world.actions[Hold].send_goal_async(goal)

    busy()
    crowd()
    world.answer(world.last)
    world.run(0.5)
    crowd()
    sent = time.monotonic()
    assert world.answer(end_it(world, first=True)).accepted
    code, log = world.flight_node.stop()
    world.flight_node = None
    at = {'free': [], 'Hold': [], 'EndMission': []}
    for word, moment in (line.split() for line in log.splitlines() if line.split()[0] in at):
        at[word].append(float(moment))
    free, end = at['free'][0], at['EndMission'][0]
    waited = [moment for moment in at['Hold'] if moment > free][:50]
    print(
        f'50 goals: {(waited[-1] - free) * 1000:.0f} ms. The end of the mission behind 50: {(end - sent) * 1000:.0f} ms'
    )
    # Nobody promises that ROS keeps the order between a goal and a request, so both count.
    assert code == 0 and len(waited) == 50 and waited[-1] - free < 0.2 and end - sent < 0.2


def test_a_cancel_by_number_does_not_get_lost_in_a_crowd(world, busy):
    publisher = world.node.create_publisher(MissionProgress, 'flight/mission_progress', PATIENT)
    world.run(1.0)
    busy()
    world.alive = False
    publisher.publish(MissionProgress(mission_id='m1', cancelled_through=2))
    for _ in range(50):
        publisher.publish(MissionProgress(mission_id='other'))
    world.hold.ends('CANCELLED', seconds=3.0)


def test_an_old_request_for_a_result_does_not_get_lost_in_a_crowd(world, busy):
    kind = Hold.Impl.GetResultService
    client = world.node.create_client(kind, 'flight/hold/_action/get_result', qos_profile=PATIENT)
    world.run(1.0)
    busy()
    first = client.call_async(kind.Request(goal_id=world.hold.handle.goal_id))
    for n in range(50):
        client.call_async(kind.Request(goal_id=UUID(uuid=[n] * 16)))
    world.run(1.0)
    assert not first.done()
    world.hold.cancel()
    assert world.answer(first).result.code == ft.Code.CANCELLED


def test_cancel_all_reaches_the_goal_behind_one_that_has_just_ended(world, busy):
    """The first one has its answer, but ROS has not ended it yet. ROS asks us about both."""
    cancel = world.node.create_client(CancelGoal, 'flight/go_to/_action/cancel_goal')
    world.go_to(10.0, 0.0, 3.0)
    world.run(1.0)
    busy()
    goal = GoTo.Goal(mission_id='m1', sequence=world.sequence + 1)
    goal.target.header.frame_id = 'mission'
    goal.target.point.x, goal.target.point.z = 9.0, 3.0
    sent = world.actions[GoTo].send_goal_async(goal)
    time.sleep(0.01)
    asked = cancel.call_async(CancelGoal.Request())  # no ID and no time: all of them
    second = world.answer(sent)
    assert second.goal_id in [info.goal_id for info in world.answer(asked).goals_canceling]
    assert world.answer(second.get_result_async()).result.code == ft.Code.CANCELLED
    world.run(10.0, until=world.phase('HOVERING'))


def test_cancelling_a_refused_goal_does_not_touch_the_one_with_the_same_number(world, busy):
    cancel = world.node.create_client(CancelGoal, 'flight/hold/_action/cancel_goal')
    world.run(1.0)
    busy()
    twin = UUID(uuid=list(range(16)))
    sent = world.actions[Hold].send_goal_async(world.hold.goal, goal_uuid=twin)
    time.sleep(0.01)
    request = CancelGoal.Request()
    request.goal_info.goal_id = twin
    asked = cancel.call_async(request)
    refused = world.answer(world.answer(sent).get_result_async())
    assert refused.result.code == ft.Code.OUT_OF_ORDER
    world.answer(asked)
    world.run(1.0)
    assert not world.hold.result.done() and world.phase('HOLDING')()
    assert world.hold.cancel().goals_canceling
    world.hold.ends('CANCELLED')


def test_the_final_pose_and_its_time_belong_together(world, busy):
    """A cancel by number between two positions. The answer waits its turn, behind the second position."""
    leg = world.go_to(10.0, 0.0, 3.0)
    world.run(0.3)
    world.alive = False
    busy()
    sent = {}
    for n in range(2):
        if n:
            world.progress.publish(MissionProgress(mission_id='m1', cancelled_through=3))
            time.sleep(0.01)
        msg = world.as_px4(world.px4.position())
        msg.timestamp_sample += 10_000 + 20_000 * n
        msg.y += 0.1 * n
        sent[msg.timestamp_sample] = msg.y - 3.0  # the mission began at 3 m east
        world.send(msg)
        time.sleep(0.01)
    pose = leg.ends('CANCELLED').result.final_pose
    stamp = pose.header.stamp.sec * 1_000_000 + round(pose.header.stamp.nanosec / 1000)
    assert pose.pose.position.x == pytest.approx(sent[stamp], abs=0.001)


# ---- a real drone: no /clock, and PX4's own time ----
@pytest.fixture
def real():
    stand_in = StandIn(domain=179, speed=1.0, simulated=False)
    try:
        yield stand_in
    finally:
        stand_in.close()


def test_a_flight_on_the_clocks_of_a_real_drone(real):
    real.start()
    real.begin()
    real.take_off(2.0)
    real.goal(Hold, duration=0.5).ends('OK')
    real.go_to(1.0, 0.0, 0.0, frame='body_level', stamp=time.time()).ends('OK')
    at = time.time()
    real.goal(Land).ends('OK')
    stamps = [msg.header.stamp.sec for _, _, msg in real.seen.odometry[-10:]]
    assert all(at - 1 <= stamp <= time.time() for stamp in stamps)
    real.px4.restart()
    real.stamps_from = 2.0 - real.px4.time
    real.run(5.0, until=lambda: real.state.last_mission_code == ft.Code.MAP_LOST)


def test_a_wrong_setting_on_a_real_drone_is_named(real):
    real.stamps_from = time.time()
    real.start()
    real.run(7.0)
    assert 'UXRCE_DDS_SYNCT' in real.state.not_ready_reason
    assert real.state.ground == VehicleState.GROUND_UNKNOWN and not real.sent()
    reply = real.call(BeginMission, mission_id='m1')
    assert not reply.accepted
    real.stamps_from = -5.0  # right, and PX4 has started again
    real.begin('m2')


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
    # Late enough to be in the air after startup.
    'a tick': 'flight_node.FlightCore._send = now_and_then(flight_node.FlightCore._send, 2500)',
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
    world.quiet_after_start = None  # Exercise the real node default on both starts.
    world.start()
    world.begin()
    world.take_off()
    world.flight_node.stop(signal.SIGKILL)
    at = world.px4.time
    down = []  # when it landed: PX4 may do that before this test looks
    world.on_step = lambda: world.px4.armed or down.append((world.px4.time, time.monotonic()))
    world.run(2.0)
    assert world.px4.nav == LAND and world.px4.failsafe
    assert not world.sent(since=at + 0.1)
    fast, world.speed = world.speed, 0.5  # a new process takes its time, and PX4 lands meanwhile
    world.start()
    world.speed = fast
    # It comes back while PX4 is landing, and does not touch that.
    assert world.px4.armed and world.state.phase == VehicleState.PHASE_HANDED_OVER
    assert not world.call(BeginMission, mission_id='m2').accepted
    world.run(60.0, until=lambda: not world.px4.armed)
    world.begin('m3')
    assert world.px4.time - down[0][0] > 5.0
    assert time.monotonic() - down[0][1] >= 5.0
    assert not world.sent(since=at + 0.1)
    world.take_off()


def test_the_heartbeat_survives_a_slow_subscriber_and_a_flood(world):
    """At the speed of real life. Somebody who reads our topics stops reading, and somebody else asks all the time."""
    world.speed = 1.0
    world.start()
    slow = """
import rclpy, time
from flight_interfaces.msg import VehicleState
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
