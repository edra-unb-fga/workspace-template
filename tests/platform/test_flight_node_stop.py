"""Stopping the flight node. A stop is not a failure, so it must not look like one."""

import signal
import time

import pytest
from flight_interfaces.action import Takeoff
from flight_interfaces.msg import MissionProgress
from flight_stand_in import NodeProcess, StandIn
from px4_msgs.msg import VehicleCommand

NODES = 8


@pytest.fixture
def world():
    stand_in = StandIn(domain=177)
    try:
        yield stand_in
    finally:
        stand_in.close()


@pytest.mark.parametrize('how', [signal.SIGINT, signal.SIGTERM], ids=['Ctrl-C', 'terminate'])
@pytest.mark.parametrize('group', range(2))
def test_a_stop_under_traffic_ends_without_an_error(world, how, group):
    """Many nodes hear the same PX4, and each is stopped at another moment of its work. Twice, as ros2 launch does."""
    nodes = [NodeProcess(world.domain, 'use_sim_time:=true') for _ in range(NODES)]
    try:
        world.run(60.0, until=lambda: world.node.count_publishers('flight/state') == NODES)
        world.run(3.0)
        for number, node in enumerate(nodes):
            world.run(0.17 + 0.03 * number)
            for _ in range(40):  # so that it is at work when the signal comes
                world.send(world.odometry())
            time.sleep(0.002 * (number % 4))
            node.process.send_signal(how)
            node.process.send_signal(how)
        world.run(1.0)
        ends = [node.stop(how) for node in nodes]
    finally:
        for node in nodes:
            node.process.kill()
    assert [code for code, _ in ends] == [0] * NODES, '\n'.join(log for _, log in ends)
    assert not any(word in log for _, log in ends for word in ('Error', 'Exception', 'FATAL'))


@pytest.mark.parametrize(
    ('parameter', 'message'),
    [('max_radios:=5.0', 'unknown parameters: max_radios'), ('tolerance:=1.5', 'must not be above max_tolerance')],
)
def test_a_wrong_number_ends_the_node_at_once(world, parameter, message):
    node = NodeProcess(world.domain, parameter)
    world.run(20.0, until=lambda: node.process.poll() is not None)
    code, log = node.stop(signal.SIGKILL)
    assert code == 1 and message in log


# The signal comes while the core works out the step that arms.
STOPPED_WHILE_ARMING = """
import os, signal
step = flight_node.FlightCore.step
def stopped(self, clock, *inputs):
    out = step(self, clock, *inputs)
    if any(isinstance(item, flight_node.ft.Arm) for item in out):
        print('stopped while arming', file=flight_node.traceback.sys.stderr)
        os.kill(os.getpid(), signal.SIGTERM)
    return out
flight_node.FlightCore.step = stopped
"""


def test_a_stop_reaches_the_step_that_is_running(world):
    world.start(before=STOPPED_WHILE_ARMING)
    world.begin()
    world.goal(Takeoff, height=3.0)
    world.run(30.0, until=lambda: world.flight_node.process.poll() is not None)
    code, log = world.flight_node.stop()
    world.flight_node = None
    assert code == 0 and 'stopped while arming' in log
    commands = {msg.command for _, msg in world.sent(VehicleCommand)}
    assert commands == {VehicleCommand.VEHICLE_CMD_DO_SET_MODE}


# It is busy for half a second, and then says what each step gets.
BUSY = """
free = False
step = flight_node.FlightCore.step
def busy(self, clock, *inputs):
    global free
    if free:
        print('step', *(type(item).__name__ for item in inputs), file=flight_node.traceback.sys.stderr)
    if any(getattr(item, 'completed_ticks', 0) == 900 for item in inputs):
        flight_node.time.sleep(0.5)
        free = True
    return step(self, clock, *inputs)
flight_node.FlightCore.step = busy
"""


def test_the_timer_tells_a_late_tick_from_one_in_time(world):
    world.start(before=BUSY)
    world.progress.publish(MissionProgress(mission_id='nobody', completed_ticks=900))
    world.run(6.0)
    code, log = world.flight_node.stop()
    world.flight_node = None
    steps = [line.split()[1:] for line in log.splitlines() if line.startswith('step')]
    ticks = [step for step in steps if step in ([], ['Tick'])]
    assert code == 0 and ticks[0] == [] and ticks.count([]) < 3 and ticks.count(['Tick']) > 10
