"""Stopping the flight node. A stop is not a failure, so it must not look like one."""

import signal
import time

import pytest
from flight_stand_in import NodeProcess, StandIn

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
