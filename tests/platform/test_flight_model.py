"""Repeat the same flights on the point mass and on PX4 in Gazebo."""

import itertools
import math

import pytest
from flight_interfaces.action import Hold, Land
from flight_interfaces.srv import EndMission
from flight_world import LAND, OFFBOARD, Rig, ft
from px4_msgs.msg import VehicleCommand


class Model(Rig):
    def __init__(self):
        super().__init__()
        self.phases, self.modes = [], []

    def give(self, *inputs):
        outputs = super().give(*inputs)
        self.phases.append(self.phase)
        if self.px4.armed:
            self.modes.append((self.px4.nav, self.px4.failsafe))
        return outputs

    def finish(self):
        self.run(30, until=lambda: self.code() is not None)
        return self.code().name


def changes(items):
    return [value for value, _ in itertools.groupby(items)]


@pytest.mark.flight
@pytest.mark.parametrize('ending', ['land', 'no progress', 'no position'])
def test_model_agrees_with_px4(world, ending):
    model = Model().to(ft.Phase.IDLE)
    model.phases.clear()
    assert model.begin().accepted
    if ending == 'no position':
        world.filter_position()
    world.start()
    world.begin()

    def compare(stage, seconds):
        elapsed = model.now - before, world.time - start
        distance = math.dist(model.here, world.place)
        print(stage, 'model and PX4 seconds', elapsed, 'metres apart', distance)
        assert abs(elapsed[0] - elapsed[1]) <= seconds
        assert distance <= 0.6

    before, start = model.now, world.time
    model.takeoff(3.0)
    world.take_off(3.0)
    assert model.finish() == 'OK'
    compare('takeoff', 4.5)

    before, start = model.now, world.time
    model.goto(12, 0, 3, max_horizontal_speed=3.0)
    assert model.finish() == 'OK'
    world.go_to(12, 0, 3, max_horizontal_speed=3.0).ends('OK')
    compare('leg', 4.0)

    before, start = model.now, world.time
    if ending == 'land':
        model.land()
        assert model.finish() == 'OK'
        world.goal(Land).ends('OK')
        assert model.ask(ft.EndMission('m1')).accepted
        assert world.call(EndMission, mission_id='m1', completed=True).accepted
    else:
        model.hold(until_replaced=True)
        hold = world.goal(Hold, until_replaced=True)
        if ending == 'no position':
            model.down.cut.add(ft.Position)
            world.drop_until = math.inf
        else:
            model.alive = world.alive = False
        hold.ends(model.finish())
    model.run(30, until=lambda: model.phase == ft.Phase.IDLE)
    world.run(30, until=lambda: world.phase('IDLE')() and world.landed and not world.armed)
    compare('landing', 3.5)

    phases = changes(ft.Phase(msg.phase) for msg in world.states)
    assert phases[phases.index(ft.Phase.WAITING) :] == changes(model.phases)
    assert world.state.last_mission_code == model.core.vehicle_state().last_mission_code
    assert changes(world.modes) == changes(model.modes) == [(OFFBOARD, False), (LAND, ending == 'no position')]
    commands = [msg for _, msg in world.sent(VehicleCommand) if msg.command == msg.VEHICLE_CMD_NAV_LAND]
    assert len(commands) == len(model.sent(ft.AskToLand)) == int(ending != 'no position')
    assert model.px4.landed and not model.px4.armed
