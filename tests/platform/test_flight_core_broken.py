"""Tests of the tests: a core with one realistic mistake must fail the test that is there for it."""

import importlib.util
import sys
from functools import partial

import pytest

import edra_pytest

sys.path.insert(0, str(edra_pytest.repo_root() / 'tests/platform'))
import flight_random
import flight_world
import test_flight_core_rules as rules
import test_flight_core_table as table
from flight_world import ft

Phase = ft.Phase


def cell(event, phase):
    return partial(table.check_cell, event, phase, next(word for e, p, word in table.CELLS if (e, p) == (event, phase)))


# What is wrong: (the right code, the broken code, the test that must notice).
BROKEN = {
    'a failsafe that keeps Offboard is not a takeover': (
        'if ours and not s.failsafe:',
        'if ours:',
        partial(table.test_who_took_over, {'failsafe': True}, ft.Code.PX4_FAILSAFE),
    ),
    'the heartbeat goes on while PX4 lands': (
        'isinstance(state, Landing) and state.asked_at is None and self.arm is None\n        return',
        'isinstance(state, Landing) and self.arm is None\n        return',
        rules.test_a_landing_is_asked_once_and_then_the_adapter_only_watches,
    ),
    'the landing is asked again half a second later': (
        'if isinstance(state, Landing) and state.asked_at is None and stop',
        'if isinstance(state, Landing) and (state.asked_at is None or self.now - state.asked_at >= 0.5) and stop',
        rules.test_a_landing_is_asked_once_and_then_the_adapter_only_watches,
    ),
    'the landing is asked with an old status': (
        'if in_control and self._age(s) < self.numbers.status_max_age_to_land:',
        'if in_control:',
        partial(rules.test_a_landing_is_only_asked_with_a_fresh_status, 1.1, False),
    ),
    'the landing does not brake first': (
        'return Stop(self._stopping_point(), self.now + self.numbers.brake_limit)',
        'return Stop(self._stopping_point(), self.now)',
        rules.test_wind_can_delay_a_landing_but_not_prevent_it,
    ),
    'after a start it does not wait': (
        'return safe and self.now - state.down_since >= state.quiet_for',
        'return safe',
        rules.test_after_a_start_the_adapter_is_silent_until_five_quiet_seconds,
    ),
    '"disarmed" is believed before PX4 reported armed': (
        'return safe and self.armed_at is not None',
        'return safe',
        table.test_disarmed_is_old_news_until_px4_has_reported_armed,
    ),
    'a landing is over while the arm command is still on its way': (
        'return safe and self.arm is None',
        'return safe',
        partial(rules.check_arm_on_its_way, 'end', 'armed'),
    ),
    'an open arm command is forgotten after a while': (
        "        if self.arm:\n            return 'an arm",
        "        if self.arm and self.now - self.arm.sent_at < 20:\n            return 'an arm",
        rules.test_an_open_arm_command_is_settled_by_an_answered_disarm,
    ),
    'a pilot who arms settles our arm command': (
        'if isinstance(self.state, TakingOff | Landing) and status.nav == Nav.OFFBOARD:',
        'if True:',
        partial(rules.test_a_pilot_who_arms_does_not_settle_our_arm_command, True),
    ),
    'an answered disarm is enough without fresh reports': (
        'if self._safe() and min(self.status.stamp, self.landed.stamp) > arm.disarm_accepted:',
        'if self._safe():',
        rules.test_an_accepted_disarm_is_not_enough_without_fresh_reports,
    ),
    'an accepted "arm" counts as an answered disarm': (
        'elif ack.sender == Sender.DISARM and self.arm',
        'elif self.arm',
        partial(rules.test_other_answers_do_not_settle_it, 'LAND', 0),
    ),
    'an order to end during a landing is swallowed': (
        'case EndMission(mission_id=mission.id) if mission.ending is None:',
        'case EndMission(mission_id=mission.id) if mission.ending is None and not isinstance(self.state, Landing):',
        cell('mission end', Phase.LANDING),
    ),
    'an order to end that comes with the start is swallowed': (
        'self._remember(order)  # what',
        'pass  # what',
        partial(rules.test_an_order_to_end_that_comes_with_the_start_of_a_mission_ends_it, ft.LandNow(), True),
    ),
    'losing the position comes before landed and disarmed': (
        'if self._down():\n            in_takeoff',
        'if self._down() and not self._position_lost():\n            in_takeoff',
        partial(rules.check_priority, 'landed', 'position lost'),
    ),
    'a cancelled takeoff on the ground hovers': (
        'if isinstance(self.state, TakingOff) and self._touches_ground():\n                    self._land',
        'if False:\n                    self._land',
        partial(table.test_a_takeoff_that_ends_on_the_ground_lands_and_disarms, 'goal cancelled'),
    ),
    'a lost position lands instead of going silent': (
        "'fail, ground',   'SILENT',             'SILENT',             'SILENT',             'SILENT',     'SILENT',   'note'),\n    'land now'",
        "'fail, ground',   'LAND',               'LAND',               'LAND',               'LAND',       'SILENT',   'note'),\n    'land now'",
        cell('position lost', Phase.MOVING),
    ),
    'a jump does not move the origin': (
        'self.mission.origin = add(self.mission.origin, (dx, dy, dz))',
        'pass',
        rules.test_the_jump_procedure_message_by_message,
    ),
    'a jump moves the origin the wrong way': (
        'self.mission.origin = add(self.mission.origin, (dx, dy, dz))',
        'self.mission.origin = sub(self.mission.origin, (dx, dy, dz))',
        partial(rules.test_a_jump_on_the_ground_moves_only_the_numbers, Phase.WAITING),
    ),
    'goals flow on during the jump procedure': (
        'if not self.restart:\n',
        'if True:\n',
        rules.test_the_jump_procedure_message_by_message,
    ),
    'a drone on the ground gets the jump procedure': (
        'if not self._steers() or self._touches_ground():',
        'if not self._steers():',
        partial(rules.test_a_jump_on_the_ground_moves_only_the_numbers, Phase.TAKING_OFF),
    ),
    'the reset counter does not wrap around': (
        '((a - b) % 256 for',
        '(abs(a - b) for',
        rules.test_a_missed_jump_counts_also_when_the_counter_starts_again,
    ),
    'keep does not follow a heading jump': (
        'self.heading = wrap(self.heading + new.heading_delta) if known else new.heading',
        'pass',
        rules.test_a_heading_jump_while_turning,
    ),
    'braking aims at the present position': (
        'k = math.hypot(vx, vy) / n.brake_divisor + n.brake_lead',
        'k = 0.0',
        rules.test_the_stopping_point,
    ),
    'each Hold brakes from the beginning again': (
        "Holding(goal, getattr(self.state, 'stop', None) or self._stop())",
        'Holding(goal, Stop(self._stopping_point(), self.now + self.numbers.brake_limit))',
        rules.test_a_hold_takes_over_the_braking_with_its_point_and_limit,
    ),
    'arrived does not mean slow': (
        'return self._slow() and math.dist',
        'return math.dist',
        rules.test_arriving_means_slow_as_well,
    ),
    'a repeated goal number is accepted': (
        'if goal.sequence <= mission.last_sequence:',
        'if goal.sequence < mission.last_sequence:',
        rules.test_goal_numbers_only_grow_also_after_a_refusal,
    ),
    'a cancelled goal starts when it comes late': (
        'return goal.sequence <= self.cancelled_through or goal.sequence in self.cancelled',
        'return False',
        rules.test_a_cancelled_goal_cannot_start_later,
    ),
    'any sign of life counts, also from a frozen tree': (
        'if item.completed_ticks > mission.ticks:',
        'if item.completed_ticks >= mission.ticks:',
        rules.test_a_frozen_tree_does_not_look_alive,
    ),
    'an older message replaces a newer one': (
        'return (old is None or item.stamp > old.stamp) and item.stamp',
        'return item.stamp',
        rules.test_an_older_message_does_not_replace_a_newer_one,
    ),
    'a clock that runs backwards is not noticed': (
        'if self.now is not None and clock.now < self.now:',
        'if False:',
        partial(rules.test_a_clock_that_runs_backwards, Phase.MOVING),
    ),
    'a speed above the limit is quietly lowered': (
        "raise Refused(Code.OUTSIDE_LIMITS, f'{name} speed {asked:g} is above the limit of {limit:g}')",
        'return limit',
        rules.test_the_missions_limits_are_stricter_and_never_quietly_lowered,
    ),
    'a stamp from the future is accepted': (
        'if not 0 <= age <',
        'if not age <',
        partial(rules.test_frames_that_are_refused, 'body_level', -0.1),
    ),
    'the takeoff turns while touching the ground': (
        'heading = None if on_ground else self._heading_to_command()',
        'heading = self._heading_to_command()',
        rules.test_a_takeoff_does_not_turn_on_the_ground,
    ),
}


def broken_core(right, wrong):
    """The core with this one change. Its types are the real ones."""
    spec = importlib.util.find_spec('px4_flight_adapter.flight_core')
    source = spec.loader.get_source(spec.name)
    assert source.count(right) == 1, f'found {source.count(right)} times: {right}'
    module = importlib.util.module_from_spec(spec)
    exec(compile(source.replace(right, wrong), spec.origin, 'exec'), module.__dict__)
    return module


@pytest.mark.parametrize('name', BROKEN)
def test_a_broken_core_is_caught(name, monkeypatch):
    right, wrong, notice = BROKEN[name]
    notice()  # the test passes with the real core
    monkeypatch.setattr(flight_world, 'flight_core', broken_core(right, wrong))
    with pytest.raises((AssertionError, StopIteration)):
        notice()


# Random flights that end badly with a broken core. They show that the judge can see it.
SEEDS = {
    'the heartbeat goes on while PX4 lands': 1,
    'the landing is asked again half a second later': 11,
    'the landing is asked with an old status': 136,
    'an open arm command is forgotten after a while': 39,
    'a pilot who arms settles our arm command': 118570,  # random flights found this one in the real core
    'an order to end during a landing is swallowed': 262,
    'a lost position lands instead of going silent': 56,
    'a jump does not move the origin': 64,
    'a jump moves the origin the wrong way': 64,
    'a drone on the ground gets the jump procedure': 81,
    'a cancelled goal starts when it comes late': 11,
    'a clock that runs backwards is not noticed': 1,
}


@pytest.mark.parametrize('name', SEEDS)
def test_the_judge_of_the_random_flights_sees_it(name, monkeypatch):
    right, wrong, _ = BROKEN[name]
    assert not flight_random.fly(SEEDS[name]).safety
    monkeypatch.setattr(flight_world, 'flight_core', broken_core(right, wrong))
    assert flight_random.fly(SEEDS[name]).safety
