"""Whole-system random trouble tests (Layer 1 in-process + Layer 2 real ROS) and historical-bug proofs."""

import importlib.util
import os
import sys

import pytest

import edra_pytest

sys.path.insert(0, str(edra_pytest.repo_root() / 'tests/platform'))
import system_random as sr

SYSTEM_RUNS = int(os.environ.get('SYSTEM_RUNS', '300'))
BATCH = 50
# Fixed CI set covering route, multi_flight, refused, cancel and major trouble classes (~65 s);
# the fifth shape (hold) is covered by the real-ROS historical checks below.
ROS_CI_SEEDS = (0, 6, 7, 25)


def _broken_core_cls(right, wrong):
    """Build a FlightCore class from flight_core.py with one historical mistake re-introduced."""
    spec = importlib.util.find_spec('px4_flight_adapter.flight_core')
    source = spec.loader.get_source(spec.name)
    assert source.count(right) == 1, f'expected 1 match for {right!r}, found {source.count(right)}'
    module = importlib.util.module_from_spec(spec)
    exec(compile(source.replace(right, wrong), spec.origin, 'exec'), module.__dict__)
    return module.FlightCore


def test_rules_table_and_generator_coverage():
    names = {row[0] for row in sr.RULES}
    required = {
        'silent_after_takeover',
        'no_arm_outside_mission',
        'ends_landed_or_handed_over',
        'honest_mission_outcome',
        'goal_within_allowed_space',
        'no_commanded_jump',
        'next_mission_works',
    }
    assert required <= names
    assert all(len(row) == 4 and all(row) for row in sr.RULES)
    plans = [sr.generate(seed) for seed in range(200)]
    assert plans[:10] == [sr.generate(seed) for seed in range(10)]
    assert {p.shape for p in plans} == set(sr.SHAPES)
    seen_kinds = {ev.kind for p in plans for ev in p.events}
    assert set(sr.KINDS) <= seen_kinds
    assert any(not p.events for p in plans)
    assert any(len(p.events) >= 2 for p in plans)


def test_shrinker_reduces_failing_event_list():
    bad_core = _broken_core_cls(
        'self.mission.origin = add(self.mission.origin, (dx, dy, dz))',
        'pass',
    )
    events = (
        sr.Event(0.8, 'battery_low'),
        sr.Event(3.0, 'jump_small', (('dx', 0.8), ('dy', 0.0), ('dyaw', 0.0), ('dz', 0.0))),
        sr.Event(5.0, 'battery_low'),
    )
    plan = sr.Plan(seed=999, shape='route', events=events)
    assert sr.run_inprocess(plan).ok
    bad = sr.run_inprocess(plan, core_cls=bad_core)
    assert not bad.ok and any('no_commanded_jump' in f for f in bad.failures)
    shrunk = sr.shrink(plan, lambda p: sr.run_inprocess(p, core_cls=bad_core))
    assert len(shrunk.events) == 1 and shrunk.events[0].kind == 'jump_small'
    report = sr.format_failure(bad, shrunk)
    assert 'seed=999' in report and 'no_commanded_jump' in report and '--events' in report


@pytest.mark.parametrize('first', range(0, SYSTEM_RUNS, BATCH))
def test_layer1_random_trouble(first):
    failed = []
    for seed in range(first, min(first + BATCH, SYSTEM_RUNS)):
        verdict = sr.run_inprocess(sr.generate(seed))
        if not verdict.ok:
            shrunk = sr.shrink(verdict.plan, sr.run_inprocess)
            failed.append(sr.format_failure(verdict, shrunk))
    assert not failed, '\n'.join(failed)


@pytest.mark.parametrize('seed', ROS_CI_SEEDS)
def test_layer2_ros_fixed_seeds(seed):
    verdict = sr.run_ros(sr.generate(seed), domain=186 + ROS_CI_SEEDS.index(seed), speed=2.5)
    assert verdict.ok, sr.format_failure(verdict)


# ---- proofs that real historical mistakes from git log are caught ----
CORE_MISTAKES = {
    # 3205865: heartbeat and setpoints keep flowing after asking PX4 to land.
    'heartbeat_after_land': (
        'braking = isinstance(state, Landing) and state.asked_at is None',
        'braking = isinstance(state, Landing)',
        sr.Plan(901, 'hold', ()),
        'silent_after_land',
    ),
    # 3205865: position jump does not shift mission origin.
    'jump_origin_not_shifted': (
        'self.mission.origin = add(self.mission.origin, (dx, dy, dz))',
        'pass',
        sr.Plan(902, 'route', (sr.Event(3.0, 'jump_small', (('dx', 0.8), ('dy', 0.0), ('dyaw', 0.0), ('dz', 0.0))),)),
        'no_commanded_jump',
    ),
    # 3205865: pilot takes over and returns to Offboard while status was dropped; adapter must still go silent.
    'takeover_offboard_return': (
        's.nav == Nav.OFFBOARD and s.mode_since == self.flight.mode_since',
        's.nav == Nav.OFFBOARD',
        sr.Plan(
            903,
            'route',
            (
                sr.Event(2.95, 'msg_missing', (('dir', 'down'), ('dur', 0.6), ('topic', 'status'))),
                sr.Event(3.0, 'pilot_takeover', (('return_offboard', True),)),
            ),
        ),
        'silent_after_takeover',
    ),
    # 3205865: allowed space check skipped so out-of-bounds GoTo is sent to PX4.
    'allowed_space_skipped': (
        'self._check_space(target)\n        x, y, z = sub(target, here)',
        'x, y, z = sub(target, here)',
        sr.Plan(904, 'refused', ()),
        'goal_within_allowed_space',
    ),
}


@pytest.mark.parametrize('name', CORE_MISTAKES)
def test_historical_core_mistakes_caught(name):
    right, wrong, plan, expected_rule = CORE_MISTAKES[name]
    assert sr.run_inprocess(plan).ok
    verdict = sr.run_inprocess(plan, core_cls=_broken_core_cls(right, wrong))
    assert not verdict.ok, f'{name} was not caught'
    assert any(f.startswith(f'{expected_rule}:') for f in verdict.failures), verdict.failures


def test_historical_silent_adapter_ignored_by_mission_caught():
    """360f616: mission program that ignores a silent flight node hangs instead of aborting."""
    plan = sr.Plan(905, 'hold', (sr.Event(3.0, 'node_freeze', (('dur', 90.0),)),))
    assert sr.run_inprocess(plan).ok
    verdict = sr.run_inprocess(plan, check_silence=False)
    assert not verdict.ok and any(f.startswith('ends_landed_or_handed_over:') for f in verdict.failures), verdict


# bcf1ae1: demo.launch.py ended everything at once when mission_runner exited in flight.
OLD_LAUNCH_BUG = """
demo._Ending.after_landing = demo._Ending.at_once
"""


def test_historical_launch_exit_mistake_caught_on_real_ros():
    """bcf1ae1: demo.launch.py ending together with mission_runner leaves the drone armed in mid-air."""
    plan = sr.Plan(906, 'hold', (sr.Event(3.5, 'mission_kill'),), launched=True)
    assert sr.run_ros(plan, domain=191, speed=2.5).ok
    broken = sr.run_ros(plan, domain=192, speed=2.5, launch_change=OLD_LAUNCH_BUG)
    assert not broken.ok and any(f.startswith('launch_waits_for_landing:') for f in broken.failures), broken.failures


# 86c1fce: startup silence checked only flight time, so at speed > 1 it armed before 5 real seconds.
OLD_QUIET_BUG = """
import inspect, textwrap
src = textwrap.dedent(inspect.getsource(flight_node.FlightCore._down))
old = 'min(self.now - state.down_since[0], self.real - state.down_since[1]) >= state.quiet_for'
new = 'self.now - state.down_since[0] >= state.quiet_for'
assert old in src
ns = dict(flight_node.FlightCore.__dict__)
exec(src.replace(old, new), flight_node.FlightCore.__init__.__globals__, ns)
flight_node.FlightCore._down = ns['_down']
"""


def test_historical_startup_quiet_time_mistake_caught_on_real_ros():
    """86c1fce: startup quiet window on flight time alone arms before 5 real seconds at speed > 1."""
    plan = sr.Plan(907, 'hold', ())
    broken = sr.run_ros(plan, domain=193, speed=2.5, node_before=OLD_QUIET_BUG)
    assert not broken.ok and any(f.startswith('no_arm_outside_mission:') for f in broken.failures), broken.failures
