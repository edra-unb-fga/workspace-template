"""Random flights with random trouble. FLIGHTS=5000 in the environment flies more; see also flight_random.py."""

import os
import sys

import pytest

import edra_pytest

sys.path.insert(0, str(edra_pytest.repo_root() / 'tests/platform'))
from flight_random import BadConnection, Flight, Judge, Restart, fly
from flight_world import DT, RADIO, Rig, ft

FLIGHTS = int(os.environ.get('FLIGHTS', '300'))
BATCH = 50


def check(seeds, kind=Flight):
    verdicts = [fly(seed, kind=kind) for seed in seeds]
    unsafe = [f'{v.seed}: {v.safety} {v.faults}' for v in verdicts if v.safety]
    late = [f'{v.seed}: {v.availability} {v.faults}' for v in verdicts if v.availability]
    assert not unsafe, '\n'.join(unsafe)
    # Counted apart: the drone is safe, but the mission did not get what it could have had.
    assert not late, 'availability only:\n' + '\n'.join(late)
    return verdicts


class Judged(Rig):
    def __init__(self):
        super().__init__()
        self.judge = Judge(self)

    def measured(self, message):
        self.judge.measured(message)

    def give(self, *inputs):
        out = super().give(*inputs)
        self.judge.see(inputs, out)
        return out


def test_the_judge_records_a_pilot_who_was_stopped_by_a_disarm_that_was_allowed():
    """The pilot arms at the same moment, so nobody could know."""
    r = Judged().to(ft.Phase.TAKING_OFF, on_ground=True, armed=False)
    r.up.waiting.clear()  # the arm command is lost
    r.run(10.0, until=lambda: r.sent(ft.Disarm))
    r.px4.arm(RADIO)
    r.px4.answers_commands = True
    r.run(DT)
    assert not r.px4.armed and r.judge.seen['a disarm stopped the drone of a pilot'] == 1
    assert not r.judge.safety


@pytest.mark.parametrize('first', range(0, FLIGHTS, BATCH))
def test_random_flights(first):
    check(range(first, min(first + BATCH, FLIGHTS)))


@pytest.mark.parametrize('first', range(0, FLIGHTS, BATCH))
def test_random_flights_over_a_bad_connection(first):
    check(range(first, min(first + BATCH, FLIGHTS)), BadConnection)


def test_repeated_messages_after_a_mission_program_restarts():
    replayed = [v.seen['old messages repeated in another mission'] for v in check(range(BATCH), Restart)]
    assert sum(replayed) > BATCH / 2
