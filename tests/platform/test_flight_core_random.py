"""Random flights with random trouble. FLIGHTS=5000 in the environment flies more; see also flight_random.py."""

import os
import sys

import pytest

import edra_pytest

sys.path.insert(0, str(edra_pytest.repo_root() / 'tests/platform'))
from flight_random import fly

FLIGHTS = int(os.environ.get('FLIGHTS', '300'))
BATCH = 50


def check(seeds):
    verdicts = [fly(seed) for seed in seeds]
    unsafe = [f'{v.seed}: {v.safety} {v.faults}' for v in verdicts if v.safety]
    late = [f'{v.seed}: {v.availability} {v.faults}' for v in verdicts if v.availability]
    assert not unsafe, '\n'.join(unsafe)
    # Counted apart: the drone is safe, but the mission did not get what it could have had.
    assert not late, 'availability only:\n' + '\n'.join(late)


@pytest.mark.parametrize('first', range(0, FLIGHTS, BATCH))
def test_random_flights(first):
    check(range(first, min(first + BATCH, FLIGHTS)))
