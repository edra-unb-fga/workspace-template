"""A few generated flights for each kind of trouble. The whole table is `python3 tests/platform/target_flights.py`."""

import sys

import pytest

import edra_pytest

sys.path.insert(0, str(edra_pytest.repo_root() / 'src/target_map'))
sys.path.insert(0, str(edra_pytest.repo_root() / 'tests/platform'))
from target_flights import ROWS, fly


@pytest.mark.parametrize(
    'row', ['calm', 'drift 1.0 m before the visits', 'jump in the search', 'jump just before a descent']
)
def test_every_pad_is_landed_on_exactly_once(row):
    for seed in range(5):
        assert fly(seed, **ROWS[row][0]).right, (row, seed)


@pytest.mark.parametrize(
    'row',
    [
        'false: 3 images in 10, anywhere',
        'false: 4 a minute, each stays up to 4 s',
        'false: 2 things that look like a pad',
        '5 images a second, with gaps of 1 s',
        'some together',
        'drift without a bound, 1.0 m in 100 s',
    ],
)
def test_trouble_costs_pads_more_than_it_adds_wrong_landings(row):
    results = [fly(seed, **ROWS[row][0]) for seed in range(10)]
    assert sum(r.right for r in results) >= 7, row
    assert not any(r.twice for r in results)
    assert sum(r.beside + r.unseen for r in results) <= 2


def test_nobody_lands_without_a_camera():
    assert not any(fly(seed, dark=True).landings for seed in range(5))
