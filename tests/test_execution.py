import importlib.util
import sys
from pathlib import Path

import pytest

path = Path(__file__).resolve().parents[1] / 'src/px4_flight_adapter/px4_flight_adapter/execution.py'
spec = importlib.util.spec_from_file_location('execution', path)
module = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = module
spec.loader.exec_module(module)
Context = module.ExecutionContext


def test_origin_stays_fixed_across_flight_segments():
    context = Context.begin('run-1', (12, 23, -4), (0, 0), 10)
    assert context.target_ned((2, 3, 5)) == (15, 25, -9)
    assert context.target_ned((0, 0, 2)) == (12, 23, -6)
    # A new execution at a different landing point gets its own origin.
    later = Context.begin('run-2', (15, 25, -4), (0, 0), 10)
    assert later.target_ned((0, 0, 2)) == (15, 25, -6)


def test_estimator_or_clock_reset_invalidates_context():
    context = Context.begin('run-1', (0, 0, 0), (0, 0), 10)
    assert context.update_clock(20, (0, 0))
    assert not context.update_clock(19, (0, 0))
    assert not context.update_clock(21, (1, 0))


@pytest.mark.parametrize(
    'identifier,position,clock', [('../bad', (0, 0, 0), 1), ('ok', (0, 0, float('nan')), 1), ('ok', (0, 0, 0), 0)]
)
def test_invalid_context_rejected(identifier, position, clock):
    with pytest.raises(ValueError):
        Context.begin(identifier, position, (0, 0), clock)
