import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/px4_flight_adapter'))
from px4_flight_adapter.goals import valid_takeoff, valid_goto, valid_land


def test_action_contract_rejects_unsafe_inputs_and_state():
    assert valid_takeoff(2, 90, False)
    assert not valid_takeoff(2, 90, True)
    assert not valid_takeoff(math.nan, 90, False)
    assert valid_goto((2, 0, 2), 0.35, 2, 90, True)
    assert not valid_goto((math.inf, 0, 2), 0.35, 2, 90, True)
    assert not valid_goto((2, 0, 2), 0.35, 2, 90, False)
    assert valid_land(90, True)
    assert not valid_land(0, True)
