import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/px4_flight_adapter'))
from px4_flight_adapter.frames import enu_to_ned, ned_to_enu, distance_enu


def test_round_trip_and_sign():
    assert enu_to_ned(2, 3, 4) == (3, 2, -4)
    assert ned_to_enu(*enu_to_ned(2, 3, 4)) == (2, 3, 4)
    assert distance_enu((0, 0, 0), (0, 3, 4)) == 5
