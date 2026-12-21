import sys

import edra_pytest

sys.path.insert(0, str(edra_pytest.repo_root() / 'src/px4_flight_adapter'))
from px4_flight_adapter.frames import distance_enu, enu_to_ned, ned_to_enu


def test_round_trip_and_sign():
    assert enu_to_ned(2, 3, 4) == (3, 2, -4)
    assert ned_to_enu(*enu_to_ned(2, 3, 4)) == (2, 3, 4)
    assert distance_enu((0, 0, 0), (0, 3, 4)) == 5
