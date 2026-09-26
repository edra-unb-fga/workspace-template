import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/edra_px4'))
from edra_px4.control_lease import action_live, handoff_live


def test_stalled_mission_cannot_hold_setpoint_forever():
    assert action_live(10, 1, 90, 9.9, 9.9)
    assert not action_live(100, 1, 90, 99.9, 99.9)
    assert not action_live(10, 1, 90, 5, 9.9)
    assert handoff_live(4.9, 5, 4.8, 4.8)
    assert not handoff_live(5.0, 5, 4.9, 4.9)
