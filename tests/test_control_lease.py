import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/px4_flight_adapter'))
from px4_flight_adapter.control_lease import (
    LANDED_MAX_AGE_S,
    action_live,
    handoff_live,
    landed_fresh,
    offboard_stream_ready,
    telemetry_fresh,
)


def test_stalled_mission_cannot_hold_setpoint_forever():
    assert action_live(10, 1, 90, 9.9, 9.9)
    assert not action_live(100, 1, 90, 99.9, 99.9)
    assert not action_live(10, 1, 90, 1, 9.9)
    assert handoff_live(4.9, 5, 4.8, 4.8)
    assert not handoff_live(5.0, 5, 4.9, 4.9)


def test_slow_status_does_not_mask_stale_position():
    assert telemetry_fresh(10, 6, 9.9)
    assert not telemetry_fresh(10, 1, 9.9)
    assert not telemetry_fresh(10, 9.9, 7)


def test_offboard_proof_uses_px4_simulation_time():
    assert not offboard_stream_ready(0, 2_000_000)
    assert not offboard_stream_ready(5_000_000, 6_199_999)
    assert offboard_stream_ready(5_000_000, 6_200_000)


def test_landed_fresh_matches_slow_sim_status_budget():
    assert not landed_fresh(10.0, 0.0)
    assert landed_fresh(10.0, 6.0)
    assert not landed_fresh(10.0, 10.0 - LANDED_MAX_AGE_S)
    assert not landed_fresh(10.0, 1.0)


def test_source_epoch_skew_and_strict_disarm_boundary():
    from px4_flight_adapter.control_lease import coherent_disarm, source_fresh

    assert source_fresh(10_250_000, 10_000_000)
    assert not source_fresh(10_250_001, 10_000_000)
    assert not source_fresh(7_499_999, 10_000_000)
    assert not source_fresh(0, 0)
    assert not coherent_disarm(10, 12, 10)
    assert not coherent_disarm(12, 10, 10)
    assert not coherent_disarm(11, 1_500_012, 10)
    assert coherent_disarm(11, 1_500_011, 10)
