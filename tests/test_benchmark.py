import importlib.util
from pathlib import Path

spec = importlib.util.spec_from_file_location('benchmark_sample', Path(__file__).resolve().parents[1]/'tools/benchmark_sample.py')
sample = importlib.util.module_from_spec(spec)
spec.loader.exec_module(sample)


def test_hover_readiness_uses_ground_relative_height_not_zero_local_origin():
    import time
    from types import SimpleNamespace
    state = SimpleNamespace(armed=True, landed=False, fault=False, recovering=False,
                            position_enu_m=SimpleNamespace(z=1.25))
    node = SimpleNamespace(flight=state, flight_at=time.monotonic(), ground_z=-.75)
    assert sample.Sample.hovering(node)
    node.ground_z = 0.
    assert not sample.Sample.hovering(node)


def test_distribution_uses_interpolated_quantiles_and_ignores_nonfinite():
    result = sample.distribution([3, 1, 2, float('nan')])
    assert result['count'] == 3
    assert result['p10'] == 1.2
    assert result['median'] == 2
    assert result['max'] == 3
    assert sample.distribution([])['median'] is None
