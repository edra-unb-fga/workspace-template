import importlib.util
from pathlib import Path

spec = importlib.util.spec_from_file_location('benchmark_sample', Path(__file__).resolve().parents[1]/'tools/benchmark_sample.py')
sample = importlib.util.module_from_spec(spec)
spec.loader.exec_module(sample)


def test_distribution_uses_interpolated_quantiles_and_ignores_nonfinite():
    result = sample.distribution([3, 1, 2, float('nan')])
    assert result['count'] == 3
    assert result['p10'] == 1.2
    assert result['median'] == 2
    assert result['max'] == 3
    assert sample.distribution([])['median'] is None
