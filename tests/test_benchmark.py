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


def test_benchmark_skips_teardown_when_startup_fails(monkeypatch):
    import json
    import shutil
    import subprocess
    import sys

    bench_spec = importlib.util.spec_from_file_location('benchmark', Path(__file__).resolve().parents[1] / 'tools/benchmark.py')
    benchmark = importlib.util.module_from_spec(bench_spec)
    bench_spec.loader.exec_module(benchmark)

    out_dir = benchmark.ROOT / 'artifacts' / 'test_benchmark_startup_fail'
    out_dir.mkdir(parents=True, exist_ok=True)
    calls = []

    def fake_run(cmd, **_kwargs):
        calls.append(cmd)
        if len(cmd) >= 2 and Path(cmd[0]).name == 'demo' and cmd[1] == 'up':
            raise subprocess.CalledProcessError(2, cmd)
        return subprocess.CompletedProcess(cmd, 0)

    monkeypatch.setattr(subprocess, 'run', fake_run)
    monkeypatch.setattr(sys, 'argv', ['benchmark.py', '--headless', '--repeats', '1', '--output', str(out_dir)])
    try:
        try:
            benchmark.main()
        except subprocess.CalledProcessError:
            pass
        else:
            raise AssertionError('expected CalledProcessError when startup fails')
        assert not any(len(c) >= 2 and Path(c[0]).name == 'demo' and c[1] == 'down' for c in calls)
        assert not any('logs' in c for c in calls)
    finally:
        shutil.rmtree(out_dir, ignore_errors=True)


def test_benchmark_tears_down_owned_trial_and_refuses_foreign_container(monkeypatch, capsys):
    import json
    import shutil
    import subprocess
    import sys
    from unittest.mock import Mock

    bench_spec = importlib.util.spec_from_file_location('benchmark', Path(__file__).resolve().parents[1] / 'tools/benchmark.py')
    benchmark = importlib.util.module_from_spec(bench_spec)
    bench_spec.loader.exec_module(benchmark)

    runtime_dir = benchmark.ROOT / '.runtime'
    runtime_dir.mkdir(exist_ok=True)
    launch_file = runtime_dir / 'launch.json'
    orig_launch = launch_file.read_text() if launch_file.exists() else None
    out_dir = benchmark.ROOT / 'artifacts' / 'test_benchmark_ownership'
    out_dir.mkdir(parents=True, exist_ok=True)

    try:
        launch_file.write_text(json.dumps({'image': 'reference-starter:local', 'overlays': []}))

        # Subcase A: Owned trial tears down on failure.
        calls = []

        def fake_run_owned(cmd, **_kwargs):
            calls.append(cmd)
            if 'benchmark_sample.py' in ' '.join(map(str, cmd)):
                raise subprocess.CalledProcessError(1, cmd)
            return subprocess.CompletedProcess(cmd, 0)

        def fake_check_output(cmd, **_kw):
            if len(cmd) >= 2 and cmd[0] == 'docker' and cmd[1] == 'inspect':
                return '[{"Image": "sha256:test"}]'
            return 'cid-owned\n'

        monkeypatch.setattr(subprocess, 'run', fake_run_owned)
        monkeypatch.setattr(subprocess, 'check_output', fake_check_output)
        monkeypatch.setattr(subprocess, 'Popen', lambda *_args, **_kw: Mock(poll=lambda: None, wait=lambda timeout=None: 1))
        monkeypatch.setattr(sys, 'argv', ['benchmark.py', '--headless', '--repeats', '1', '--output', str(out_dir)])
        try:
            benchmark.main()
        except subprocess.CalledProcessError:
            pass
        assert any(len(c) >= 2 and Path(c[0]).name == 'demo' and c[1] == 'down' for c in calls)

        # Subcase B: Container replaced externally -> refuse demo('down').
        calls.clear()
        ps_ids = iter(['cid-owned\n', 'cid-foreign\n'])

        def fake_check_output_changed(cmd, **_kw):
            if len(cmd) >= 2 and cmd[0] == 'docker' and cmd[1] == 'inspect':
                return '[{"Image": "sha256:test"}]'
            return next(ps_ids)

        monkeypatch.setattr(subprocess, 'check_output', fake_check_output_changed)
        try:
            benchmark.main()
        except subprocess.CalledProcessError:
            pass
        assert not any(len(c) >= 2 and Path(c[0]).name == 'demo' and c[1] == 'down' for c in calls)
        assert 'refusing teardown' in capsys.readouterr().err
    finally:
        if orig_launch is None:
            launch_file.unlink(missing_ok=True)
        else:
            launch_file.write_text(orig_launch)
        shutil.rmtree(out_dir, ignore_errors=True)
