import importlib.util
from pathlib import Path

import pytest

pytestmark = pytest.mark.sim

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


def _load_benchmark(tmp_path, monkeypatch):
    import json
    import sys

    bench_spec = importlib.util.spec_from_file_location('benchmark', Path(__file__).resolve().parents[1] / 'tools/benchmark.py')
    benchmark = importlib.util.module_from_spec(bench_spec)
    bench_spec.loader.exec_module(benchmark)
    monkeypatch.setattr(benchmark, 'ROOT', tmp_path)
    (tmp_path / 'artifacts').mkdir(parents=True, exist_ok=True)
    runtime_dir = tmp_path / '.runtime'
    runtime_dir.mkdir(parents=True, exist_ok=True)
    (runtime_dir / 'launch.json').write_text(json.dumps({'image': 'reference-starter:local', 'overlays': []}))
    return benchmark, runtime_dir, sys


def test_benchmark_skips_teardown_when_startup_fails(tmp_path, monkeypatch):
    import subprocess

    benchmark, _, sys = _load_benchmark(tmp_path, monkeypatch)
    out_dir = tmp_path / 'artifacts' / 'test_benchmark_startup_fail'
    calls = []

    def fake_run(cmd, **_kwargs):
        calls.append(cmd)
        if len(cmd) >= 2 and Path(cmd[0]).name == 'demo' and cmd[1] == 'up':
            raise subprocess.CalledProcessError(2, cmd)
        return subprocess.CompletedProcess(cmd, 0)

    monkeypatch.setattr(subprocess, 'run', fake_run)
    monkeypatch.setattr(sys, 'argv', ['benchmark.py', '--headless', '--repeats', '1', '--output', str(out_dir)])
    try:
        benchmark.main()
    except subprocess.CalledProcessError:
        pass
    else:
        raise AssertionError('expected CalledProcessError when startup fails')
    assert not any(c[:2] == ['docker', 'logs'] or c[:2] == ['docker', 'stop'] or c[:2] == ['docker', 'rm'] for c in calls)
    assert not any(len(c) >= 2 and Path(c[0]).name == 'demo' and c[1] == 'down' for c in calls)


def test_benchmark_refuses_teardown_when_container_identity_missing(tmp_path, monkeypatch, capsys):
    import subprocess

    benchmark, runtime_dir, sys = _load_benchmark(tmp_path, monkeypatch)
    out_dir = tmp_path / 'artifacts' / 'test_benchmark_missing_id'
    calls = []

    def fake_run(cmd, **_kwargs):
        calls.append(cmd)
        return subprocess.CompletedProcess(cmd, 0)

    # Subcase A: compose ps returns empty container ID after demo('up') succeeds.
    monkeypatch.setattr(subprocess, 'run', fake_run)
    monkeypatch.setattr(subprocess, 'check_output', lambda _cmd, **_kw: '\n')
    monkeypatch.setattr(sys, 'argv', ['benchmark.py', '--headless', '--repeats', '1', '--output', str(out_dir)])
    try:
        benchmark.main()
    except RuntimeError as exc:
        assert 'did not start a reference container' in str(exc)
    else:
        raise AssertionError('expected RuntimeError for missing container ID')
    assert not any(c[:2] in (['docker', 'logs'], ['docker', 'stop'], ['docker', 'rm']) for c in calls)
    assert not any(len(c) >= 2 and Path(c[0]).name == 'demo' and c[1] == 'down' for c in calls)
    assert 'refusing teardown' in capsys.readouterr().err

    # Subcase B: .runtime/launch.json missing after demo('up') succeeds.
    calls.clear()
    (runtime_dir / 'launch.json').unlink()
    try:
        benchmark.main()
    except FileNotFoundError:
        pass
    else:
        raise AssertionError('expected FileNotFoundError when launch.json missing')
    assert not any(c[:2] in (['docker', 'logs'], ['docker', 'stop'], ['docker', 'rm']) for c in calls)
    assert not any(len(c) >= 2 and Path(c[0]).name == 'demo' and c[1] == 'down' for c in calls)
    assert 'refusing teardown' in capsys.readouterr().err


def test_benchmark_binds_cancel_and_cleanup_to_immutable_container_id(tmp_path, monkeypatch, capsys):
    import json
    import subprocess
    from unittest.mock import Mock

    benchmark, _, sys = _load_benchmark(tmp_path, monkeypatch)
    out_dir = tmp_path / 'artifacts' / 'test_benchmark_owned'
    calls = []
    captured_trial_ids = []

    def fake_run_owned(cmd, **kwargs):
        calls.append(cmd)
        if len(cmd) >= 2 and Path(cmd[0]).name == 'demo' and cmd[1] == 'up':
            captured_trial_ids.append((kwargs.get('env') or {}).get('REFERENCE_TRIAL_ID', ''))
        if 'benchmark_sample.py' in ' '.join(map(str, cmd)):
            raise subprocess.CalledProcessError(1, cmd)
        return subprocess.CompletedProcess(cmd, 0)

    def fake_check_output(cmd, **_kw):
        if cmd[:2] == ['docker', 'inspect']:
            return json.dumps([{'Image': 'sha256:test', 'Config': {'Labels': {'reference.trial_id': captured_trial_ids[-1]}}}])
        return 'cid-owned\n'

    monkeypatch.setattr(subprocess, 'run', fake_run_owned)
    monkeypatch.setattr(subprocess, 'check_output', fake_check_output)
    monkeypatch.setattr(subprocess, 'Popen', lambda cmd, **_kw: (calls.append(cmd), Mock(poll=lambda: None, wait=lambda timeout=None: 1))[1])
    monkeypatch.setattr(sys, 'argv', ['benchmark.py', '--headless', '--repeats', '1', '--output', str(out_dir)])
    try:
        benchmark.main()
    except subprocess.CalledProcessError:
        pass
    else:
        raise AssertionError('expected CalledProcessError from sample failure')

    assert len(captured_trial_ids) == 1 and len(captured_trial_ids[0]) == 32
    assert ['docker', 'exec', 'cid-owned', 'bash', '/opt/reference/tools/inside.sh', 'python3', '/opt/reference/tools/run_mission.py', '--cancel'] in calls
    assert ['docker', 'logs', 'cid-owned'] in calls
    assert ['docker', 'stop', '-t', '10', 'cid-owned'] in calls
    assert ['docker', 'rm', '-f', 'cid-owned'] in calls
    assert not any(len(c) >= 2 and Path(c[0]).name == 'demo' and c[1] == 'down' for c in calls)
    assert 'refusing teardown' not in capsys.readouterr().err


def test_benchmark_refuses_replacement_during_cleanup_and_before_normal_cancel(tmp_path, monkeypatch, capsys):
    import json
    import subprocess
    from unittest.mock import Mock

    benchmark, _, sys = _load_benchmark(tmp_path, monkeypatch)

    # Case A: Replacement container started DURING the finally cancel wait.
    out_a = tmp_path / 'artifacts' / 'test_benchmark_replace_cleanup'
    calls = []
    trial_ids = []

    def fake_run_fail_sample(cmd, **kwargs):
        calls.append(cmd)
        if len(cmd) >= 2 and Path(cmd[0]).name == 'demo' and cmd[1] == 'up':
            trial_ids.append((kwargs.get('env') or {}).get('REFERENCE_TRIAL_ID', ''))
        if 'benchmark_sample.py' in ' '.join(map(str, cmd)):
            raise subprocess.CalledProcessError(1, cmd)
        return subprocess.CompletedProcess(cmd, 0)

    # 1st ps -q -> initial capture; 2nd ps -q -> pre-cancel check; 3rd ps -a -q -> replacement detected!
    ps_ids = iter(['cid-owned\n', 'cid-owned\n', 'cid-foreign\n'])

    def fake_check_output_a(cmd, **_kw):
        if cmd[:2] == ['docker', 'inspect']:
            return json.dumps([{'Image': 'sha256:test', 'Config': {'Labels': {'reference.trial_id': trial_ids[-1]}}}])
        return next(ps_ids)

    monkeypatch.setattr(subprocess, 'run', fake_run_fail_sample)
    monkeypatch.setattr(subprocess, 'check_output', fake_check_output_a)
    monkeypatch.setattr(subprocess, 'Popen', lambda *_a, **_kw: Mock(poll=lambda: None, wait=lambda timeout=None: 1))
    monkeypatch.setattr(sys, 'argv', ['benchmark.py', '--headless', '--repeats', '1', '--output', str(out_a)])
    try:
        benchmark.main()
    except subprocess.CalledProcessError:
        pass
    assert not any(c[:2] in (['docker', 'logs'], ['docker', 'stop'], ['docker', 'rm']) for c in calls)
    assert not any(len(c) >= 2 and Path(c[0]).name == 'demo' and c[1] == 'down' for c in calls)
    assert 'refusing teardown' in capsys.readouterr().err

    # Case B: Replacement detected before normal-path cancellation raises without cancelling foreign container.
    out_b = tmp_path / 'artifacts' / 'test_benchmark_replace_normal'
    calls.clear()
    trial_ids.clear()
    ps_ids_b = iter(['cid-owned\n', 'cid-foreign\n', 'cid-foreign\n', 'cid-foreign\n'])

    def fake_run_b(cmd, **kwargs):
        calls.append(cmd)
        if len(cmd) >= 2 and Path(cmd[0]).name == 'demo' and cmd[1] == 'up':
            trial_ids.append((kwargs.get('env') or {}).get('REFERENCE_TRIAL_ID', ''))
        return subprocess.CompletedProcess(cmd, 0)

    def fake_check_output_b(cmd, **_kw):
        if cmd[:2] == ['docker', 'inspect']:
            return json.dumps([{'Image': 'sha256:test', 'Config': {'Labels': {'reference.trial_id': trial_ids[-1]}}}])
        return next(ps_ids_b)

    monkeypatch.setattr(subprocess, 'run', fake_run_b)
    monkeypatch.setattr(subprocess, 'check_output', fake_check_output_b)
    monkeypatch.setattr(subprocess, 'Popen', lambda *_a, **_kw: Mock(poll=lambda: None, terminate=Mock()))
    monkeypatch.setattr(sys, 'argv', ['benchmark.py', '--headless', '--repeats', '1', '--output', str(out_b)])
    try:
        benchmark.main()
    except RuntimeError as exc:
        assert 'reference container changed outside benchmark' in str(exc)
    else:
        raise AssertionError('expected RuntimeError when container replaced before normal cancel')
    assert not any('--cancel' in c for c in calls)
    assert not any(c[:2] in (['docker', 'logs'], ['docker', 'stop'], ['docker', 'rm']) for c in calls)
    assert not any(len(c) >= 2 and Path(c[0]).name == 'demo' and c[1] == 'down' for c in calls)
    assert 'refusing teardown' in capsys.readouterr().err


def test_benchmark_rejects_foreign_container_replaced_before_first_lookup(tmp_path, monkeypatch, capsys):
    import json
    import subprocess

    benchmark, _, sys = _load_benchmark(tmp_path, monkeypatch)
    out_dir = tmp_path / 'artifacts' / 'test_benchmark_replace_before_lookup'
    calls = []
    popen_calls = []

    def fake_run(cmd, **_kwargs):
        calls.append(cmd)
        return subprocess.CompletedProcess(cmd, 0)

    def fake_check_output(cmd, **_kw):
        if cmd[:2] == ['docker', 'inspect']:
            return json.dumps([{'Image': 'sha256:other', 'Config': {'Labels': {'reference.trial_id': ''}}}])
        return 'cid-foreign-b\n'

    monkeypatch.setattr(subprocess, 'run', fake_run)
    monkeypatch.setattr(subprocess, 'check_output', fake_check_output)
    monkeypatch.setattr(subprocess, 'Popen', lambda cmd, **_kw: popen_calls.append(cmd))
    monkeypatch.setattr(sys, 'argv', ['benchmark.py', '--headless', '--repeats', '1', '--output', str(out_dir)])
    try:
        benchmark.main()
    except RuntimeError as exc:
        assert 'reference container changed outside benchmark' in str(exc)
    else:
        raise AssertionError('expected RuntimeError when foreign container present at first lookup')
    assert not popen_calls
    assert not any('--cancel' in c for c in calls)
    assert not any(c[:2] in (['docker', 'logs'], ['docker', 'stop'], ['docker', 'rm']) for c in calls)
    assert not any(len(c) >= 2 and Path(c[0]).name == 'demo' and c[1] == 'down' for c in calls)
    assert 'refusing teardown' in capsys.readouterr().err
