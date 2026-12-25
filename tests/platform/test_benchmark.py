import contextlib
import importlib.util
import json
import subprocess
import threading
import time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

import edra_pytest

pytestmark = pytest.mark.sim


def _load_sample():
    path = edra_pytest.repo_root() / 'tools/benchmark_sample.py'
    spec = importlib.util.spec_from_file_location('benchmark_sample', path)
    sample = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(sample)
    return sample


def _load_sim_sample():
    path = edra_pytest.repo_root() / 'tools/benchmark_sim_sample.py'
    spec = importlib.util.spec_from_file_location('benchmark_sim_sample', path)
    sim_sample = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(sim_sample)
    return sim_sample


def _state(**changes):
    """/flight/state on the ground and ready. The sim image has no flight messages, so the constants are here."""
    names = {'PHASE_IDLE': 0, 'PHASE_HOLDING': 5, 'CONTROL_NOBODY': 0, 'CONTROL_ADAPTER': 1, 'CONTROL_PX4': 3}
    names |= {'GROUND_UNKNOWN': 0, 'GROUND_SAFE': 1, 'GROUND_CAN_BE_PREPARED': 2}
    return SimpleNamespace(
        **names | {'phase': 0, 'ground': 2, 'control': 0, 'armed': False, 'mission_ending': False} | changes
    )


IN_THE_AIR = {'phase': 5, 'ground': 0, 'control': 1, 'armed': True}


def _height(z):
    return SimpleNamespace(pose=SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(z=z))))


def test_hover_readiness_uses_ground_relative_height_not_zero_local_origin():
    node = _load_sample().Sample(0.25)
    node.state(_state())
    node.height(_height(-0.75))
    assert not node.hovering()
    node.state(_state(**IN_THE_AIR))
    node.height(_height(1.25))
    assert node.ground_z == -0.75 and node.hovering()
    for change in ({'control': 3}, {'mission_ending': True}, {'armed': False}, {'ground': 1}):
        node.flight = _state(**IN_THE_AIR | change)
        assert not node.hovering()
    node.state(_state(**IN_THE_AIR))
    for z in (0.7, 1.8, float('nan')):
        node.height(_height(z))
        assert not node.hovering()
    node.height(_height(1.25))
    node.z_at -= 3
    assert not node.hovering()


def test_distribution_uses_interpolated_quantiles_and_ignores_nonfinite():
    sample = _load_sample()
    result = sample.distribution([3, 1, 2, float('nan')])
    assert result['count'] == 3
    assert result['p10'] == 1.2
    assert result['median'] == 2
    assert result['max'] == 3
    assert sample.distribution([])['median'] is None


def _load_benchmark(tmp_path, monkeypatch):
    import sys

    tools = edra_pytest.repo_root() / 'tools'
    bench_spec = importlib.util.spec_from_file_location('benchmark', tools / 'benchmark.py')
    benchmark = importlib.util.module_from_spec(bench_spec)
    bench_spec.loader.exec_module(benchmark)
    monkeypatch.setattr(benchmark, 'ROOT', tmp_path)
    (tmp_path / 'artifacts').mkdir(parents=True, exist_ok=True)
    runtime_dir = tmp_path / '.runtime'
    runtime_dir.mkdir(parents=True, exist_ok=True)
    (runtime_dir / 'launch.json').write_text(
        json.dumps(
            {
                'project_name': benchmark._checkout_project_name(),
                'core_image': 'reference-core:local',
                'sim_image': 'reference-sim:local',
                'overlays': [],
            }
        )
    )
    return benchmark, runtime_dir, sys


def _mock_processes(monkeypatch, calls, sample_rc=0, sim_sample_rc=0):
    state = {'mission_launched': False}

    def popen(cmd, stdout, **kwargs):
        calls.append(cmd)
        trial = Path(stdout.name).parent
        core_ready = trial / 'sampler-ready.json'
        sim_ready = trial / 'sim-sampler-ready.json'
        window = trial / 'measuring-window.json'
        proc = Mock()
        proc.returncode = None
        is_sim_sampler = len(cmd) > 6 and cmd[6].endswith('/benchmark_sim_sample.py')
        is_core_sampler = len(cmd) > 6 and cmd[6].endswith('/benchmark_sample.py')
        if is_sim_sampler:
            assert cmd[cmd.index('--ready-file') + 1].endswith('/trial-1/sim-sampler-ready.json')
            assert cmd[cmd.index('--window-file') + 1].endswith('/trial-1/measuring-window.json')
            assert cmd[cmd.index('--output') + 1].endswith('/trial-1/sim-sample.json')
        elif is_core_sampler:
            assert cmd[cmd.index('--ready-file') + 1].endswith('/trial-1/sampler-ready.json')
            assert cmd[cmd.index('--window-file') + 1].endswith('/trial-1/measuring-window.json')
            assert cmd[cmd.index('--output') + 1].endswith('/trial-1/sample.json')
        else:
            assert cmd[6].endswith('/run_mission.py')
            assert sim_ready.is_file() and core_ready.is_file(), 'mission launched before both samplers ready'
            state['mission_launched'] = True
            stdout.write('mission status=5: canceled, landed and disarmed confirmed\n')
            stdout.flush()

        def poll():
            if is_sim_sampler and not sim_ready.exists():
                sim_ready.write_text('{"ready_wall_epoch_s": 1, "world": "benchmark_yard", "gazebo_topic": "/cam"}')
            if is_core_sampler and not core_ready.exists():
                core_ready.write_text('{"ground_z_m": 0.5, "ready_wall_epoch_s": 1}')
            if state['mission_launched']:
                if sample_rc != 0:
                    if is_core_sampler and proc.returncode is None:
                        proc.returncode = sample_rc
                elif sim_sample_rc != 0:
                    if is_sim_sampler and proc.returncode is None:
                        proc.returncode = sim_sample_rc
                else:
                    if not window.exists():
                        window.write_text('{"state": "done"}')
                    if proc.returncode is None:
                        proc.returncode = 0
            return proc.returncode

        def wait(timeout):
            if is_sim_sampler:
                proc.returncode = sim_sample_rc
            elif is_core_sampler:
                proc.returncode = sample_rc
            else:
                proc.returncode = 1
            return proc.returncode

        proc.poll.side_effect = poll
        proc.wait.side_effect = wait
        return proc

    monkeypatch.setattr(subprocess, 'Popen', popen)


def _owned_labels(benchmark, trial_id, svc):
    return {
        'reference.trial_id': trial_id,
        'reference.stack': benchmark.STACK_LABEL,
        'com.docker.compose.project': benchmark._checkout_project_name(),
        'com.docker.compose.service': svc,
    }


def test_benchmark_skips_teardown_when_startup_fails(tmp_path, monkeypatch):
    benchmark, _, sys = _load_benchmark(tmp_path, monkeypatch)
    out_dir = tmp_path / 'artifacts' / 'test_benchmark_startup_fail'
    calls = []

    def fake_run(cmd, **_kwargs):
        calls.append(cmd)
        if len(cmd) >= 2 and Path(cmd[0]).name == 'demo' and cmd[1] == 'up':
            raise subprocess.CalledProcessError(2, cmd)
        return subprocess.CompletedProcess(cmd, 0)

    monkeypatch.setattr(subprocess, 'run', fake_run)
    monkeypatch.setattr(subprocess, 'check_output', lambda _cmd, **_kw: '')
    monkeypatch.setattr(sys, 'argv', ['benchmark.py', '--headless', '--repeats', '1', '--output', str(out_dir)])
    try:
        benchmark.main()
    except subprocess.CalledProcessError:
        pass
    else:
        raise AssertionError('expected CalledProcessError when startup fails')
    assert not any(
        c[:2] == ['docker', 'logs'] or c[:2] == ['docker', 'stop'] or c[:2] == ['docker', 'rm'] for c in calls
    )
    assert not any(len(c) >= 2 and Path(c[0]).name == 'demo' and c[1] == 'down' for c in calls)


def test_benchmark_refuses_teardown_when_container_identity_missing(tmp_path, monkeypatch, capsys):
    benchmark, runtime_dir, sys = _load_benchmark(tmp_path, monkeypatch)
    out_dir = tmp_path / 'artifacts' / 'test_benchmark_missing_id'
    calls = []

    def fake_run(cmd, **_kwargs):
        calls.append(cmd)
        return subprocess.CompletedProcess(cmd, 0)

    # Subcase A: compose ps returns empty container ID for core and docker ps finds no owned container.
    ps_iter = iter(['cid-sim\n', '\n', ''])
    monkeypatch.setattr(subprocess, 'run', fake_run)
    monkeypatch.setattr(subprocess, 'check_output', lambda _cmd, **_kw: next(ps_iter))
    monkeypatch.setattr(sys, 'argv', ['benchmark.py', '--headless', '--repeats', '1', '--output', str(out_dir)])
    try:
        benchmark.main()
    except RuntimeError as exc:
        assert 'did not start both core and sim containers' in str(exc)
    else:
        raise AssertionError('expected RuntimeError for missing container ID')
    assert not any(c[:2] in (['docker', 'logs'], ['docker', 'stop'], ['docker', 'rm']) for c in calls)
    assert not any(len(c) >= 2 and Path(c[0]).name == 'demo' and c[1] == 'down' for c in calls)
    assert 'refusing teardown' in capsys.readouterr().err

    # Subcase B: .runtime/launch.json missing after demo('up') succeeds, and no owned containers found.
    monkeypatch.setattr(sys, 'argv', [*sys.argv[:-1], str(out_dir.with_name('missing_launch'))])
    calls.clear()
    (runtime_dir / 'launch.json').unlink()
    monkeypatch.setattr(subprocess, 'check_output', lambda _cmd, **_kw: '')
    try:
        benchmark.main()
    except FileNotFoundError:
        pass
    else:
        raise AssertionError('expected FileNotFoundError when launch.json missing')
    assert not any(c[:2] in (['docker', 'logs'], ['docker', 'stop'], ['docker', 'rm']) for c in calls)
    assert not any(len(c) >= 2 and Path(c[0]).name == 'demo' and c[1] == 'down' for c in calls)
    assert 'refusing teardown' in capsys.readouterr().err


def test_benchmark_cleans_verified_partial_startup_and_refuses_foreign(tmp_path, monkeypatch, capsys):
    benchmark, _, sys = _load_benchmark(tmp_path, monkeypatch)
    out_dir = tmp_path / 'artifacts' / 'test_benchmark_partial_startup'
    calls = []
    trial_ids = []

    def fake_run(cmd, **kwargs):
        calls.append(cmd)
        if len(cmd) >= 2 and Path(cmd[0]).name == 'demo' and cmd[1] == 'up':
            trial_ids.append((kwargs.get('env') or {}).get('REFERENCE_TRIAL_ID', ''))
            raise subprocess.CalledProcessError(1, cmd)
        return subprocess.CompletedProcess(cmd, 0)

    def fake_check_output(cmd, **_kw):
        if cmd[:2] == ['docker', 'ps']:
            return 'cid-sim\ncid-foreign-core\n'
        if cmd[:2] == ['docker', 'inspect']:
            if cmd[2] == 'cid-sim':
                return json.dumps(
                    [{'Image': 'sha256:sim', 'Config': {'Labels': _owned_labels(benchmark, trial_ids[-1], 'sim')}}]
                )
            return json.dumps(
                [
                    {
                        'Image': 'sha256:other',
                        'Config': {
                            'Labels': {
                                'reference.trial_id': trial_ids[-1],
                                'reference.stack': benchmark.STACK_LABEL,
                                'com.docker.compose.project': 'other-project',
                                'com.docker.compose.service': 'core',
                            }
                        },
                    }
                ]
            )
        return ''

    monkeypatch.setattr(subprocess, 'run', fake_run)
    monkeypatch.setattr(subprocess, 'check_output', fake_check_output)
    monkeypatch.setattr(sys, 'argv', ['benchmark.py', '--headless', '--repeats', '1', '--output', str(out_dir)])
    with pytest.raises(subprocess.CalledProcessError):
        benchmark.main()

    assert ['docker', 'logs', 'cid-sim'] in calls
    assert ['docker', 'stop', '-t', '10', 'cid-sim'] in calls
    assert ['docker', 'rm', '-f', 'cid-sim'] in calls
    assert not any('cid-foreign-core' in c for c in calls)
    assert 'partial startup: cleaned verified trial container(s)' in capsys.readouterr().err


@pytest.mark.parametrize(
    'overlays, script_root',
    [
        ([], '/opt/reference'),
        (['compose.dev.yaml'], '/opt/reference'),
        (['compose.dev.yaml', 'compose.platform-dev.yaml'], '/workspace'),
    ],
)
def test_benchmark_binds_cancel_and_cleanup_to_immutable_container_id(
    tmp_path, monkeypatch, capsys, overlays, script_root
):
    benchmark, runtime, sys = _load_benchmark(tmp_path, monkeypatch)
    launch = runtime / 'launch.json'
    launch.write_text(json.dumps(json.loads(launch.read_text()) | {'overlays': overlays}))
    out_dir = tmp_path / 'artifacts' / 'test_benchmark_owned'
    calls = []
    captured_trial_ids = []

    def fake_run_owned(cmd, **kwargs):
        calls.append(cmd)
        if len(cmd) >= 2 and Path(cmd[0]).name == 'demo' and cmd[1] == 'up':
            captured_trial_ids.append((kwargs.get('env') or {}).get('REFERENCE_TRIAL_ID', ''))
        return subprocess.CompletedProcess(cmd, 0)

    def fake_check_output(cmd, **_kw):
        if cmd[:2] == ['docker', 'inspect']:
            svc = 'sim' if cmd[2] == 'cid-sim' else 'core'
            img = f'sha256:{svc}'
            return json.dumps(
                [{'Image': img, 'Config': {'Labels': _owned_labels(benchmark, captured_trial_ids[-1], svc)}}]
            )
        svc = cmd[-1]
        return f'cid-{svc}\n'

    monkeypatch.setattr(subprocess, 'run', fake_run_owned)
    monkeypatch.setattr(subprocess, 'check_output', fake_check_output)
    _mock_processes(monkeypatch, calls, sample_rc=1)
    monkeypatch.setattr(sys, 'argv', ['benchmark.py', '--headless', '--repeats', '1', '--output', str(out_dir)])
    try:
        benchmark.main()
    except subprocess.CalledProcessError:
        pass
    else:
        raise AssertionError('expected CalledProcessError from sample failure')

    assert len(captured_trial_ids) == 1 and len(captured_trial_ids[0]) == 32
    assert [
        'docker',
        'exec',
        'cid-core',
        'bash',
        f'{script_root}/tools/inside.sh',
        'python3',
        f'{script_root}/tools/run_mission.py',
        '--cancel',
    ] in calls
    assert ['docker', 'logs', 'cid-core'] in calls
    assert ['docker', 'logs', 'cid-sim'] in calls
    assert ['docker', 'stop', '-t', '10', 'cid-core'] in calls
    assert ['docker', 'stop', '-t', '10', 'cid-sim'] in calls
    assert ['docker', 'rm', '-f', 'cid-core'] in calls
    assert ['docker', 'rm', '-f', 'cid-sim'] in calls
    assert not any(len(c) >= 2 and Path(c[0]).name == 'demo' and c[1] == 'down' for c in calls)
    assert 'refusing teardown' not in capsys.readouterr().err


def test_benchmark_refuses_replacement_during_cleanup_and_before_normal_cancel(tmp_path, monkeypatch, capsys):
    benchmark, _, sys = _load_benchmark(tmp_path, monkeypatch)

    # Case A: Both containers replaced DURING the finally cancel wait.
    out_a = tmp_path / 'artifacts' / 'test_benchmark_replace_cleanup'
    calls = []
    trial_ids = []

    def fake_run_fail_sample(cmd, **kwargs):
        calls.append(cmd)
        if len(cmd) >= 2 and Path(cmd[0]).name == 'demo' and cmd[1] == 'up':
            trial_ids.append((kwargs.get('env') or {}).get('REFERENCE_TRIAL_ID', ''))
        return subprocess.CompletedProcess(cmd, 0)

    ps_core = iter(['cid-core\n', 'cid-core\n', 'cid-foreign-core\n'])
    ps_sim = iter(['cid-sim\n', 'cid-foreign-sim\n'])

    def fake_check_output_a(cmd, **_kw):
        if cmd[:2] == ['docker', 'inspect']:
            svc = 'sim' if cmd[2] == 'cid-sim' else 'core'
            return json.dumps(
                [{'Image': 'sha256:test', 'Config': {'Labels': _owned_labels(benchmark, trial_ids[-1], svc)}}]
            )
        return next(ps_core) if cmd[-1] == 'core' else next(ps_sim)

    monkeypatch.setattr(subprocess, 'run', fake_run_fail_sample)
    monkeypatch.setattr(subprocess, 'check_output', fake_check_output_a)
    _mock_processes(monkeypatch, calls, sample_rc=1)
    monkeypatch.setattr(sys, 'argv', ['benchmark.py', '--headless', '--repeats', '1', '--output', str(out_a)])
    with contextlib.suppress(subprocess.CalledProcessError):
        benchmark.main()
    assert not any(c[:2] in (['docker', 'logs'], ['docker', 'stop'], ['docker', 'rm']) for c in calls)
    assert not any(len(c) >= 2 and Path(c[0]).name == 'demo' and c[1] == 'down' for c in calls)
    assert 'refusing teardown' in capsys.readouterr().err

    # Case B: Replacement detected before normal-path cancellation raises without cancelling foreign container.
    out_b = tmp_path / 'artifacts' / 'test_benchmark_replace_normal'
    calls.clear()
    trial_ids.clear()
    ps_core_b = iter(['cid-core\n', 'cid-foreign-core\n', 'cid-foreign-core\n', 'cid-foreign-core\n'])
    ps_sim_b = iter(['cid-sim\n', 'cid-sim\n', 'cid-sim\n'])

    def fake_run_b(cmd, **kwargs):
        calls.append(cmd)
        if len(cmd) >= 2 and Path(cmd[0]).name == 'demo' and cmd[1] == 'up':
            trial_ids.append((kwargs.get('env') or {}).get('REFERENCE_TRIAL_ID', ''))
        return subprocess.CompletedProcess(cmd, 0)

    def fake_check_output_b(cmd, **_kw):
        if cmd[:2] == ['docker', 'inspect']:
            svc = 'sim' if cmd[2] == 'cid-sim' else 'core'
            return json.dumps(
                [{'Image': 'sha256:test', 'Config': {'Labels': _owned_labels(benchmark, trial_ids[-1], svc)}}]
            )
        return next(ps_core_b) if cmd[-1] == 'core' else next(ps_sim_b)

    monkeypatch.setattr(subprocess, 'run', fake_run_b)
    monkeypatch.setattr(subprocess, 'check_output', fake_check_output_b)
    _mock_processes(monkeypatch, calls)
    monkeypatch.setattr(
        benchmark.ResourceSampler,
        'summary',
        lambda self: {
            'complete_ticks': 100,
            'fallback_ticks': 0,
            'docker_stats_fallback_samples': 0,
            'cpu_percent': {'count': 100},
        },
    )
    monkeypatch.setattr(sys, 'argv', ['benchmark.py', '--headless', '--repeats', '1', '--output', str(out_b)])
    try:
        benchmark.main()
    except RuntimeError as exc:
        assert 'core or sim container changed outside benchmark' in str(exc)
    else:
        raise AssertionError('expected RuntimeError when container replaced before normal cancel')
    assert not any('--cancel' in c for c in calls)
    # Only cid-sim was still owned; foreign core must not be logged/stopped/removed.
    assert ['docker', 'stop', '-t', '10', 'cid-sim'] in calls
    assert not any(c[-1] == 'cid-foreign-core' for c in calls)
    assert not any(len(c) >= 2 and Path(c[0]).name == 'demo' and c[1] == 'down' for c in calls)
    assert 'refusing teardown' in capsys.readouterr().err


def test_benchmark_rejects_foreign_container_replaced_before_first_lookup(tmp_path, monkeypatch, capsys):
    benchmark, _, sys = _load_benchmark(tmp_path, monkeypatch)
    out_dir = tmp_path / 'artifacts' / 'test_benchmark_replace_before_lookup'
    calls = []
    popen_calls = []

    def fake_run(cmd, **_kwargs):
        calls.append(cmd)
        return subprocess.CompletedProcess(cmd, 0)

    def fake_check_output(cmd, **_kw):
        if cmd[:2] == ['docker', 'ps']:
            return ''
        if cmd[:2] == ['docker', 'inspect']:
            return json.dumps([{'Image': 'sha256:other', 'Config': {'Labels': {'reference.trial_id': ''}}}])
        return f'cid-foreign-{cmd[-1]}\n'

    monkeypatch.setattr(subprocess, 'run', fake_run)
    monkeypatch.setattr(subprocess, 'check_output', fake_check_output)
    monkeypatch.setattr(subprocess, 'Popen', lambda cmd, **_kw: popen_calls.append(cmd))
    monkeypatch.setattr(sys, 'argv', ['benchmark.py', '--headless', '--repeats', '1', '--output', str(out_dir)])
    try:
        benchmark.main()
    except RuntimeError as exc:
        assert 'core or sim container changed outside benchmark' in str(exc)
    else:
        raise AssertionError('expected RuntimeError when foreign container present at first lookup')
    assert not popen_calls
    assert not any('--cancel' in c for c in calls)
    assert not any(c[:2] in (['docker', 'logs'], ['docker', 'stop'], ['docker', 'rm']) for c in calls)
    assert not any(len(c) >= 2 and Path(c[0]).name == 'demo' and c[1] == 'down' for c in calls)
    assert 'refusing teardown' in capsys.readouterr().err


@pytest.mark.parametrize('value', ['nan', 'inf', '-inf'])
@pytest.mark.parametrize('flag', ['--warmup', '--seconds', '--freshness-threshold-s'])
def test_reject_nonfinite_durations(tmp_path, monkeypatch, flag, value):
    benchmark, _, sys = _load_benchmark(tmp_path, monkeypatch)
    modules = [_load_sample()]
    if flag != '--freshness-threshold-s':
        modules.append(benchmark)
    for module in modules:
        monkeypatch.setattr(sys, 'argv', ['cli', f'{flag}={value}', '--output', str(tmp_path / 'artifacts')])
        with pytest.raises(SystemExit) as exc:
            module.main()
        assert exc.value.code == 2


def test_incomplete_samples_are_rejected():
    sample = _load_sample()
    with pytest.raises(RuntimeError, match='Gazebo camera source rate'):
        sample.validate_samples([1], [], [100], [1, 2], 1)
    for images, elapsed in [([], 1), ([1], 1), ([3, 3], 1), ([3, 2], 1), ([1, 2], 0)]:
        with pytest.raises(RuntimeError):
            sample.validate_core_samples([100], images, elapsed)


def test_cancel_requires_last_status_and_confirmation_in_same_message(tmp_path, monkeypatch):
    benchmark, _, _ = _load_benchmark(tmp_path, monkeypatch)
    success = 'mission status=5: canceled, landed and disarmed confirmed'
    aborted = 'mission status=6: aborted, landed and disarmed confirmed'
    assert benchmark.verify_cancellation(1, aborted + '\n' + success + '\ninfo', 4) == {
        'exit_code': 1,
        'goal_status': 5,
        'goal_status_name': 'CANCELED',
        'message': 'canceled, landed and disarmed confirmed',
        'cancel_to_landed_wall_s': 4,
    }
    for rc, log in [
        (1, success + '\n' + aborted),
        (1, 'landed and disarmed confirmed'),
        (1, success + '\nmission status=5: canceled'),
        (0, success),
    ]:
        with pytest.raises(RuntimeError):
            benchmark.verify_cancellation(rc, log, 4)


def test_ready_file_wait_fails_immediately_on_sampler_exit(tmp_path, monkeypatch):
    benchmark, _, _ = _load_benchmark(tmp_path, monkeypatch)
    (tmp_path / 'sample.log').write_text('error in sampler')
    with pytest.raises(RuntimeError, match='error in sampler'):
        benchmark.wait_for_ready_file(tmp_path / 'sampler-ready.json', Mock(poll=lambda: 1))
    with pytest.raises(RuntimeError, match='timed out'):
        benchmark.wait_for_ready_file(tmp_path / 'sampler-ready.json', Mock(poll=lambda: None), timeout=0)


def test_synchronized_trial_reports_host_totals_and_cancellation(tmp_path, monkeypatch):
    benchmark, _, sys = _load_benchmark(tmp_path, monkeypatch)
    output = tmp_path / 'artifacts' / 'synchronized'
    trial = output / 'trial-1'
    calls, labels = [], {}

    def run(cmd, **kwargs):
        calls.append(cmd)
        if len(cmd) >= 2 and cmd[1] == 'up':
            labels['reference.trial_id'] = kwargs['env']['REFERENCE_TRIAL_ID']
        if '--cancel' in cmd:
            (trial / 'sample.json').write_text(
                json.dumps(
                    {
                        'schema': 2,
                        'cpu_percent': {'median': 7},
                        'memory_mib': {'max': 8},
                        'camera': {'wall_hz': 30, 'fresh_wall_hz': 29, 'latency_wall_s': {'p95': 0.012}},
                        'timing': {'first_armed_epoch_s': time.time() + 1, 'hover_ready_epoch_s': time.time() + 9},
                    }
                )
            )
            (trial / 'sim-sample.json').write_text(
                json.dumps(
                    {
                        'world': 'benchmark_yard',
                        'gazebo_topic': '/world/benchmark_yard/model/x500_mono_cam_down_0/link/camera_link/sensor/camera/image',
                        'rtf': {'count': 60, 'p10': 0.9, 'median': 1, 'p95': 1, 'max': 1},
                        'gazebo_wall_hz': {'count': 60, 'p10': 29.5, 'median': 30.0, 'p95': 30.1, 'max': 30.2},
                        'coverage': {
                            'elapsed_s': 120.0,
                            'rtf': {
                                'count': 60,
                                'span_s': 118.0,
                                'max_gap_s': 2.0,
                                'last_gap_s': 1.0,
                                'elapsed_s': 120.0,
                            },
                            'gazebo_wall_hz': {
                                'count': 60,
                                'span_s': 118.0,
                                'max_gap_s': 2.0,
                                'last_gap_s': 1.0,
                                'elapsed_s': 120.0,
                            },
                        },
                    }
                )
            )
        return subprocess.CompletedProcess(cmd, 0)

    def check_output(cmd, **kwargs):
        if cmd[:2] == ['docker', 'inspect']:
            svc = 'sim' if cmd[2] == 'cid-sim' else 'core'
            img = f'sha256:{svc}-img'
            return json.dumps(
                [{'Image': img, 'Config': {'Labels': _owned_labels(benchmark, labels['reference.trial_id'], svc)}}]
            )
        return f'cid-{cmd[-1]}\n'

    monkeypatch.setattr(subprocess, 'run', run)
    monkeypatch.setattr(subprocess, 'check_output', check_output)
    monkeypatch.setattr(benchmark.platform, 'platform', lambda: 'test')
    _mock_processes(monkeypatch, calls)
    monkeypatch.setattr(
        benchmark.ResourceSampler,
        'summary',
        lambda self: {
            'complete_ticks': 100,
            'docker_stats_fallback_samples': 0,
            'cpu_percent': {'median': 60, 'count': 100},
            'memory_mib': {'max': 70},
            'per_service': {
                'core': {'container_id': 'cid-core', 'cpu_percent': {'median': 15}, 'memory_mib': {'max': 25}},
                'sim': {'container_id': 'cid-sim', 'cpu_percent': {'median': 45}, 'memory_mib': {'max': 45}},
            },
        },
    )
    monkeypatch.setattr(sys, 'argv', ['benchmark.py', '--headless', '--repeats', '1', '--output', str(output)])
    benchmark.main()
    assert [cmd[6].split('/')[-1] for cmd in calls if cmd[:2] == ['docker', 'exec']] == [
        'benchmark_sim_sample.py',
        'benchmark_sample.py',
        'run_mission.py',
        'run_mission.py',
    ]
    report = json.loads((trial / 'sample.json').read_text())
    assert report['safe_landing'] and report['cancellation']['goal_status'] == 5
    assert report['startup']['mission_launch_to_hover_ready_wall_s'] >= 9
    assert report['sample_container_resources'] == {'cpu_percent': {'median': 7}, 'memory_mib': {'max': 8}}
    assert report['cpu_percent']['median'] == 60 and report['memory_mib']['max'] == 70
    assert report['rtf']['p10'] == 0.9 and report['rtf']['median'] == 1
    assert report['camera']['gazebo_wall_hz']['median'] == 30.0
    assert report['image_ids'] == {'core': 'sha256:core-img', 'sim': 'sha256:sim-img'}
    assert report['resource_accounting']['per_service']['core']['cpu_percent']['median'] == 15
    assert report['resource_accounting']['per_service']['sim']['cpu_percent']['median'] == 45
    assert json.loads((output / 'summary.json').read_text()) == {'schema': 2, 'trials': [report]}
    assert '| 29.0 | 12.0 |' in (output / 'summary.md').read_text()


def test_contemporaneous_sums_exclude_incomplete_ticks_and_counter_resets(tmp_path, monkeypatch):
    benchmark, _, _ = _load_benchmark(tmp_path, monkeypatch)

    def stat(cpu, memory):
        return {'cpu_ns': cpu * 10_000_000, 'memory_bytes': memory * 1024**2}

    ticks = [
        (1, {'core': stat(0, 0), 'sim': stat(0, 0)}),
        (2, {'core': stat(10, 10), 'sim': stat(50, 50)}),
        (3, {'core': stat(50, 40), 'sim': stat(70, 20)}),
        (3, {'core': stat(60, 100), 'sim': stat(80, 100)}),
        (4, {'core': stat(0, 100), 'sim': stat(90, 100)}),
        (5, {'core': stat(100, 100)}),
        (6, {'core': stat(150, 30), 'sim': stat(110, 40)}),
    ]
    result = benchmark.compute_contemporaneous_series(ticks)
    # Missing sim at t=5 must not advance core baseline independently; both integrate [4, 6].
    assert result == {'cpu_percent': [60, 60, 85], 'memory_mib': [60, 60, 70]}

    sampler = benchmark.ResourceSampler({'core': 'cid-a', 'sim': 'cid-b'}, tmp_path / 'unused')
    sampler.ticks = ticks
    summary = sampler.summary()
    assert summary['source'] == 'docker_host_contemporaneous'
    assert summary['per_service']['core']['cpu_percent']['median'] == 40
    assert summary['per_service']['sim']['cpu_percent']['median'] == 20
    assert summary['per_service']['core']['memory_mib']['max'] == 40
    assert summary['per_service']['sim']['memory_mib']['max'] == 50


def test_contemporaneous_missing_service_never_mismatches_intervals(tmp_path, monkeypatch):
    benchmark, _, _ = _load_benchmark(tmp_path, monkeypatch)

    def stat(cpu, memory=10):
        return {'cpu_ns': cpu * 10_000_000, 'memory_bytes': memory * 1024**2}

    ticks = [
        (1, {'core': stat(0), 'sim': stat(0)}),
        (2, {'core': stat(100), 'sim': stat(0)}),
        (3, {'core': stat(100)}),
        (4, {'core': stat(200), 'sim': stat(200)}),
    ]
    result = benchmark.compute_contemporaneous_series(ticks)
    assert result == {'cpu_percent': [100, 150], 'memory_mib': [20, 20]}

    ticks_uniform = [
        (1, {'core': stat(0), 'sim': stat(0)}),
        (2, {'core': stat(100), 'sim': stat(0)}),
        (3, {'core': stat(200)}),
        (4, {'core': stat(300), 'sim': stat(200)}),
    ]
    assert benchmark.compute_contemporaneous_series(ticks_uniform) == {
        'cpu_percent': [100, 200],
        'memory_mib': [20, 20],
    }


def test_docker_stats_cli_fallback(tmp_path, monkeypatch):
    benchmark, _, _ = _load_benchmark(tmp_path, monkeypatch)
    monkeypatch.setattr(benchmark, 'read_container_stat_unix', Mock(side_effect=OSError))
    cli = Mock(return_value='{"CPUPerc":"136.4%","MemUsage":"1.5GiB / 32GiB"}')
    monkeypatch.setattr(subprocess, 'check_output', cli)
    stats = benchmark.read_container_stat('cid')
    assert cli.call_args.args[0] == ['docker', 'stats', '--no-stream', '--no-trunc', '--format', '{{json .}}', 'cid']
    assert benchmark.compute_contemporaneous_series([(1, {'reference': stats})]) == {
        'cpu_percent': [136.4],
        'memory_mib': [1536],
    }

    # Two-service CLI fallback issues a single multi-container docker stats call.
    cli_multi = Mock(
        return_value=(
            '{"ID":"cid-sim","CPUPerc":"80.0%","MemUsage":"512MiB / 32GiB"}\n'
            '{"ID":"cid-core","CPUPerc":"40.0%","MemUsage":"256MiB / 32GiB"}\n'
        )
    )
    monkeypatch.setattr(subprocess, 'check_output', cli_multi)
    multi = benchmark.read_services_stats({'sim': 'cid-sim', 'core': 'cid-core'})
    assert cli_multi.call_args.args[0] == [
        'docker',
        'stats',
        '--no-stream',
        '--no-trunc',
        '--format',
        '{{json .}}',
        'cid-sim',
        'cid-core',
    ]
    assert benchmark.compute_contemporaneous_series([(1, multi)]) == {
        'cpu_percent': [120.0],
        'memory_mib': [768.0],
    }


def test_sim_stamp_interpolation_clamping_and_extrapolation():
    estimate = _load_sample().estimate_wall_time_for_sim_stamp
    history = [(2, 20), (3, 22), (4, 26)]
    assert estimate([], 1) is None
    assert estimate(history, 1) == 19
    assert estimate(history, 3) == 22
    assert estimate(history, 3.5) == 24
    assert estimate(history, 5) == 26


def test_camera_freshness_requires_new_high_water_mark_payload_and_recent_clock():
    node = _load_sample().Sample(0.25)
    node.measuring = True
    msg = SimpleNamespace(header=SimpleNamespace(), width=2, height=1, step=2)

    def frame(stamp, arrival, data=b'12'):
        msg.header.stamp = SimpleNamespace(sec=int(stamp), nanosec=round((stamp - int(stamp)) * 1e9))
        msg.data = data
        node.image(msg, arrival, arrival)

    frame(9, 9.1)  # No clock observation yet.
    node.clock_history = [(9, 9), (12, 12)]
    frame(10, 10.1)
    frame(9.8, 10.11)
    frame(10, 10.15)
    frame(10.2, 10.21, b'1')
    frame(11, 11.5)
    frame(12, 12.25)
    assert node.fresh_frames == 2
    assert node.duplicate_stamps == node.out_of_order_stamps == node.invalid_payload_frames == 1
    assert len(node.wall_latencies) == 6
    assert node.camera_report(4, '/image', [30], 3)['fresh_wall_hz'] == 0.5


def test_command_ack_tracker_matches_fifo_per_id_and_expires_old_commands():
    sample = _load_sample()
    node = sample.Sample(0.25)
    assert not node.measuring
    tracker = node.commands
    for sent in [1, 2, 11]:
        tracker.sent(400, sent)
    tracker.ack(176, 0, 11.5)
    tracker.ack(400, 1, 12)
    tracker.ack(400, 0, 12.5)
    tracker.ack(400, 0, 13)
    assert tracker.pairs == [
        {'command': 400, 'result': 1, 'latency_wall_s': 10},
        {'command': 400, 'result': 0, 'latency_wall_s': 1.5},
    ]


def test_ground_capture_and_readiness_precede_arming():
    node = _load_sample().Sample(0.25)
    assert not node.ready_to_fly()
    node.state(_state())
    assert not node.ready_to_fly()
    node.height(_height(float('nan')))
    assert not node.ready_to_fly()
    node.height(_height(-0.75))
    assert node.ready_to_fly()
    for at in ('flight_at', 'z_at'):
        setattr(node, at, getattr(node, at) - 3)
        assert not node.ready_to_fly()
        setattr(node, at, getattr(node, at) + 3)
    for change in ({'ground': 0}, {'ground': 1}, {'phase': 1}, {'phase': 8}):
        node.state(_state(**change))
        assert not node.ready_to_fly()
    node.state(_state(**IN_THE_AIR))
    node.height(_height(1.25))
    assert node.first_armed_epoch_s and node.ground_z == -0.75 and not node.ready_to_fly()


def test_docker_stats_unix_request_and_counters(tmp_path, monkeypatch):
    from io import BytesIO

    benchmark, _, _ = _load_benchmark(tmp_path, monkeypatch)
    sock = Mock()
    sock.makefile.return_value = BytesIO(
        b'HTTP/1.1 200 OK\r\nConnection: close\r\n\r\n'
        b'{"cpu_stats":{"cpu_usage":{"total_usage":1234}},"memory_stats":{"usage":5678}}'
    )
    monkeypatch.setattr(benchmark.socket, 'socket', Mock(return_value=sock))
    assert benchmark.read_container_stat_unix('cid', 'fake.sock') == {'cpu_ns': 1234, 'memory_bytes': 5678}
    sock.connect.assert_called_once_with('fake.sock')
    assert sock.sendall.call_args.args[0].startswith(
        b'GET /containers/cid/stats?stream=false&one-shot=true HTTP/1.1\r\n'
    )


def test_resources_only_poll_inside_window(tmp_path, monkeypatch):
    benchmark, _, _ = _load_benchmark(tmp_path, monkeypatch)
    window = tmp_path / 'measuring-window.json'
    sampler = benchmark.ResourceSampler({'reference': 'owned'}, window)
    states = iter(['measuring', 'measuring', 'done'])

    def advance(_seconds):
        window.write_text(json.dumps({'state': next(states)}))

    def read(container):
        assert container == 'owned' and json.loads(window.read_text())['state'] == 'measuring'
        return {'cpu_percent': 100, 'memory_bytes': 1024**2}

    monkeypatch.setattr(sampler.finished, 'wait', advance)
    monkeypatch.setattr(benchmark, 'read_container_stat', read)
    sampler.run()
    assert sampler.summary()['cpu_percent']['count'] == 2


@pytest.mark.parametrize('lost_hover', [False, True])
def test_sampler_signals_readiness_and_closes_window_even_on_error(tmp_path, monkeypatch, lost_hover):
    sample = _load_sample()
    node = sample.Sample(0.25)
    args = SimpleNamespace(
        ready_file=tmp_path / 'ready.json', window_file=tmp_path / 'window.json', warmup=0, seconds=2
    )
    now = 0
    monkeypatch.setattr(sample, 'time', SimpleNamespace(monotonic=lambda: now, time=lambda: 100 + now))
    (tmp_path / 'cpu.stat').write_text('usage_usec 50')
    (tmp_path / 'memory.current').write_text('1234')
    monkeypatch.setattr(sample, 'Path', lambda _: tmp_path)

    def spin():
        nonlocal now
        now += 1
        armed = now > 1
        if armed:
            assert json.loads(args.ready_file.read_text())['ground_z_m'] == 0.5
        node.state(_state(**IN_THE_AIR, mission_ending=node.measuring and lost_hover) if armed else _state())
        node.height(_height(2.5 if armed else 0.5))
        if node.measuring:
            assert json.loads(args.window_file.read_text())['state'] == 'measuring'
            node.images.append(now)
        else:
            assert not args.window_file.exists()

    def run():
        return sample.collect(args, node, spin, lambda: now, {})

    if lost_hover:
        with pytest.raises(RuntimeError, match='hover lost'):
            run()
    else:
        report = run()
        assert report['schema'] == 2
        assert report['timing']['first_armed_epoch_s'] == 102
        assert report['timing']['hover_ready_epoch_s'] == 107
        assert report['camera']['frames'] == 2
    assert not node.measuring and not list(tmp_path.glob('*.tmp'))
    assert json.loads(args.window_file.read_text()) == {
        'state': 'done',
        'started_epoch_s': 107,
        'ended_epoch_s': 100 + now,
    }


def test_host_resource_coverage_floor_rejects_sparse_error_runs(tmp_path, monkeypatch):
    benchmark, _, _ = _load_benchmark(tmp_path, monkeypatch)
    sampler = benchmark.ResourceSampler({'reference': 'owned'}, tmp_path / 'unused')
    ticks = [
        (1.0, {'reference': {'cpu_ns': 0, 'memory_bytes': 1024**2}}),
        (2.0, {'reference': {'cpu_ns': 10_000_000, 'memory_bytes': 2 * 1024**2}}),
    ] + [(float(i), {}) for i in range(3, 28)]
    sampler.ticks = ticks
    sampler.errors = ['transient docker socket timeout'] * 25
    summary = sampler.summary()
    assert summary['ticks'] == 27
    assert summary['complete_ticks'] == 1
    for seconds in (30, 120):
        with pytest.raises(RuntimeError, match='insufficient contemporaneous host resource samples'):
            benchmark.validate_resource_coverage(summary, seconds)

    assert (
        benchmark.validate_resource_coverage(
            {'complete_ticks': 24, 'docker_stats_fallback_samples': 0, 'cpu_percent': {'count': 24}},
            30,
        )
        == 24
    )
    with pytest.raises(RuntimeError, match='insufficient contemporaneous host resource samples'):
        benchmark.validate_resource_coverage(
            {'complete_ticks': 23, 'docker_stats_fallback_samples': 0, 'cpu_percent': {'count': 23}},
            30,
        )

    assert (
        benchmark.validate_resource_coverage(
            {
                'complete_ticks': 8,
                'docker_stats_fallback_samples': 8,
                'services': {'reference': 'cid'},
                'cpu_percent': {'count': 8},
            },
            30,
        )
        == 8
    )
    with pytest.raises(RuntimeError, match='insufficient contemporaneous host resource samples'):
        benchmark.validate_resource_coverage(
            {
                'complete_ticks': 2,
                'docker_stats_fallback_samples': 2,
                'services': {'reference': 'cid'},
                'cpu_percent': {'count': 2},
            },
            30,
        )
    with pytest.raises(RuntimeError, match='no contemporaneous host resource samples'):
        benchmark.validate_resource_coverage(
            {'complete_ticks': 0, 'docker_stats_fallback_samples': 0, 'cpu_percent': {'count': 0}},
            30,
        )

    # A single fallback sample over 30s does not drop the Unix coverage floor from 24 down to 4.
    with pytest.raises(RuntimeError, match='insufficient contemporaneous host resource samples'):
        benchmark.validate_resource_coverage(
            {
                'complete_ticks': 4,
                'fallback_ticks': 1,
                'docker_stats_fallback_samples': 2,
                'services': {'core': 'cid-a', 'sim': 'cid-b'},
                'cpu_percent': {'count': 4},
            },
            30,
        )
    assert (
        benchmark.validate_resource_coverage(
            {
                'complete_ticks': 22,
                'fallback_ticks': 1,
                'docker_stats_fallback_samples': 2,
                'services': {'core': 'cid-a', 'sim': 'cid-b'},
                'cpu_percent': {'count': 22},
            },
            30,
        )
        == 22
    )

    # Mixed Unix -> CLI -> Unix must clear Unix baselines after a valid CLI tick (no double-counting).
    mixed_ticks = [
        (1, {'core': {'cpu_ns': 0, 'memory_bytes': 10 * 1024**2}}),
        (2, {'core': {'cpu_ns': 200 * 10_000_000, 'memory_bytes': 10 * 1024**2}}),
        (3, {'core': {'cpu_percent': 50.0, 'memory_bytes': 12 * 1024**2}}),
        (4, {'core': {'cpu_ns': 400 * 10_000_000, 'memory_bytes': 10 * 1024**2}}),
        (5, {'core': {'cpu_ns': 400 * 10_000_000, 'memory_bytes': 10 * 1024**2}}),
    ]
    mixed = benchmark.compute_contemporaneous_series(mixed_ticks, include_per_service=True)
    assert mixed['cpu_percent'] == [200.0, 50.0, 0.0]
    assert mixed['unix_segments'] == 2

    # Two-service 100%-CLI run requires 8 complete ticks (not 4).
    assert (
        benchmark.validate_resource_coverage(
            {
                'complete_ticks': 8,
                'fallback_ticks': 8,
                'docker_stats_fallback_samples': 16,
                'services': {'core': 'cid-a', 'sim': 'cid-b'},
                'cpu_percent': {'count': 8},
            },
            30,
        )
        == 8
    )
    with pytest.raises(RuntimeError, match='insufficient contemporaneous host resource samples'):
        benchmark.validate_resource_coverage(
            {
                'complete_ticks': 4,
                'fallback_ticks': 4,
                'docker_stats_fallback_samples': 8,
                'services': {'core': 'cid-a', 'sim': 'cid-b'},
                'cpu_percent': {'count': 4},
            },
            30,
        )

    # Rebaselining after a CLI fallback reduces expected Unix rate ticks by one per extra segment.
    assert (
        benchmark.validate_resource_coverage(
            {
                'complete_ticks': 21,
                'fallback_ticks': 1,
                'unix_segments': 2,
                'docker_stats_fallback_samples': 2,
                'services': {'core': 'cid-a', 'sim': 'cid-b'},
                'cpu_percent': {'count': 21},
            },
            30,
        )
        == 21
    )
    with pytest.raises(RuntimeError, match='insufficient contemporaneous host resource samples'):
        benchmark.validate_resource_coverage(
            {
                'complete_ticks': 20,
                'fallback_ticks': 1,
                'unix_segments': 2,
                'docker_stats_fallback_samples': 2,
                'services': {'core': 'cid-a', 'sim': 'cid-b'},
                'cpu_percent': {'count': 20},
            },
            30,
        )


def test_benchmark_sim_sample_waits_for_bridge_and_tracks_window(tmp_path):
    sim_sample = _load_sim_sample()
    bridge_file = tmp_path / 'bridge.yaml'
    bridge_file.write_text(
        '- ros_topic_name: /camera/camera_info\n  gz_topic_name: /cam/info\n'
        '- ros_topic_name: /camera/image_raw\n  gz_topic_name: /world/yard/camera/image\n'
    )
    assert sim_sample.wait_for_camera_source_topic(bridge_file, timeout_s=1.0) == '/world/yard/camera/image'

    ready_file = tmp_path / 'sim-ready.json'
    window_file = tmp_path / 'measuring-window.json'
    args = SimpleNamespace(ready_file=ready_file, window_file=window_file, timeout=5.0)
    measuring_event = threading.Event()
    factors = [0.99, 1.00]
    source_rates = [29.8, 30.0]

    states = iter([None, 'measuring', 'done'])

    def fake_read(_path):
        state = next(states, 'done')
        if state == 'measuring':
            assert ready_file.is_file()
        return state

    sim_sample_orig_read = sim_sample.read_window_state
    sim_sample.read_window_state = fake_read
    try:
        report = sim_sample.collect_sim_metrics(
            args, 'benchmark_yard', '/world/yard/camera/image', measuring_event, factors, source_rates
        )
    finally:
        sim_sample.read_window_state = sim_sample_orig_read

    assert not measuring_event.is_set()
    assert report['world'] == 'benchmark_yard'
    assert report['rtf']['median'] == 0.995
    assert report['gazebo_wall_hz']['median'] == 29.9

    window_file.write_text(json.dumps({'state': 'done'}))
    with pytest.raises(RuntimeError, match='missing Gazebo RTF'):
        sim_sample.collect_sim_metrics(
            SimpleNamespace(ready_file=None, window_file=window_file, timeout=5.0),
            'benchmark_yard',
            '/world/yard/camera/image',
            measuring_event,
            [],
            [30.0],
        )

    # Stream readiness gating refuses to proceed when a reader has no samples or exits early.
    dead_stream = sim_sample.GazeboStream(Mock(poll=lambda: 1))
    live_stream = sim_sample.GazeboStream(Mock(poll=lambda: None))
    live_stream.seen_event.set()
    with pytest.raises(RuntimeError, match='exited unexpectedly'):
        sim_sample.collect_sim_metrics(
            SimpleNamespace(ready_file=None, window_file=window_file, timeout=0.5),
            'benchmark_yard',
            '/world/yard/camera/image',
            measuring_event,
            dead_stream,
            live_stream,
        )
    unseen_stream = sim_sample.GazeboStream(Mock(poll=lambda: None))
    with pytest.raises(RuntimeError, match='timed out waiting for initial'):
        sim_sample.collect_sim_metrics(
            SimpleNamespace(ready_file=None, window_file=window_file, timeout=0.1),
            'benchmark_yard',
            '/world/yard/camera/image',
            measuring_event,
            unseen_stream,
            live_stream,
        )


def test_benchmark_detects_early_sim_sampler_failure_and_sparse_sim_report(tmp_path, monkeypatch):
    benchmark, _, _ = _load_benchmark(tmp_path, monkeypatch)
    (tmp_path / 'sim-sample.log').write_text('gz topic crashed')
    window = tmp_path / 'measuring-window.json'
    window.write_text(json.dumps({'state': 'measuring'}))
    sim_dead = Mock(poll=lambda: 1)
    core_running = Mock(poll=lambda: None)
    with pytest.raises(RuntimeError, match='gz topic crashed'):
        benchmark.wait_for_samplers_complete(core_running, sim_dead, 5.0, window, tmp_path)

    sim_premature_zero = Mock(poll=lambda: 0)
    with pytest.raises(RuntimeError, match='before measurement window completed'):
        benchmark.wait_for_samplers_complete(core_running, sim_premature_zero, 5.0, window, tmp_path)

    with pytest.raises(RuntimeError, match='need at least 15'):
        benchmark.merge_sim_report(
            {'camera': {}},
            {'rtf': {'count': 1}, 'gazebo_wall_hz': {'count': 1}, 'gazebo_topic': '/cam'},
            seconds=30,
        )

    # Stalled reader (20 samples in first 6s, then silent for 24s of a 30s window) is rejected.
    sim_sample = _load_sim_sample()
    stalled_factors = sim_sample.GazeboStream(Mock(poll=lambda: None))
    stalled_rates = sim_sample.GazeboStream(Mock(poll=lambda: None))
    stalled_factors.seen_event.set()
    stalled_rates.seen_event.set()
    for i in range(20):
        t = 0.3 * (i + 1)
        stalled_factors.record(1.0, t)
        stalled_rates.record(30.0, t)
    with pytest.raises(RuntimeError, match='stalled'):
        sim_sample.validate_stream_coverage('Gazebo RTF', stalled_factors.timestamps, 30.0, 0.0, 30.0)

    with pytest.raises(RuntimeError, match='missing Gazebo temporal coverage'):
        benchmark.merge_sim_report(
            {'camera': {}},
            {'rtf': {'count': 20}, 'gazebo_wall_hz': {'count': 20}, 'gazebo_topic': '/cam'},
            seconds=30,
        )
    with pytest.raises(RuntimeError, match='stalled'):
        benchmark.merge_sim_report(
            {'camera': {}},
            {
                'rtf': {'count': 20},
                'gazebo_wall_hz': {'count': 20},
                'gazebo_topic': '/cam',
                'coverage': {
                    'elapsed_s': 30.0,
                    'rtf': {'count': 20, 'span_s': 5.7, 'max_gap_s': 24.0, 'last_gap_s': 24.0, 'elapsed_s': 30.0},
                    'gazebo_wall_hz': {
                        'count': 20,
                        'span_s': 5.7,
                        'max_gap_s': 24.0,
                        'last_gap_s': 24.0,
                        'elapsed_s': 30.0,
                    },
                },
            },
            seconds=30,
        )

    # Shortened, negative, missing, and non-finite/bool elapsed durations are rejected.
    with pytest.raises(RuntimeError, match='outside'):
        sim_sample.validate_stream_coverage('Gazebo RTF', [0.1, 0.5, 0.9], 5.0, 0.0, 1.0)
    with pytest.raises(RuntimeError, match='outside'):
        sim_sample.validate_stream_coverage('Gazebo RTF', [0.1, 2.5, 4.6], 30.0, 0.0, 5.0)
    with pytest.raises(RuntimeError, match='outside'):
        sim_sample.validate_stream_coverage('Gazebo RTF', [0.1, 2.5, 4.6], 5.0, 5.0, 0.0)
    with pytest.raises(RuntimeError, match='missing or nonfinite'):
        sim_sample.validate_stream_coverage('Gazebo RTF', [0.1, 2.5, 4.6], 5.0, None, 5.0)
    # Out-of-window pre/post timestamps must never inflate coverage span.
    with pytest.raises(RuntimeError, match='outside'):
        sim_sample.validate_stream_coverage('example', [99.25, 100.2, 101.3, 102.2, 103.0], 5.0, 100.0, 105.0)
    with pytest.raises(RuntimeError, match='outside'):
        sim_sample.validate_stream_coverage('example', [100.2, 101.3, 102.2, 103.5, 105.1], 5.0, 100.0, 105.0)
    # Sub-2s windows still validate elapsed duration strictly.
    with pytest.raises(RuntimeError, match='outside'):
        sim_sample.validate_stream_coverage('example', [0.05, 0.15], 1.0, 0.0, 0.2)

    def _cov(elapsed, span, max_gap=1.0, last_gap=0.5, count=20, entry_elapsed=None):
        ee = elapsed if entry_elapsed is None else entry_elapsed
        entry = {'count': count, 'span_s': span, 'max_gap_s': max_gap, 'last_gap_s': last_gap, 'elapsed_s': ee}
        return {'elapsed_s': elapsed, 'rtf': dict(entry), 'gazebo_wall_hz': dict(entry)}

    for bad_seconds, bad_cov in [
        (5, _cov(1.0, 0.8, 0.2, 0.1, count=20)),
        (30, _cov(5.0, 4.5, 1.0, 0.5, count=20)),
        (30, _cov(True, 28.0, 1.0, 0.5, count=20)),
        (30, _cov(None, 28.0, 1.0, 0.5, count=20)),
        (30, _cov(float('nan'), 28.0, 1.0, 0.5, count=20)),
        (30, _cov(-5.0, 28.0, 1.0, 0.5, count=20)),
        (30, _cov(30.0, 28.0, -1.0, 0.5, count=20)),
        (30, _cov(30.0, 28.0, 1.0, -0.5, count=20)),
        (30, _cov(30.0, -1.0, 1.0, 0.5, count=20)),
        (30, _cov(30.0, 28.0, 1.0, 2.0, count=20)),
        (30, _cov(30.0, 35.0, 1.0, 0.5, count=20)),
        (30, _cov(30.0, 28.0, 1.0, 0.5, count=20, entry_elapsed=29.0)),
        (30, _cov(30.0, 28.0, 1.0, 0.5, count=19)),
        (1, _cov(0.2, 0.1, 0.05, 0.05, count=20)),
        (1, _cov(None, 0.8, 0.1, 0.1, count=20)),
        (1, _cov(True, 0.8, 0.1, 0.1, count=20)),
        (1, _cov(float('nan'), 0.8, 0.1, 0.1, count=20)),
        (1, _cov(-1.0, 0.8, 0.1, 0.1, count=20)),
        (1, _cov(1.0, 1.5, 0.5, 0.1, count=20)),
    ]:
        with pytest.raises(RuntimeError):
            benchmark.merge_sim_report(
                {'camera': {}},
                {'rtf': {'count': 20}, 'gazebo_wall_hz': {'count': 20}, 'gazebo_topic': '/cam', 'coverage': bad_cov},
                seconds=bad_seconds,
            )

    # Required per-stream count/elapsed_s, 1e-4 rounding tolerance, and physical gap consistency.
    for bad_entry in (
        {'span_s': 4.0, 'max_gap_s': 1.0, 'last_gap_s': 0.5},
        {'count': 5, 'span_s': 4.0, 'max_gap_s': 1.0, 'last_gap_s': 0.5},
        {'elapsed_s': 5.0, 'span_s': 4.0, 'max_gap_s': 1.0, 'last_gap_s': 0.5},
        {'count': 5, 'elapsed_s': 5.0009, 'span_s': 4.0, 'max_gap_s': 1.0, 'last_gap_s': 0.5},
        {'count': 5, 'elapsed_s': 5.0, 'span_s': 4.8, 'max_gap_s': 1.0, 'last_gap_s': 1.0},
        {'count': 5, 'elapsed_s': 5.0, 'span_s': 2.0, 'max_gap_s': 1.0, 'last_gap_s': 0.5},
    ):
        with pytest.raises(RuntimeError):
            benchmark.merge_sim_report(
                {'camera': {}},
                {
                    'rtf': {'count': 5},
                    'gazebo_wall_hz': {'count': 5},
                    'gazebo_topic': '/cam',
                    'coverage': {'elapsed_s': 5.0, 'rtf': dict(bad_entry), 'gazebo_wall_hz': dict(bad_entry)},
                },
                seconds=5,
            )

    # Positive sampler-to-merge round-trips for Astra v6 rounding & float-boundary sequences.
    for ts in (
        [0.3 + i * 0.40004 for i in range(12)],
        [0.5001, 1.5, 2.5, 3.5, 4.5],
        [0.5001000000000001, 1.5, 2.5, 3.5, 4.5],
    ):
        cov = sim_sample.validate_stream_coverage('example', ts, 5.0, 0.0, 5.0)
        dst = {'camera': {}}
        benchmark.merge_sim_report(
            dst,
            {
                'rtf': {'count': len(ts)},
                'gazebo_wall_hz': {'count': len(ts)},
                'gazebo_topic': '/cam',
                'coverage': {'elapsed_s': 5.0, 'rtf': dict(cov), 'gazebo_wall_hz': dict(cov)},
            },
            seconds=5.0,
        )
        assert dst['camera']['gazebo_coverage']['rtf']['count'] == len(ts)

    # Externally 4-decimal rounded coverage entry still round-trips cleanly.
    rounded_entry = {'count': 12, 'elapsed_s': 5.0, 'span_s': 4.4004, 'max_gap_s': 0.4, 'last_gap_s': 0.2996}
    dst_rounded = {'camera': {}}
    benchmark.merge_sim_report(
        dst_rounded,
        {
            'rtf': {'count': 12},
            'gazebo_wall_hz': {'count': 12},
            'gazebo_topic': '/cam',
            'coverage': {'elapsed_s': 5.0, 'rtf': dict(rounded_entry), 'gazebo_wall_hz': dict(rounded_entry)},
        },
        seconds=5.0,
    )
    assert dst_rounded['camera']['gazebo_coverage']['rtf']['span_s'] == 4.4004
