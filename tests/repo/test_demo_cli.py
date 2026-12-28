"""Exercise a private copy of the host launcher with a recording Docker stub."""

import hashlib
import itertools
import json
import os
import pty
import re
import shutil
import signal
import subprocess
import time
from pathlib import Path

import pytest

import edra_pytest
import image_fingerprint
import stage_platform_bundle
import yamlio

pytestmark = pytest.mark.repo
ROOT = edra_pytest.repo_root()
VALID = json.dumps(dict.fromkeys(('schema', 'name', 'vehicle', 'world', 'mission', 'graphics')))


def _install_launcher(tools):
    for name in (
        'demo',
        'platform_meta.py',
        'workspace_images.py',
        'image_fingerprint.py',
        'packages.py',
        'edra_pytest.py',
    ):
        shutil.copy2(ROOT / 'tools' / name, tools)


def _compose(root):
    return f'compose --project-directory {root} -f {root}/compose.yaml'


@pytest.fixture(autouse=True)
def _legacy_images(monkeypatch):
    image = {
        'Id': 'sha256:' + 'a' * 64,
        'Architecture': 'amd64',
        'Os': 'linux',
        'RootFS': {'Type': 'layers', 'Layers': ['sha256:' + 'b' * 64]},
        'Config': {},
    }
    monkeypatch.setenv('STUB_IMAGE', json.dumps([image]))


@pytest.fixture
def launch(tmp_path, monkeypatch):
    tools = tmp_path / 'tools'
    tools.mkdir()
    _install_launcher(tools)
    docker = tools / 'docker'
    docker.write_text("""#!/usr/bin/env bash
if [[ "$1 $2" == "image inspect" ]]; then echo "$STUB_IMAGE"; exit 0; fi
echo "$*" >> calls
case " $* " in
  *" compose "*" ps --services "*) echo "${STUB_SERVICES:-core
sim}";;
  *" compose "*" ps -a "*) echo "${STUB_PS_ALL-${STUB_PS-running}}";;
  *" compose "*" ps "*) echo "${STUB_PS-running}";;
  *" ps "*reference.stack=edra-reference*) echo "${STUB_DOCKER_PS_STACK:-${STUB_DOCKER_PS:-}}";;
  *" ps "*com.docker.compose.service=reference*) echo "${STUB_DOCKER_PS_LEGACY:-${STUB_DOCKER_PS:-}}";;
  *" ps "*id=legacy-ref*) echo "${STUB_DOCKER_PS_LEGACY:-}";;
  *" ps "*) echo "${STUB_DOCKER_PS:-}";;
  *"{{.State.StartedAt}}"*) if [[ -e sim_started ]]; then echo 2026-01-02T03:04:05Z; else echo 2025-01-01T00:00:00Z; fi;;
  *" inspect "*)
    if [[ "${STUB_INSPECT_RC:-0}" != "0" && ( -z "${STUB_DOCKER_PS_LEGACY:-}" || "$*" == *" legacy-"* ) ]]; then
      exit "$STUB_INSPECT_RC"
    fi
    if [[ -n "${STUB_INSPECT_SET:-}" && ( -z "${STUB_DOCKER_PS_STACK:-}${STUB_DOCKER_PS_LEGACY:-}" || "$*" == *" foreign-"* || "$*" == *" legacy-"* ) ]]; then
      printf '%s\n' "${STUB_DOCKER_INSPECT:-}"
    else
      printf 'edra-reference|%s|core|%s\n' "${COMPOSE_PROJECT_NAME:-}" "$(pwd -P)"
    fi
    ;;
  *"/prepare_sim.py "*)
    test -s .runtime/scenario.json.tmp || exit 90
    echo -n "${SIM_RECORD-edra-record: $(cat .runtime/scenario.json.tmp)}"
    exit "${SIM_PREFLIGHT_RC:-0}";;
  *" run "*) echo -n "$PREFLIGHT"; exit "$PREFLIGHT_RC";;
  *" up "*) echo "${REFERENCE_RENDER_GID:-}" > gid; ${UP_STARTS_SIM:-touch sim_started}; exit "${UP_RC:-0}";;
  *" logs --since "*) echo "$SIM_LOG";;
esac
""")
    docker.chmod(0o755)
    monkeypatch.setenv('PATH', f'{tools}:{os.environ["PATH"]}')
    monkeypatch.setenv('REFERENCE_DRI_DIR', str(tmp_path / 'dri'))
    monkeypatch.setenv('REFERENCE_DRM_SYSFS_DIR', str(tmp_path / 'drm'))
    runtime = tmp_path / '.runtime'
    runtime.mkdir()
    (runtime / 'scenario.json').write_text('unchanged')

    def run(
        *args,
        vendors=(),
        output=VALID,
        rc=0,
        docker_ps='',
        docker_ps_stack='',
        docker_ps_legacy='',
        docker_inspect=None,
        inspect_rc=0,
        compose_ps='running',
        extra_env=None,
    ):
        (tmp_path / 'calls').unlink(missing_ok=True)
        for index, vendor in enumerate(vendors, 128):
            name = f'renderD{index}'
            device = tmp_path / 'drm' / name / 'device'
            device.mkdir(parents=True, exist_ok=True)
            (device / 'vendor').write_text(vendor)
            (tmp_path / 'dri').mkdir(exist_ok=True)
            (tmp_path / 'dri' / name).touch()
        env = os.environ | {
            'PREFLIGHT': output,
            'PREFLIGHT_RC': str(rc),
            'STUB_PS': compose_ps,
            'STUB_DOCKER_PS': docker_ps,
            'STUB_DOCKER_PS_STACK': docker_ps_stack,
            'STUB_DOCKER_PS_LEGACY': docker_ps_legacy,
            'STUB_INSPECT_RC': str(inspect_rc),
        }
        if docker_inspect is not None:
            env['STUB_INSPECT_SET'] = '1'
            env['STUB_DOCKER_INSPECT'] = docker_inspect
        if extra_env:
            env.update(extra_env)
        metadata = runtime / 'launch.json'
        previous = metadata.read_bytes() if metadata.exists() else None
        result = subprocess.run([tools / 'demo', 'up', '--restart', *args], text=True, capture_output=True, env=env)
        assert not (runtime / 'scenario.json.tmp').exists()
        calls = tmp_path / 'calls'
        has_foreign = bool(docker_ps or docker_ps_stack or docker_ps_legacy)
        if (result.returncode or '--help' in args or '-h' in args) and not has_foreign:
            assert (runtime / 'scenario.json').read_text() == 'unchanged'
            assert (metadata.read_bytes() if metadata.exists() else None) == previous
            if calls.exists() and docker_inspect is None and inspect_rc == 0:
                assert len(calls.read_text().splitlines()) == (2 if output == VALID and rc == 0 else 1)
                root = '/workspace' if '--dev' in args or '--platform-dev' in args else '/opt/reference'
                assert (
                    f' run --rm -T --no-deps --entrypoint bash core {root}/tools/inside.sh python3 '
                    in calls.read_text()
                )
        return result

    return run


@pytest.mark.parametrize('limit', [213000, 4194303, 4194304, 8388608, None])
def test_camera_buffer_warning(launch, tmp_path, limit):
    path = tmp_path / 'rmem_max'
    if limit is not None:
        path.write_text(f'{limit}\n')
    result = launch('--software', extra_env={'REFERENCE_RMEM_MAX_FILE': str(path)})
    assert result.returncode == 0, result.stderr
    if limit is not None and limit < 4194304:
        assert result.stderr.count('Camera images may be lost') == 1
        command = 'echo net.core.rmem_max=4194304 | sudo tee /etc/sysctl.d/99-edra-camera.conf && sudo sysctl --system'
        assert command in result.stderr
    else:
        assert 'rmem_max' not in result.stderr


@pytest.mark.parametrize('vendors', [(), ('0x1234',), ('0x10de',)])
def test_explicit_dri_requires_supported_vendor(launch, vendors, tmp_path):
    result = launch('--dri', vendors=vendors)
    assert result.returncode == 2
    assert 'Intel/AMD' in result.stderr
    if '0x10de' in vendors:
        assert '--nvidia' in result.stderr
    assert not (tmp_path / 'calls').exists()


@pytest.mark.parametrize('args', [(), ('--dri',)])
@pytest.mark.parametrize('vendor', ['0x8086', '0x1002'])
def test_dri_on_supported_host(launch, tmp_path, args, vendor):
    result = launch(*args, vendors=('0x10de', vendor))
    assert result.returncode == 0, result.stderr
    launch_meta = json.loads((tmp_path / '.runtime/launch.json').read_text())
    expected_project = 'edra-ref-' + hashlib.sha256(os.path.realpath(tmp_path).encode()).hexdigest()[:12]
    assert launch_meta['project_name'] == expected_project
    assert launch_meta['overlays'] == ['compose.dri.yaml']
    assert launch_meta['core_image'] == 'reference-core:local'
    assert launch_meta['sim_image'] == 'reference-sim:local'
    assert (tmp_path / 'gid').read_text().strip() == str((tmp_path / 'dri/renderD129').stat().st_gid)
    calls = (tmp_path / 'calls').read_text()
    assert (
        'run --rm -T --no-deps --entrypoint bash core /opt/reference/tools/inside.sh python3 /opt/reference/tools/scenario.py'
        in calls
    )
    assert (
        'exec -T core bash /opt/reference/tools/inside.sh python3 /opt/reference/tools/run_mission.py --cancel' in calls
    )
    assert 'up -d --no-build sim core' in calls
    sim_check = (
        'run --rm -T --no-deps --entrypoint bash sim /opt/reference/tools/inside.sh '
        'python3 /opt/reference/tools/prepare_sim.py --check /run/reference/scenario.json.tmp'
    )
    assert (
        calls.index('scenario.py')
        < calls.index(sim_check)
        < calls.index(' ps ')
        < calls.index('--cancel')
        < calls.index(' down ')
    )


def test_auto_falls_back_on_nvidia(launch, tmp_path):
    result = launch(vendors=('0x10de',))
    assert result.returncode == 0
    assert '--nvidia' in result.stderr and 'software' in result.stderr
    assert json.loads((tmp_path / '.runtime/launch.json').read_text())['overlays'] == ['compose.software.yaml']


@pytest.mark.parametrize('flag', ['-h', '--help'])
@pytest.mark.parametrize('options,root', [((), '/opt/reference'), (('--dev',), '/workspace')])
def test_help_does_not_require_overlays_or_restart(launch, flag, options, root, tmp_path):
    result = launch(*options, flag, output='usage: scenario.py\n')
    assert result.returncode == 0
    assert result.stdout == 'usage: scenario.py\n'
    (call,) = (tmp_path / 'calls').read_text().splitlines()
    assert call.endswith(f'{root}/tools/scenario.py {flag}')


def test_concurrent_startup_cannot_replace_validated_candidate(launch, tmp_path):
    import fcntl

    runtime = tmp_path / '.runtime'
    candidate = runtime / 'scenario.json.tmp'
    candidate.write_text('already validated')
    fd = os.open(runtime, os.O_RDONLY)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        result = subprocess.run([tmp_path / 'tools/demo', 'up', '--restart'], text=True, capture_output=True)
        assert result.returncode == 2 and 'Another startup' in result.stderr
        assert candidate.read_text() == 'already validated'
        assert not (tmp_path / 'calls').exists()
    finally:
        os.close(fd)


def test_failed_sim_check_leaves_running_stack_untouched(launch, tmp_path):
    (tmp_path / '.runtime/launch.json').write_text(json.dumps({'overlays': ['compose.dev.yaml']}))
    result = launch(extra_env={'SIM_PREFLIGHT_RC': '39'})
    assert result.returncode == 39
    calls = (tmp_path / 'calls').read_text()
    assert 'prepare_sim.py --check /run/reference/scenario.json.tmp' in calls
    assert all(action not in calls for action in (' ps ', ' inspect ', '--cancel', ' down ', ' up '))


@pytest.mark.parametrize('noise', ['', 'sourced my overlay\n', 'no newline: '])
def test_the_run_record_is_read_from_its_own_line_of_the_sim_preflight(launch, tmp_path, noise):
    scenario = json.loads(VALID) | {'marker': {'id': 7}}
    filled = scenario | {
        'marker': {'id': 7, 'world_pose_enu': {'translation': [6.0, 3.0, 1.5]}},
        'vehicle': {'cameras': {'front': {'extrinsics': {'translation': [0.1, 0.0, 0.0]}}}},
    }
    record = f'{noise}edra-record: {json.dumps(filled)}\n'
    result = launch(output=json.dumps(scenario), extra_env={'SIM_RECORD': record})
    assert result.returncode == 0, result.stderr
    assert json.loads((tmp_path / '.runtime/scenario.json').read_text()) == filled
    assert noise.strip() in result.stderr


@pytest.mark.parametrize(
    ('log', 'shown'),
    [
        (
            'INFO noise\nedra-startup-error: PX4 differs:\nedra-startup-error:   battery: 3\nmore',
            'PX4 differs:\n  battery: 3\n',
        ),
        ('INFO noise', 'Startup failed. Inspect tools/demo logs.\n'),
    ],
)
def test_failed_startup_shows_the_reason_from_this_start_only(launch, tmp_path, log, shown):
    assert launch().returncode == 0
    (tmp_path / 'sim_started').unlink()
    env = os.environ | {'PREFLIGHT': VALID, 'PREFLIGHT_RC': '0', 'UP_RC': '1', 'SIM_LOG': log}
    result = subprocess.run([tmp_path / 'tools/demo', 'up', '--restart'], text=True, capture_output=True, env=env)
    assert result.returncode == 2
    assert result.stderr.endswith(shown) and 'noise' not in result.stderr
    assert '\nlogs --since 2026-01-02T03:04:05Z running\n' in (tmp_path / 'calls').read_text()


def test_a_start_that_never_reached_the_simulator_does_not_show_an_old_reason(launch, tmp_path):
    env = os.environ | {'PREFLIGHT': VALID, 'PREFLIGHT_RC': '0', 'STUB_PS': '', 'STUB_PS_ALL': 'stopped'}
    env |= {'UP_RC': '1', 'UP_STARTS_SIM': 'true', 'SIM_LOG': 'edra-startup-error: from last time'}
    result = subprocess.run([tmp_path / 'tools/demo', 'up'], text=True, capture_output=True, env=env)
    assert result.returncode == 2 and result.stderr.endswith('Startup failed. Inspect tools/demo logs.\n')
    assert 'from last time' not in result.stderr


OURS = json.dumps(json.loads(VALID) | {'launch': {'package': 'reference_missions', 'file': 'demo.launch.py'}})


def test_up_waits_until_the_flight_node_has_its_numbers(launch, tmp_path):
    log = '$([[ -e asked ]] && echo "x: the flight node has all 42 numbers of the vehicle x500"; touch asked)'
    docker = tmp_path / 'tools/docker'
    docker.write_text(docker.read_text().replace('echo "$SIM_LOG"', f'echo "{log}"'))
    result = launch(output=OURS)
    assert result.returncode == 0, result.stderr
    assert (tmp_path / 'calls').read_text().count('logs --since') == 2


def test_up_shows_why_core_has_ended(launch, tmp_path):
    reason = 'the flight node does not have the numbers of the vehicle x500: max_radius 5.0, not 50.0'
    log = f'noise\n[ERROR] [launch]: Caught exception in launch (see debug for traceback): {reason}\nmore'
    env = os.environ | {'PREFLIGHT': OURS, 'PREFLIGHT_RC': '0', 'STUB_SERVICES': 'sim', 'SIM_LOG': log}
    result = subprocess.run([tmp_path / 'tools/demo', 'up', '--restart'], text=True, capture_output=True, env=env)
    assert result.returncode == 2
    assert result.stderr.endswith(
        f'{reason}\ncore is not running. Inspect tools/demo logs, then retry with --restart.\n'
    )
    assert 'noise' not in result.stderr


def test_missions_get_the_name_of_the_arena_and_checks_get_its_objects(launch, tmp_path):
    arena = {'name': 'field', 'takeoff': {'position_enu_m': [1, 2]}, 'objects': [{'name': 'pad', 'yaw_rad': 0.5}]}
    truth = tmp_path / '.runtime/evaluation/arena.json'
    scenario = json.loads(VALID) | {'arena': arena}

    # A start that is refused leaves the files of the running session alone.
    truth.parent.mkdir()
    truth.write_text('running session')
    assert launch(extra_env={'SIM_PREFLIGHT_RC': '39'}).returncode == 39
    assert truth.read_text() == 'running session'

    result = launch(output=json.dumps(scenario))
    assert result.returncode == 0, result.stderr
    assert json.loads((tmp_path / '.runtime/scenario.json').read_text())['arena'] == {'name': 'field'}
    assert json.loads(truth.read_text()) == arena

    # A scenario without an arena leaves no positions of an earlier one behind.
    (tmp_path / '.runtime/scenario.json').write_text('unchanged')
    assert launch().returncode == 0
    assert not truth.exists()


@pytest.mark.parametrize('output', ['', 'sourced my overlay\n', 'edra-marker-pose: {}\n'])
def test_a_sim_preflight_without_a_run_record_stops_startup(launch, tmp_path, output):
    result = launch(extra_env={'SIM_RECORD': output})
    assert result.returncode == 2 and not (tmp_path / 'sim_started').exists()
    assert result.stderr.endswith(
        'The simulator image is older than tools/demo: its check returned no edra-record. '
        'Run tools/demo build --sim, or use the image of this release.\n'
    )
    assert 'Traceback' not in result.stderr


def test_other_output_of_the_core_preflight_does_not_stop_startup(launch, tmp_path):
    result = launch(output=f'sourced my overlay\n{VALID}\n')
    assert result.returncode == 0 and 'sourced my overlay' in result.stderr, result.stderr
    assert json.loads((tmp_path / '.runtime/scenario.json').read_text()) == json.loads(VALID)


@pytest.mark.parametrize('sourced', [False, True])
def test_scenario_resolves_on_a_host_without_ros_but_not_with_an_incomplete_one(sourced):
    ros = ('PYTHONPATH', 'AMENT_PREFIX_PATH', 'ROS_DISTRO')
    env = {key: value for key, value in os.environ.items() if key not in ros}
    if sourced:
        env['ROS_DISTRO'] = 'lyrical'
    result = subprocess.run(
        ['python3', ROOT / 'tools/scenario.py', 'x500'], capture_output=True, text=True, env=env, cwd=ROOT
    )
    if sourced:
        assert result.returncode == 2 and result.stdout == ''
        assert 'launch.file: cannot check it, this ROS installation is incomplete' in result.stderr
        return
    assert result.returncode == 0, result.stderr
    assert json.loads(result.stdout)['name'] == 'x500'
    assert 'launch file was not checked' in result.stderr and 'Traceback' not in result.stderr


@pytest.mark.parametrize('output', ['', 'junk', '{}', '[]', 'null', VALID + 'junk'])
def test_invalid_preflight_does_not_restart(launch, output):
    result = launch(output=output)
    assert result.returncode == 2
    assert 'Invalid scenario JSON' in result.stderr


def test_failed_preflight_preserves_exit_code(launch):
    assert launch(output='partial', rc=37).returncode == 37


@pytest.mark.parametrize('missing', ['core', 'sim'])
def test_missing_dev_build_precedes_both_preflight_phases(launch, tmp_path, missing):
    for service in ('core', 'sim'):
        (tmp_path / f'install-{service}').mkdir()
        if service != missing:
            (tmp_path / f'install-{service}/setup.bash').touch()
    result = launch('--dev', rc=37, extra_env={'SIM_PREFLIGHT_RC': '39'})
    assert result.returncode == 2
    assert 'Run tools/demo dev-build before starting --dev' in result.stderr
    assert not (tmp_path / 'calls').exists()

    (tmp_path / f'install-{missing}/setup.bash').touch()
    ok = launch('--dev', vendors=('0x8086',))
    assert ok.returncode == 0, ok.stderr
    calls = (tmp_path / 'calls').read_text()
    assert (
        calls.index('/workspace/tools/scenario.py')
        < calls.index('/workspace/tools/prepare_sim.py --check')
        < calls.index(' ps ')
        < calls.index('--cancel')
        < calls.index(' down ')
    )


def test_foreign_edra_guard_scopes_to_edra_warns_on_restart_and_blocks_project_collision(launch, tmp_path):
    result = launch(
        vendors=('0x10de',),
        docker_ps_stack='foreign-sim\nforeign-core',
        docker_inspect='edra-ref-other|/other/same/repository',
    )
    assert result.returncode == 0, result.stderr
    assert (
        'Another checkout runs reference containers (simulator, tests or build) from /other/same/repository; both share this computer.'
        in result.stderr
    )
    calls = (tmp_path / 'calls').read_text()
    assert 'label=reference.stack=edra-reference' in calls
    assert 'label=com.docker.compose.service=reference --filter label=reference.trial_id' in calls
    assert 'label=com.docker.compose.service=sim' not in calls
    assert 'label=com.docker.compose.service=core' not in calls
    assert '--cancel' in calls
    assert ' down ' in calls
    assert 'up -d --no-build sim core' in calls

    # Colliding COMPOSE_PROJECT_NAME from a different working directory also blocks restart before teardown.
    (tmp_path / 'calls').unlink()
    (tmp_path / '.runtime/scenario.json').write_text('unchanged')
    result_proj = launch(
        vendors=('0x10de',),
        docker_inspect='edra-reference|colliding|core|/other/same/repository',
        extra_env={'COMPOSE_PROJECT_NAME': 'colliding'},
    )
    assert result_proj.returncode == 2
    assert 'Another checkout owns' in result_proj.stderr
    calls_proj = (tmp_path / 'calls').read_text()
    assert '--cancel' not in calls_proj
    assert ' down ' not in calls_proj
    assert ' ps -a -q sim core' in calls_proj


@pytest.mark.parametrize(
    'inspect_env',
    [
        {'STUB_INSPECT_SET': '1', 'STUB_DOCKER_INSPECT': 'edra-reference|proj|core|'},
        {'STUB_INSPECT_SET': '1', 'STUB_DOCKER_INSPECT': 'edra-reference|proj|core|/other/checkout'},
        {'STUB_INSPECT_RC': '1'},
    ],
)
def test_project_ownership_blocks_restart_and_down_on_stopped_foreign_or_inspect_failure(
    tmp_path, monkeypatch, inspect_env
):
    tools = tmp_path / 'tools'
    tools.mkdir()
    _install_launcher(tools)
    docker = tools / 'docker'
    docker.write_text("""#!/usr/bin/env bash
echo "$*" >> calls
case " $* " in
  *" compose "*" ps -a -q sim core"*) echo "stopped-foreign-cid";;
  *" compose "*" ps "*) echo "";;
  *" inspect "*)
    if [[ "${STUB_INSPECT_RC:-0}" != "0" ]]; then
      exit "$STUB_INSPECT_RC"
    fi
    printf '%s\n' "${STUB_DOCKER_INSPECT:-}"
    ;;
  *"/prepare_sim.py "*) echo "edra-record: $PREFLIGHT"; exit 0;;
  *" run "*) echo -n "$PREFLIGHT"; exit 0;;
esac
""")
    docker.chmod(0o755)
    monkeypatch.setenv('PATH', f'{tools}:{os.environ["PATH"]}')
    monkeypatch.setenv('REFERENCE_DRI_DIR', str(tmp_path / 'dri'))
    monkeypatch.setenv('REFERENCE_DRM_SYSFS_DIR', str(tmp_path / 'drm'))
    (tmp_path / '.runtime').mkdir()
    base_env = os.environ | {'PREFLIGHT': VALID, 'COMPOSE_PROJECT_NAME': 'proj'} | inspect_env

    res_restart = subprocess.run(
        [tools / 'demo', 'up', '--restart', '--software'], capture_output=True, text=True, env=base_env
    )
    assert res_restart.returncode == 2
    restart_calls = (tmp_path / 'calls').read_text()
    assert 'ps -a -q sim core' in restart_calls
    assert '--cancel' not in restart_calls
    assert ' down' not in restart_calls

    (tmp_path / 'calls').unlink()
    res_down = subprocess.run([tools / 'demo', 'down'], capture_output=True, text=True, env=base_env)
    assert res_down.returncode == 2
    down_calls = (tmp_path / 'calls').read_text()
    assert 'ps -a -q sim core' in down_calls
    assert ' down' not in down_calls


@pytest.mark.parametrize('fail_mode', ['stack', 'legacy', 'both'])
def test_foreign_edra_enumeration_fails_closed(tmp_path, monkeypatch, fail_mode):
    tools = tmp_path / 'tools'
    tools.mkdir()
    _install_launcher(tools)
    docker = tools / 'docker'
    docker.write_text("""#!/usr/bin/env bash
echo "$*" >> calls
case " $* " in
  *" ps "*reference.stack=edra-reference*)
    if [[ "$FAIL_MODE" == stack || "$FAIL_MODE" == both ]]; then exit 1; fi
    exit 0
    ;;
  *" ps "*com.docker.compose.service=reference*)
    if [[ "$FAIL_MODE" == legacy || "$FAIL_MODE" == both ]]; then exit 1; fi
    exit 0
    ;;
  *"/prepare_sim.py "*) echo "edra-record: $PREFLIGHT"; exit 0;;
  *" run "*) echo -n "$PREFLIGHT"; exit 0;;
esac
""")
    docker.chmod(0o755)
    monkeypatch.setenv('PATH', f'{tools}:{os.environ["PATH"]}')
    monkeypatch.setenv('REFERENCE_DRI_DIR', str(tmp_path / 'dri'))
    monkeypatch.setenv('REFERENCE_DRM_SYSFS_DIR', str(tmp_path / 'drm'))
    (tmp_path / '.runtime').mkdir()
    env = os.environ | {'PREFLIGHT': VALID, 'FAIL_MODE': fail_mode}
    res = subprocess.run([tools / 'demo', 'up', '--restart', '--software'], capture_output=True, text=True, env=env)
    assert res.returncode == 2
    calls = (tmp_path / 'calls').read_text()
    assert '--cancel' not in calls
    assert ' down' not in calls
    assert ' up ' not in calls


def test_ordinary_startup_and_orphan_cleanup_verify_ownership(tmp_path, monkeypatch):
    tools = tmp_path / 'tools'
    tools.mkdir()
    _install_launcher(tools)
    docker = tools / 'docker'
    docker.write_text("""#!/usr/bin/env bash
echo "$*" >> calls
case " $* " in
  *" compose "*" ps -a -q sim core"*) echo "${STUB_PS_ALL:-}";;
  *" compose "*" ps -q sim core"*)
    if [[ "${STUB_PS_RUNNING_RC:-0}" != "0" ]]; then exit "$STUB_PS_RUNNING_RC"; fi
    echo "${STUB_PS_RUNNING:-}"
    ;;
  *" ps -a -q --filter label=com.docker.compose.project="*) echo "${STUB_PROJECT_PS:-}";;
  *" inspect "*)
    printf '%s\n' "${STUB_DOCKER_INSPECT:-}"
    ;;
  *"/prepare_sim.py "*) echo "edra-record: $PREFLIGHT"; exit 0;;
  *" run "*) echo -n "$PREFLIGHT"; exit 0;;
esac
""")
    docker.chmod(0o755)
    monkeypatch.setenv('PATH', f'{tools}:{os.environ["PATH"]}')
    monkeypatch.setenv('REFERENCE_DRI_DIR', str(tmp_path / 'dri'))
    monkeypatch.setenv('REFERENCE_DRM_SYSFS_DIR', str(tmp_path / 'drm'))
    (tmp_path / '.runtime').mkdir()
    base_env = os.environ | {'PREFLIGHT': VALID, 'COMPOSE_PROJECT_NAME': 'proj'}

    # 1. Ordinary startup (no --restart) is blocked by a stopped foreign core container.
    res_stopped = subprocess.run(
        [tools / 'demo', 'up', '--software'],
        capture_output=True,
        text=True,
        env=base_env
        | {
            'STUB_PS_ALL': 'stopped-foreign-cid',
            'STUB_DOCKER_INSPECT': 'edra-reference|proj|core|/other/checkout',
        },
    )
    assert res_stopped.returncode == 2
    assert ' up ' not in (tmp_path / 'calls').read_text()

    # 2. Ordinary startup fails closed if compose ps -q sim core exits non-zero.
    (tmp_path / 'calls').unlink()
    res_ps_fail = subprocess.run(
        [tools / 'demo', 'up', '--software'],
        capture_output=True,
        text=True,
        env=base_env | {'STUB_PS_RUNNING_RC': '1'},
    )
    assert res_ps_fail.returncode == 2
    assert ' up ' not in (tmp_path / 'calls').read_text()

    # 3. Unrelated orphan sharing COMPOSE_PROJECT_NAME blocks down, down --remove-orphans, and up.
    orphan_env = base_env | {
        'STUB_PROJECT_PS': 'orphan-cid',
        'STUB_DOCKER_INSPECT': 'other-stack|proj|db|/other/app',
    }
    for cmd in (['down'], ['down', '--remove-orphans'], ['up', '--software']):
        (tmp_path / 'calls').unlink(missing_ok=True)
        res_orphan = subprocess.run([tools / 'demo', *cmd], capture_output=True, text=True, env=orphan_env)
        assert res_orphan.returncode == 2, (
            f'expected exit 2 for {cmd}, got {res_orphan.returncode}: {res_orphan.stderr}'
        )
        recorded = (tmp_path / 'calls').read_text() if (tmp_path / 'calls').exists() else ''
        assert ' down' not in recorded
        assert ' up ' not in recorded

    # 4. --remove-orphans (all spellings) is rejected even when no containers exist;
    #    COMPOSE_REMOVE_ORPHANS env override is forced to false.
    for ro_flag in ('--remove-orphans', '--remove-orphans=true', '--remove-orphans=1'):
        (tmp_path / 'calls').unlink(missing_ok=True)
        res_ro = subprocess.run([tools / 'demo', 'down', ro_flag], capture_output=True, text=True, env=base_env)
        assert res_ro.returncode == 2, f'expected exit 2 for {ro_flag}, got {res_ro.returncode}'
        assert not (tmp_path / 'calls').exists()

    env_log = tmp_path / 'compose_env'
    docker.write_text("""#!/usr/bin/env bash
if [[ "$1 $2" == "image inspect" ]]; then echo "$STUB_IMAGE"; exit 0; fi
echo "$*" >> calls
echo "COMPOSE_REMOVE_ORPHANS=${COMPOSE_REMOVE_ORPHANS:-UNSET}" >> compose_env
case " $* " in
  *" compose "*" ps -a -q sim core"*) echo "";;
  *" compose "*" ps --services "*) echo core; echo sim;;
  *" compose "*" ps -q sim core"*) echo "";;
  *" ps -a -q --filter label=com.docker.compose.project="*) echo "";;
  *"/prepare_sim.py "*) echo "edra-record: $PREFLIGHT"; exit 0;;
  *" run "*) echo -n "$PREFLIGHT"; exit 0;;
esac
""")
    docker.chmod(0o755)
    for cmd in (['down'], ['up', '--restart', '--software']):
        env_log.unlink(missing_ok=True)
        res_env = subprocess.run(
            [tools / 'demo', *cmd],
            capture_output=True,
            text=True,
            env=base_env | {'COMPOSE_REMOVE_ORPHANS': 'true'},
        )
        assert res_env.returncode == 0, res_env.stderr
        assert set(env_log.read_text().splitlines()) == {'COMPOSE_REMOVE_ORPHANS=false'}


def test_restart_core_restores_launch_metadata_and_verifies_ownership(tmp_path, monkeypatch):
    tools = tmp_path / 'tools'
    tools.mkdir()
    _install_launcher(tools)
    docker = tools / 'docker'
    docker.write_text("""#!/usr/bin/env bash
echo "$*" >> calls
case " $* " in
  *" compose "*" ps -a -q sim core"*) echo "${STUB_PS_BOTH-cid-core}";;
  *" compose "*" ps -a -q core"*) echo "${STUB_PS_CORE-cid-core}";;
  *" inspect "*)
    printf '%s\n' "${STUB_DOCKER_INSPECT:-edra-reference|${COMPOSE_PROJECT_NAME}|core|$(pwd -P)}"
    ;;
esac
""")
    docker.chmod(0o755)
    monkeypatch.setenv('PATH', f'{tools}:{os.environ["PATH"]}')
    runtime = tmp_path / '.runtime'
    runtime.mkdir()
    (runtime / 'launch.json').write_text(
        json.dumps(
            {
                'project_name': 'edra-ref-recorded',
                'core_image': 'reference-core:recorded',
                'sim_image': 'reference-sim:recorded',
                'overlays': ['compose.software.yaml'],
            }
        )
    )

    res = subprocess.run([tools / 'demo', 'restart-core'], capture_output=True, text=True)
    assert res.returncode == 0, res.stderr
    calls = (tmp_path / 'calls').read_text().splitlines()
    assert calls[-1] == f'{_compose(tmp_path)} -f {tmp_path}/compose.software.yaml restart --no-deps core'

    # Foreign ownership blocks restart-core.
    (tmp_path / 'calls').unlink()
    bad_owner = subprocess.run(
        [tools / 'demo', 'restart-core'],
        capture_output=True,
        text=True,
        env=os.environ | {'STUB_DOCKER_INSPECT': 'edra-reference|edra-ref-recorded|core|/other/checkout'},
    )
    assert bad_owner.returncode == 2
    assert 'restart --no-deps core' not in (tmp_path / 'calls').read_text()

    # Missing core container returns exit 2.
    (tmp_path / 'calls').unlink()
    missing_core = subprocess.run(
        [tools / 'demo', 'restart-core'],
        capture_output=True,
        text=True,
        env=os.environ | {'STUB_PS_CORE': ''},
    )
    assert missing_core.returncode == 2
    assert 'No core container exists' in missing_core.stderr


def test_build_targets_core_sim_and_default(tmp_path, monkeypatch):
    tools = tmp_path / 'tools'
    tools.mkdir()
    _install_launcher(tools)
    docker = tools / 'docker'
    docker.write_text('#!/usr/bin/env bash\necho "$*" >> calls\n')
    docker.chmod(0o755)
    monkeypatch.setenv('PATH', f'{tools}:{os.environ["PATH"]}')

    for args, expected in [
        ([], f'{_compose(tmp_path)} -f {tmp_path}/compose.build.yaml build core sim'),
        (['--core'], f'{_compose(tmp_path)} -f {tmp_path}/compose.build.yaml build core'),
        (['--sim'], f'{_compose(tmp_path)} -f {tmp_path}/compose.build.yaml build sim'),
        (['--no-cache', 'core'], f'{_compose(tmp_path)} -f {tmp_path}/compose.build.yaml build --no-cache core'),
    ]:
        (tmp_path / 'calls').unlink(missing_ok=True)
        res = subprocess.run([tools / 'demo', 'build', *args], capture_output=True, text=True, check=True)
        assert res.returncode == 0
        assert (tmp_path / 'calls').read_text().strip() == expected


def _write_pkg_stub(root: Path, rel_path: str, name: str, service: str) -> None:
    manifest = root / rel_path / 'package.xml'
    manifest.parent.mkdir(parents=True, exist_ok=True)
    manifest.write_text(
        f'<?xml version="1.0"?>\n<package format="3"><name>{name}</name>'
        f'<export><build_type>ament_cmake</build_type><edra_service>{service}</edra_service></export></package>\n',
        encoding='utf-8',
    )


def test_dev_build_isolates_core_and_sim_overlays(tmp_path, monkeypatch):
    tools = tmp_path / 'tools'
    tools.mkdir()
    _install_launcher(tools)
    for name in (
        'flight_interfaces',
        'mission_executor',
        'downstream_example',
        'px4_flight_adapter',
        'reference_missions',
        'camera_tools',
        'aruco_perception',
    ):
        _write_pkg_stub(tmp_path, f'src/{name}', name, 'core')
    for name in ('reference_sim', 'reference_bringup'):
        _write_pkg_stub(tmp_path, f'src/{name}', name, 'sim')
    _write_pkg_stub(tmp_path, 'src/sim/extra_worlds', 'extra_worlds', 'sim')
    docker = tools / 'docker'
    docker.write_text(
        '#!/usr/bin/env bash\nif [[ "$1 $2" == "image inspect" ]]; then echo "$STUB_IMAGE"; exit 0; fi\nif [[ "$1" != ps ]]; then echo "$*" >> calls; fi\n'
    )
    docker.chmod(0o755)
    monkeypatch.setenv('PATH', f'{tools}:{os.environ["PATH"]}')

    res = subprocess.run([tools / 'demo', 'dev-build'], capture_output=True, text=True, check=True)
    assert res.returncode == 0
    calls = (tmp_path / 'calls').read_text().splitlines()
    assert len(calls) == 2
    assert 'run --rm -T --no-deps --entrypoint bash core /opt/reference/tools/inside.sh' in calls[0]
    assert '--log-base log-core build --base-paths ' in calls[0]
    assert 'src/flight_interfaces' in calls[0]
    assert 'src/reference_sim' not in calls[0]
    assert '--install-base install-core' in calls[0] and 'px4_flight_adapter' in calls[0]
    assert 'reference_sim' not in calls[0]
    assert 'run --rm -T --no-deps --entrypoint bash sim /opt/reference/tools/inside.sh' in calls[1]
    assert (
        '--log-base log-sim build --base-paths src/sim/extra_worlds src/reference_bringup src/reference_sim '
        in calls[1]
    )
    assert '--packages-select extra_worlds reference_bringup reference_sim' in calls[1]
    assert 'src/px4_flight_adapter' not in calls[1]
    assert '--install-base install-sim' in calls[1]
    assert 'px4_flight_adapter' not in calls[1]
    assert (tmp_path / 'install-core').is_dir() and (tmp_path / 'install-sim').is_dir()

    # --packages-skip keeps per-service base-paths so sim packages stay invisible to core.
    (tmp_path / 'calls').unlink()
    skip_res = subprocess.run(
        [tools / 'demo', 'dev-build', '--core', '--packages-skip', 'camera_tools'],
        capture_output=True,
        text=True,
        check=True,
    )
    assert skip_res.returncode == 0
    skip_calls = (tmp_path / 'calls').read_text().splitlines()
    assert len(skip_calls) == 1
    assert '--log-base log-core build --base-paths ' in skip_calls[0]
    assert 'src/flight_interfaces' in skip_calls[0]
    assert 'src/reference_sim' not in skip_calls[0]
    assert '--packages-skip camera_tools' in skip_calls[0]

    # Even a new nested <edra_service>sim</edra_service> package infers sim only.
    (tmp_path / 'calls').unlink()
    sim_res = subprocess.run(
        [tools / 'demo', 'dev-build', '--packages-select=extra_worlds'], capture_output=True, text=True, check=True
    )
    assert sim_res.returncode == 0
    sim_calls = (tmp_path / 'calls').read_text().splitlines()
    assert len(sim_calls) == 1
    assert 'bash sim /opt/reference/tools/inside.sh' in sim_calls[0]
    assert (
        '--log-base log-sim build --base-paths src/sim/extra_worlds src/reference_bringup src/reference_sim '
        in sim_calls[0]
    )
    assert '--packages-select=extra_worlds' in sim_calls[0]

    # Unknown and cross-service filters fail closed with exit 2.
    for bad_args in [
        ['--packages-select', 'does_not_exist'],
        ['--core', '--packages-skip', 'reference_sim'],
        ['--sim', '--packages-up-to=px4_flight_adapter'],
        ['--packages-select', 'px4_flight_adapter', 'reference_sim'],
        ['--core', '--sim', '--packages-select', 'camera_tools'],
    ]:
        bad_res = subprocess.run([tools / 'demo', 'dev-build', *bad_args], capture_output=True, text=True)
        assert bad_res.returncode == 2, f'expected exit 2 for {bad_args}, got {bad_res.returncode}: {bad_res.stderr}'


def test_dev_build_handles_core_only_checkout_and_whitespace_paths(tmp_path, monkeypatch):
    tools = tmp_path / 'tools'
    tools.mkdir()
    _install_launcher(tools)
    _write_pkg_stub(tmp_path, 'src/my group/core_pkg', 'core_pkg', 'core')
    docker = tools / 'docker'
    docker.write_text(
        '#!/usr/bin/env bash\nif [[ "$1 $2" == "image inspect" ]]; then echo "$STUB_IMAGE"; exit 0; fi\nprintf "%s\\0" "$@" >> calls.nul\nprintf "\\n---\\n" >> calls.nul\n'
    )
    docker.chmod(0o755)
    monkeypatch.setenv('PATH', f'{tools}:{os.environ["PATH"]}')

    res = subprocess.run([tools / 'demo', 'dev-build'], capture_output=True, text=True)
    assert res.returncode == 0, res.stderr
    argv = [tok.decode('utf-8') for tok in (tmp_path / 'calls.nul').read_bytes().split(b'\0') if tok]
    assert 'src/my group/core_pkg' in argv
    assert 'src/my' not in argv and 'group/core_pkg' not in argv

    bad_sim = subprocess.run([tools / 'demo', 'dev-build', '--sim'], capture_output=True, text=True)
    assert bad_sim.returncode == 2
    assert 'no sim packages discovered' in bad_sim.stderr


def test_test_routing_supports_filtered_cross_suite_dev_and_rejects_conflicts(tmp_path, monkeypatch):
    tools = tmp_path / 'tools'
    tools.mkdir()
    _install_launcher(tools)
    docker = tools / 'docker'
    docker.write_text("""#!/usr/bin/env bash
if [[ "$1 $2" == "image inspect" ]]; then echo "$STUB_IMAGE"; exit 0; fi
echo "$*" >> calls
case " $* " in
  *" compose "*" ps "*) echo ""; exit 0;;
  *" -m core "*) exit "${CORE_RC:-0}";;
  *" -m sim "*) exit "${SIM_RC:-0}";;
  *" -m repo "*) exit "${REPO_RC:-0}";;
esac
exit 0
""")
    docker.chmod(0o755)
    monkeypatch.setenv('PATH', f'{tools}:{os.environ["PATH"]}')

    # 1. Filtered cross-suite -k runs core, sim, and repo, succeeding when only repo matches (core/sim return exit 5).
    res = subprocess.run(
        [tools / 'demo', 'test', '--all', '-k', 'test_dri_on_supported_host'],
        capture_output=True,
        text=True,
        env=os.environ | {'CORE_RC': '5', 'SIM_RC': '5', 'REPO_RC': '0'},
    )
    assert res.returncode == 0, res.stderr
    calls = (tmp_path / 'calls').read_text()
    assert (
        'bash core /opt/reference/tools/inside.sh python3 -m pytest -q -o cache_dir=/tmp/pytest-cache -m core /opt/reference/tests -k test_dri_on_supported_host'
        in calls
    )
    assert (
        'bash sim /opt/reference/tools/inside.sh python3 -m pytest -q -o cache_dir=/tmp/pytest-cache -m sim /opt/reference/tests -k test_dri_on_supported_host'
        in calls
    )
    assert (
        '/workspace:ro --entrypoint bash core /opt/reference/tools/inside.sh python3 -m pytest -q -o cache_dir=/tmp/pytest-cache -m repo /workspace/tests -k test_dri_on_supported_host'
        in calls
    )

    # 2. All three suites returning exit 5 preserves exit 5.
    res_none = subprocess.run(
        [tools / 'demo', 'test', '-k', 'nonexistent'],
        capture_output=True,
        text=True,
        env=os.environ | {'CORE_RC': '5', 'SIM_RC': '5', 'REPO_RC': '5'},
    )
    assert res_none.returncode == 5

    # Exit 5 means the same with and without filters. Keep other pytest options intact.
    for args in ([], ['--all'], ['--lf'], ['--log-disable', 'tools'], ['--capture', 'sys']):
        (tmp_path / 'calls').unlink()
        result = subprocess.run(
            [tools / 'demo', 'test', *args], capture_output=True, text=True, env=os.environ | {'SIM_RC': '5'}
        )
        assert result.returncode == 0, result.stderr
        if args and args != ['--all']:
            assert (tmp_path / 'calls').read_text().count(' '.join(args)) == 3

    # 2c. --dev rewrites /opt/reference/... selector to /workspace/...;
    #     -- preserves delimiter before -k; -m=repo works cleanly.
    (tmp_path / 'calls').unlink()
    res_rewrite = subprocess.run(
        [tools / 'demo', 'test', '--dev', '/opt/reference/tests/platform/test_benchmark.py'],
        capture_output=True,
        text=True,
        env=os.environ | {'CORE_RC': '5', 'SIM_RC': '0', 'REPO_RC': '5'},
    )
    assert res_rewrite.returncode == 0, res_rewrite.stderr
    rw_calls = (tmp_path / 'calls').read_text()
    assert '/workspace/tests/platform/test_benchmark.py' in rw_calls
    assert '/opt/reference/tests/platform/test_benchmark.py' not in rw_calls

    (tmp_path / 'calls').unlink()
    res_dd = subprocess.run(
        [tools / 'demo', 'test', '--', '-k', 'abc'],
        capture_output=True,
        text=True,
        env=os.environ | {'CORE_RC': '5', 'SIM_RC': '5', 'REPO_RC': '0'},
    )
    assert res_dd.returncode == 0, res_dd.stderr
    assert ' -- -k abc' in (tmp_path / 'calls').read_text()

    # 2d. Positional node ID rewrites to container root and omits bare tests directory;
    #     verify actual pytest collection returns exactly 1 test (not 39).
    selector = 'tests/repo/test_demo_cli.py::test_restart_core_restores_launch_metadata_and_verifies_ownership'
    rewritten_repo = f'/workspace/{selector}'
    for cmd_args in (['test', selector], ['test', '-m', 'repo', selector], ['test', '-m=repo', selector]):
        (tmp_path / 'calls').unlink()
        res_sel = subprocess.run(
            [tools / 'demo', *cmd_args],
            capture_output=True,
            text=True,
            env=os.environ | {'CORE_RC': '5', 'SIM_RC': '5', 'REPO_RC': '0'},
        )
        assert res_sel.returncode == 0, res_sel.stderr
        repo_lines = [line for line in (tmp_path / 'calls').read_text().splitlines() if '/workspace:ro' in line]
        assert len(repo_lines) == 1
        tokens = repo_lines[0].split()
        assert rewritten_repo in tokens
        assert '/workspace/tests' not in tokens
        if cmd_args[1] == '-m=repo':
            assert '-m repo' in repo_lines[0]

    # Real pytest collection check on the exact node ID args emitted by tools/demo.
    import sys

    real_args = [tok.replace('/workspace/', f'{ROOT}/') for tok in tokens[tokens.index(rewritten_repo) :]]
    collect_out = subprocess.check_output(
        [sys.executable, '-m', 'pytest', '--collect-only', '-q', '-o', 'cache_dir=/tmp/pytest-cache', *real_args],
        cwd=ROOT,
        text=True,
    )
    collected = [
        line.strip() for line in collect_out.splitlines() if line.strip().startswith('tests/') and '::' in line
    ]
    assert collected == [selector]

    # 3. Conflicting or ambiguous marker expressions are rejected; single-suite unknown markers route cleanly.
    res_conflict = subprocess.run([tools / 'demo', 'test', '--all', '-m', 'sim'], capture_output=True, text=True)
    assert res_conflict.returncode == 2
    assert 'Cannot combine --all with -m' in res_conflict.stderr
    for bad_expr in ('not sim', 'not (sim)', 'not(core)', 'core or sim', 'core or (sim and parametrize)', 'slow'):
        assert subprocess.run([tools / 'demo', 'test', '-m', bad_expr], capture_output=True, text=True).returncode == 2
    assert (
        subprocess.run([tools / 'demo', 'test', '-m', 'core', '-m', 'sim'], capture_output=True, text=True).returncode
        == 2
    )
    (tmp_path / 'calls').unlink()
    res_param = subprocess.run(
        [tools / 'demo', 'test', '-m', 'repo and parametrize'],
        capture_output=True,
        text=True,
        env=os.environ | {'REPO_RC': '0'},
    )
    assert res_param.returncode == 0, res_param.stderr
    assert '/workspace:ro' in (tmp_path / 'calls').read_text()

    # 4. --platform-only rejects indirect selector expansion and unknown bare positional arguments.
    (tmp_path / 'selectors.txt').write_text('tests/reference/test_reference_scenarios.py\n')
    for bad_plat in (
        ['--platform-only', '@selectors.txt'],
        ['--platform-only', '-k', '@selectors.txt'],
        ['--platform-only', '--junit-xml', '@selectors.txt'],
        ['--platform-only', '--pyargs'],
        ['--platform-only', '--pyargs=tests.reference'],
    ):
        res_bp = subprocess.run([tools / 'demo', 'test', *bad_plat], capture_output=True, text=True)
        assert res_bp.returncode == 2, f'expected exit 2 for {bad_plat}, got {res_bp.returncode}: {res_bp.stderr}'

    # 4. --dev adds compose.dev.yaml and targets /workspace/tests without forwarding --dev to pytest.
    (tmp_path / 'calls').unlink()
    subprocess.run([tools / 'demo', 'test', '--dev', '-m', 'core'], capture_output=True, text=True, check=True)
    dev_calls = (tmp_path / 'calls').read_text()
    assert f'-f {tmp_path}/compose.dev.yaml' in dev_calls
    assert '/workspace/tests -m core' in dev_calls
    assert '--dev' not in dev_calls


def test_test_routing_supports_platform_only_and_rejects_non_platform_selectors(tmp_path, monkeypatch):
    tools = tmp_path / 'tools'
    tools.mkdir()
    _install_launcher(tools)
    docker = tools / 'docker'
    docker.write_text(
        '#!/usr/bin/env bash\nif [[ "$1 $2" == "image inspect" ]]; then echo "$STUB_IMAGE"; exit 0; fi\necho "$*" >> calls\n'
    )
    docker.chmod(0o755)
    monkeypatch.setenv('PATH', f'{tools}:{os.environ["PATH"]}')

    # Cross-suite --platform-only selects tests/platform explicitly, never `-m "... and not reference"`.
    subprocess.run([tools / 'demo', 'test', '--platform-only'], capture_output=True, text=True, check=True)
    calls = (tmp_path / 'calls').read_text()
    assert 'not reference' not in calls
    assert '--platform-only' not in calls
    assert '-m core /opt/reference/tests/platform' in calls
    assert '-m sim /opt/reference/tests/platform' in calls
    assert '-m repo /workspace/tests/platform' in calls

    # --dev --platform-only with explicit suite targets /workspace/tests/platform.
    for suite in ('core', 'sim', 'repo'):
        (tmp_path / 'calls').unlink()
        subprocess.run(
            [tools / 'demo', 'test', '--dev', '--platform-only', '-m', suite],
            capture_output=True,
            text=True,
            check=True,
        )
        suite_calls = (tmp_path / 'calls').read_text()
        assert 'not reference' not in suite_calls
        assert f'/workspace/tests/platform -m {suite}' in suite_calls

    # Allowed selector inside tests/platform succeeds.
    (tmp_path / 'calls').unlink()
    subprocess.run(
        [tools / 'demo', 'test', '--platform-only', '-m', 'core', 'tests/platform/test_goals.py'],
        capture_output=True,
        text=True,
        check=True,
    )
    assert '/opt/reference/tests/platform/test_goals.py' in (tmp_path / 'calls').read_text()

    # Selectors outside tests/platform fail closed with exit 2.
    for bad_sel in ('tests/reference/test_aruco_geometry.py', 'tests/repo/test_demo_cli.py', 'tests'):
        (tmp_path / 'calls').unlink(missing_ok=True)
        bad = subprocess.run(
            [tools / 'demo', 'test', '--platform-only', bad_sel],
            capture_output=True,
            text=True,
        )
        assert bad.returncode == 2, (bad_sel, bad.stdout, bad.stderr)
        assert '--platform-only cannot be combined' in bad.stderr
        assert not (tmp_path / 'calls').exists()


def test_verify_shell_and_logs_dispatch_to_split_services(tmp_path, monkeypatch):
    tools = tmp_path / 'tools'
    tools.mkdir()
    _install_launcher(tools)
    docker = tools / 'docker'
    docker.write_text('#!/usr/bin/env bash\necho "$*" >> calls\n')
    docker.chmod(0o755)
    monkeypatch.setenv('PATH', f'{tools}:{os.environ["PATH"]}')

    subprocess.run([tools / 'demo', 'verify'], capture_output=True, text=True, check=True)
    calls = (tmp_path / 'calls').read_text().splitlines()
    exec_calls = [re.sub(r'mission-\w+$', 'TOKEN', c) for c in calls if ' exec ' in c]
    assert exec_calls == [
        f'{_compose(tmp_path)} exec -T sim bash /opt/reference/tools/inside.sh python3 /opt/reference/tools/verify.py --sim-only',
        f'{_compose(tmp_path)} exec -T core bash /opt/reference/tools/inside.sh python3 /opt/reference/tools/verify.py --core-only --launcher-token TOKEN',
    ]
    assert calls.index(f'{_compose(tmp_path)} ps -a -q sim core') < calls.index(exec_calls[0])

    (tmp_path / 'calls').unlink()
    for command, program in {'land': 'land_now', 'failsafe': 'failsafe'}.items():
        subprocess.run([tools / 'demo', command], capture_output=True, text=True, check=True)
        assert [c for c in (tmp_path / 'calls').read_text().splitlines() if ' exec ' in c] == [
            f'{_compose(tmp_path)} exec -T core bash /opt/reference/tools/inside.sh python3 /opt/reference/tools/{program}.py'
        ]
        (tmp_path / 'calls').unlink()

    subprocess.run([tools / 'demo', 'shell'], capture_output=True, text=True, check=True)
    subprocess.run([tools / 'demo', 'shell', 'sim'], capture_output=True, text=True, check=True)
    subprocess.run([tools / 'demo', 'logs', '--no-follow', '--no-color'], capture_output=True, text=True, check=True)
    shell_calls = (tmp_path / 'calls').read_text().splitlines()
    action_calls = [c for c in shell_calls if ' exec ' in c or ' logs ' in c]
    assert action_calls == [
        f'{_compose(tmp_path)} exec core bash /opt/reference/tools/inside.sh bash',
        f'{_compose(tmp_path)} exec sim bash /opt/reference/tools/inside.sh bash',
        f'{_compose(tmp_path)} logs --no-color',
    ]
    bad = subprocess.run([tools / 'demo', 'shell', 'bogus'], capture_output=True, text=True)
    assert bad.returncode == 2


def test_camera_checks_every_camera_and_fails_if_one_does(tmp_path, monkeypatch):
    tools = tmp_path / 'tools'
    tools.mkdir()
    _install_launcher(tools)
    docker = tools / 'docker'
    # Reads its input like the real one, which would swallow the list of cameras.
    docker.write_text('#!/usr/bin/env bash\necho "$*" >> calls\ncat > /dev/null\n[[ "$*" != *"--camera $BAD"* ]]\n')
    docker.chmod(0o755)
    monkeypatch.setenv('PATH', f'{tools}:{os.environ["PATH"]}')
    (tmp_path / '.runtime').mkdir()
    record = tmp_path / '.runtime/scenario.json'

    def run(cameras, bad='none'):
        (tmp_path / 'calls').unlink(missing_ok=True)
        record.write_text(json.dumps({'vehicle': {'cameras': cameras}}))
        command = [tools / 'demo', 'camera', '--seconds', '3']
        env = os.environ | {'BAD': bad}
        result = subprocess.run(command, capture_output=True, text=True, env=env, stdin=subprocess.DEVNULL)
        calls = (tmp_path / 'calls').read_text().splitlines()
        return result, [call.partition('camera_probe ')[2] for call in calls if 'camera_probe' in call]

    cameras = {'camera': {}, 'front': {'depth_topic': '/front/depth/image_raw'}}
    result, probes = run(cameras)
    assert result.returncode == 0 and probes == ['--camera camera --seconds 3', '--camera front --depth --seconds 3']
    result, probes = run(cameras, bad='camera')
    assert result.returncode == 1 and len(probes) == 2
    result, probes = run({})
    assert result.returncode == 0 and probes == [] and 'selected vehicle has no camera' in result.stdout


@pytest.mark.parametrize(
    'inspect_env',
    [
        {'STUB_INSPECT_SET': '1', 'STUB_DOCKER_INSPECT': 'edra-reference|proj|core|/other/checkout'},
        {'STUB_INSPECT_RC': '1'},
    ],
)
def test_exec_commands_refuse_foreign_ownership_and_inspect_failure(tmp_path, monkeypatch, inspect_env):
    tools = tmp_path / 'tools'
    tools.mkdir()
    _install_launcher(tools)
    shutil.copy2(ROOT / 'tools/measure.sh', tools)
    docker = tools / 'docker'
    docker.write_text("""#!/usr/bin/env bash
echo "$*" >> calls
case " $* " in
  *" compose "*" ps -a -q sim core"*) echo "foreign-cid";;
  *" ps -a -q --filter label=com.docker.compose.project="*) echo "foreign-cid";;
  *" inspect "*)
    if [[ "${STUB_INSPECT_RC:-0}" != "0" ]]; then exit "$STUB_INSPECT_RC"; fi
    printf '%s\n' "${STUB_DOCKER_INSPECT:-}"
    ;;
esac
""")
    docker.chmod(0o755)
    monkeypatch.setenv('PATH', f'{tools}:{os.environ["PATH"]}')
    (tmp_path / '.runtime').mkdir()
    (tmp_path / '.runtime/scenario.json').write_text(
        json.dumps({'vehicle': {'cameras': {'camera': {}}}, 'world': 'marker'})
    )
    env = os.environ | {'COMPOSE_PROJECT_NAME': 'proj'} | inspect_env

    for cmd in (
        [tools / 'demo', 'mission', '--cancel'],
        [tools / 'demo', 'verify'],
        [tools / 'demo', 'failsafe'],
        [tools / 'demo', 'land'],
        [tools / 'demo', 'aruco'],
        [tools / 'demo', 'camera-trace'],
        [tools / 'demo', 'shell', 'core'],
        [tools / 'demo', 'measure'],
        ['bash', tools / 'measure.sh'],
        [tools / 'demo', 'logs', '--no-follow'],
    ):
        (tmp_path / 'calls').unlink(missing_ok=True)
        res = subprocess.run(cmd, cwd=tmp_path, capture_output=True, text=True, env=env)
        assert res.returncode == 2, f'expected exit 2 for {cmd}, got {res.returncode}: {res.stderr}'
        recorded = (tmp_path / 'calls').read_text()
        assert ' exec ' not in recorded, f'{cmd} dispatched exec despite foreign ownership: {recorded}'
        assert not any(line.startswith('stats ') for line in recorded.splitlines()), (
            f'{cmd} dispatched docker stats despite foreign ownership: {recorded}'
        )
        assert ' logs ' not in recorded, f'{cmd} dispatched logs despite foreign ownership: {recorded}'


def test_gui_defers_xauth_until_after_help_and_startup_lock(tmp_path, monkeypatch):
    import fcntl

    tools = tmp_path / 'tools'
    tools.mkdir()
    _install_launcher(tools)
    docker = tools / 'docker'
    docker.write_text('#!/usr/bin/env bash\necho "$*" >> calls\n')
    docker.chmod(0o755)
    xauth = tools / 'xauth'
    xauth.write_text('#!/usr/bin/env bash\necho "$*" >> xauth_calls\nexit 99\n')
    xauth.chmod(0o755)
    monkeypatch.setenv('PATH', f'{tools}:{os.environ["PATH"]}')
    env = {k: v for k, v in os.environ.items() if k != 'DISPLAY'}
    runtime = tmp_path / '.runtime'
    runtime.mkdir()

    # --help succeeds without DISPLAY/xauth and does not touch .runtime/xauth.
    help_res = subprocess.run([tools / 'demo', 'gui', '--help'], capture_output=True, text=True, env=env)
    assert help_res.returncode == 0, help_res.stderr
    assert not (tmp_path / 'xauth_calls').exists()
    assert not (runtime / 'xauth').exists()
    calls = (tmp_path / 'calls').read_text().splitlines()
    assert len(calls) == 1 and 'compose.gui.yaml' not in calls[0]

    # A held startup lock fails before xauth mutates .runtime/xauth.
    xauth_file = runtime / 'xauth'
    xauth_file.write_text('sentinel\n')
    (tmp_path / 'calls').unlink()
    lock_fd = os.open(runtime, os.O_RDONLY)
    try:
        fcntl.flock(lock_fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        locked_res = subprocess.run(
            [tools / 'demo', 'gui', 'x500_down', '--software'],
            capture_output=True,
            text=True,
            env=env | {'DISPLAY': ':0'},
        )
    finally:
        os.close(lock_fd)
    assert locked_res.returncode == 2
    assert 'Another startup is in progress' in locked_res.stderr
    assert not (tmp_path / 'xauth_calls').exists()
    assert xauth_file.read_text() == 'sentinel\n'
    assert not (tmp_path / 'calls').exists()


@pytest.fixture
def saved_stack(tmp_path, monkeypatch):
    tools = tmp_path / 'tools'
    tools.mkdir()
    _install_launcher(tools)
    docker = tools / 'docker'
    docker.write_text("""#!/usr/bin/env bash
echo "$* | ${REFERENCE_CORE_IMAGE:-} ${REFERENCE_SIM_IMAGE:-}" >> calls
case " $* " in
  *" image inspect "*) echo "$STUB_IMAGE"; exit "${INSPECT_RC:-0}";;
  *" compose "*" down "*) touch teardown; exit "${DOWN_RC:-0}";;
  *" compose "*" ps -a -q sim core "*)
    if [[ -e teardown ]]; then
      echo "${REMAINING:-}"
      exit "${POST_PS_RC:-0}"
    fi
    echo "${RUNNING:-}"
    ;;
  *" compose "*" ps -q "*) echo "${RUNNING:-}"; exit "${LIVE_PS_RC:-0}";;
  *" inspect "*) echo "edra-reference|${COMPOSE_PROJECT_NAME}|core|${OWNER:-$PWD}";;
esac
""")
    docker.chmod(0o755)
    monkeypatch.setenv('PATH', f'{tools}:{os.environ["PATH"]}')
    for variable in ('COMPOSE_PROJECT_NAME', 'REFERENCE_CORE_IMAGE', 'REFERENCE_SIM_IMAGE'):
        monkeypatch.delenv(variable, raising=False)
    metadata = tmp_path / '.runtime/launch.json'
    metadata.parent.mkdir()
    metadata.write_text(
        json.dumps(
            {
                'project_name': 'recorded',
                'core_image': 'saved-core:test',
                'sim_image': 'saved-sim:test',
                'overlays': ['compose.dev.yaml', 'compose.software.yaml'],
            }
        )
    )

    def run(*args, **env):
        calls = tmp_path / 'calls'
        calls.write_text('')
        result = subprocess.run([tools / 'demo', *args], text=True, capture_output=True, env=os.environ | env)
        return result, calls.read_text()

    return metadata, run


@pytest.mark.parametrize(
    'env, expected_rc',
    [
        ({'DOWN_RC': '17'}, 17),
        ({'POST_PS_RC': '1'}, 2),
        ({'REMAINING': 'stopped-core'}, 0),
        ({'COMPOSE_PROJECT_NAME': 'different-project'}, 0),
    ],
)
def test_down_retains_metadata_unless_saved_stack_confirmed_removed(saved_stack, env, expected_rc):
    metadata, run = saved_stack
    saved = metadata.read_bytes()
    result, calls = run('down', '--timeout', '5', **env)
    assert result.returncode == expected_rc
    assert metadata.read_bytes() == saved
    assert ' down --timeout 5 ' in calls
    assert calls.count(' ps -a -q sim core ') == (1 if 'DOWN_RC' in env else 2)


def test_down_holds_startup_lock_before_reading_metadata(saved_stack):
    import fcntl

    metadata, run = saved_stack
    fd = os.open(metadata.parent, os.O_RDONLY)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        result, calls = run('down')
        assert result.returncode == 2 and 'Another startup' in result.stderr
        assert not calls and metadata.exists()
    finally:
        os.close(fd)


@pytest.mark.parametrize('clean_down', [False, True])
@pytest.mark.parametrize('override', [False, True])
def test_stopped_plain_test_uses_installed_suite_and_caller_images(saved_stack, clean_down, override):
    metadata, run = saved_stack
    if clean_down:
        result, calls = run('down', RUNNING='owned')
        assert result.returncode == 0, result.stderr
        assert calls.index('inspect ') < calls.index(' down ') < calls.rindex(' ps -a -q sim core ')
        assert not metadata.exists()
    env = {'REFERENCE_CORE_IMAGE': 'caller:core', 'REFERENCE_SIM_IMAGE': 'caller:sim'} if override else {}
    for suite in ('core', 'sim'):
        result, calls = run('test', '-m', suite, **env)
        assert result.returncode == 0, result.stderr
        assert '/workspace' not in calls and 'compose.dev.yaml' not in calls and 'compose.software.yaml' not in calls
        assert 'saved-' not in calls and ' run ' in calls and '/opt/reference/tests' in calls
        assert ('caller:core caller:sim' if override else 'reference-core:local reference-sim:local') in calls
    result, calls = run('test', '--dev', '-m', 'core')
    assert result.returncode == 0, result.stderr
    assert 'compose.dev.yaml' in calls and '/workspace/tests' in calls
    assert metadata.exists() == (not clean_down)


def test_live_test_restores_overlay_and_checks_ownership(saved_stack):
    metadata, run = saved_stack
    result, calls = run('test', '-m', 'core', RUNNING='owned')
    assert result.returncode == 0, result.stderr
    assert calls.index('inspect ') < calls.index(' exec ')
    assert f'compose.dev.yaml -f {metadata.parent.parent}/compose.software.yaml exec' in calls
    assert '/workspace/tests -m core | saved-core:test saved-sim:test' in calls

    result, calls = run('test', '-m', 'core', RUNNING='owned', COMPOSE_PROJECT_NAME='other-proj')
    assert result.returncode == 0, result.stderr
    assert calls.index('inspect ') < calls.index(' exec ')
    assert 'compose.dev.yaml' not in calls and 'saved-' not in calls
    assert '/opt/reference/tests -m core | reference-core:local reference-sim:local' in calls

    for env in ({'RUNNING': 'foreign', 'OWNER': '/elsewhere'}, {'LIVE_PS_RC': '1'}):
        result, calls = run('test', '-m', 'core', **env)
        assert result.returncode == 2
        assert ' exec ' not in calls and ' run ' not in calls


@pytest.fixture
def run_check(saved_stack, tmp_path):
    metadata, run = saved_stack
    metadata.write_text('invalid launch data')
    shutil.copytree(ROOT / 'docker/tools', tmp_path / 'docker/tools')
    shutil.copytree(
        ROOT / 'tools/edra_lint', tmp_path / 'tools/edra_lint', ignore=shutil.ignore_patterns('__pycache__')
    )
    for name in (
        'LICENSE',
        'tools/check.sh',
        'tools/yamlio.py',
        'tools/packages.py',
        'tools/install_ci_binaries.py',
        'pyproject.toml',
        '.clang-format',
        '.shellcheckrc',
    ):
        shutil.copy2(ROOT / name, tmp_path / name)

    def check(*args, cached=True):
        result, calls = run('check', *args, INSPECT_RC='0' if cached else '1')
        assert result.returncode == 0, result.stderr
        assert metadata.read_text() == 'invalid launch data'
        assert 'compose' not in calls
        return [line.partition(' | ')[0] for line in calls.splitlines()]

    return check


@pytest.mark.parametrize(('args', 'mode'), [((), 'ro'), (('--fix',), 'rw')])
def test_check_uses_isolated_tools_image_only_builds_on_miss(run_check, tmp_path, args, mode):
    inspect, build, run = run_check(*args, cached=False)
    tag = inspect.removeprefix('image inspect ')
    assert re.fullmatch('reference-tools:[0-9a-f]{12}', tag)
    assert build == f'build -f docker/tools/Dockerfile -t {tag} .'
    assert run == (
        f'run --rm --network none --read-only --tmpfs /tmp --user {os.getuid()}:{os.getgid()} '
        f'-e HOME=/tmp -e RUFF_CACHE_DIR=/tmp/ruff -v {tmp_path}:/src:{mode} -w /src {tag}' + (' --fix' if args else '')
    )
    assert run_check(*args) == [inspect, run]


def test_local_workspace_check_builds_tools_from_platform_and_mounts_project(run_check, tmp_path, monkeypatch):
    project = tmp_path / 'team workspace'
    project.mkdir()
    monkeypatch.setenv('EDRA_PROJECT_ROOT', str(project))
    inspect, build, run = run_check(cached=False)
    assert inspect.startswith('image inspect reference-tools:')
    assert build.startswith('build -f docker/tools/Dockerfile')
    assert f'-v {project}:/src:ro' in run
    assert run.endswith(' --workspace')


def test_check_hash_includes_paths_content_modes_but_ignores_bytecode(run_check, tmp_path):
    original = run_check()[0]
    folder = tmp_path / 'tools/edra_lint'
    (folder / '__pycache__').mkdir()
    (folder / '__pycache__/ignored').touch()
    (folder / 'ignored.pyc').touch()
    assert run_check('--fix')[0] == original
    source = folder / 'rules/extra.py'
    source.touch()
    added = run_check()[0]
    source.write_text('# changed')
    edited = run_check()[0]
    source.rename(folder / 'rules/renamed.py')
    renamed = run_check()[0]
    (tmp_path / 'tools/check.sh').chmod(0o644)
    assert len({original, added, edited, renamed, run_check()[0]}) == 5


@pytest.mark.parametrize('args', [('--bad',), ('--fix', '--fix'), ('--fix', 'file')])
def test_check_rejects_extra_arguments_before_docker(saved_stack, args):
    _, run = saved_stack
    result, calls = run('check', *args)
    assert result.returncode == 2
    assert not calls


@pytest.fixture
def consumer(tmp_path, monkeypatch):
    import platform_meta as pm

    platform = tmp_path / 'platform bundle'
    tools = platform / 'tools'
    tools.mkdir(parents=True)
    _install_launcher(tools)
    shutil.copy2(ROOT / 'tools/measure.sh', tools)
    project = tmp_path / 'consumer project'
    project.mkdir()
    (project / 'scenarios').mkdir()
    (project / 'models').mkdir()
    _write_pkg_stub(project, 'src/client', 'client', 'core')
    digest = 'sha256:' + 'c' * 64
    manifest = {
        'schema': 1,
        'version': 'v2',
        'release_id': 'v2+' + '2' * 40,
        'source': {'repo': 'org/repo', 'commit': '2' * 40},
        'images': {
            service: {
                'ref': f'ghcr.io/org/{service}@{digest}',
                'platforms': dict.fromkeys(['linux/amd64', 'linux/arm64'], digest),
            }
            for service in ('core', 'sim', 'tools')
        },
        'contract': {
            'ros_distro': 'lyrical',
            'python': '3.14',
            'scenario_schema': [2],
        },
        'px4_binary_sha256': 'e' * 64,
        'abi_packages': {
            'core': dict.fromkeys(pm.CORE_ABI_APT_PACKAGES, '1'),
            'sim': dict.fromkeys(pm.SIM_ABI_APT_PACKAGES, '1'),
        },
        'launcher': {'dir': 'tools', 'entry': 'demo'},
    }
    bundle = platform / 'platform.json'
    bundle.write_text(json.dumps(manifest))
    (project / '.edra-platform').write_text(f'ghcr.io/org/bundle@{digest}\n')
    for key in ('REFERENCE_CORE_IMAGE', 'REFERENCE_SIM_IMAGE', 'COMPOSE_PROJECT_NAME'):
        monkeypatch.delenv(key, raising=False)
    monkeypatch.setenv('EDRA_PROJECT_ROOT', str(project))
    monkeypatch.setenv('EDRA_PLATFORM_JSON', str(bundle))
    (platform / '.image-ref').write_text(f'ghcr.io/org/bundle@{digest}\n')
    monkeypatch.setenv('PATH', f'{tools}:{os.environ["PATH"]}')
    monkeypatch.setenv('PREFLIGHT', VALID)
    monkeypatch.setenv('RELEASE', manifest['release_id'])
    monkeypatch.setenv('BUNDLE_DIGEST', digest)
    docker = tools / 'docker'
    docker.write_text("""#!/usr/bin/env python3
import json, os, re, sys
from pathlib import Path
args = sys.argv[1:]
env = os.environ
with open('calls', 'a') as stream:
    print(json.dumps([args, {k: v for k, v in env.items() if k.startswith(('BUILDX_', 'EDRA_', 'REFERENCE_'))}]), file=stream)
if args[:2] == ['context', 'show']:
    print('rootless')
    sys.exit(0)
if args[0] == 'build':
    tag = args[args.index('-t') + 1]
    service = tag.split(':')[0].removeprefix('edra-workspace-')
    Path(service + '.recipe').write_text(sys.stdin.read())
    Path(tag).write_text(args[args.index('--label') + 1])
    sys.exit(int(env.get('BUILD_RC', 0)))
if args[0] == 'run' and 'rosdep' in args:
    # Stands in for rosdep: the images lack only these names.
    skip = args[args.index('--skip-keys') + 1].split()
    for mount in (args[i + 1] for i, arg in enumerate(args) if arg == '-v'):
        source, target = mount.split(':')[:2]
        for name in re.findall(r'depend>([^<]+)<', Path(source).read_text()):
            if name in skip or not name.startswith(('python3-', 'jq', 'wrong', 'pip-')):
                continue
            if name.startswith('wrong'):
                package = target.split('/')[2]
                sys.exit(f'ERROR: could not resolve\\n{package}: Cannot locate rosdep definition for [{name}]')
            installer, command = ('pip', 'pip3 install -U') if name.startswith('pip-') else ('apt', 'apt-get install -y')
            print(f'#[{installer}] Installation commands:\\n  {command} {name}')
    sys.exit(0)
if args[:2] == ['image', 'inspect']:
    service = args[2].split('/')[-1].split('@')[0].removeprefix('reference-').removesuffix(':local')
    image, = json.loads(env['STUB_IMAGE'])
    if service.startswith('edra-workspace-'):
        if not Path(args[2]).exists():
            sys.exit(1)
        service = service.split(':')[0].removeprefix('edra-workspace-')
        image['RootFS']['Layers'].append('sha256:' + 'f' * 64)
    image['Id'] = 'id-' + service
    image['Config']['Labels'] = {
        'org.edra.platform.service': env.get('SERVICE', service),
        'org.edra.platform.release': env.get('SIM_RELEASE', env['RELEASE']) if service == 'sim' else env['RELEASE'],
    }
    if args[2].startswith('edra-workspace-'):
        key, value = Path(args[2]).read_text().split('=')
        image['Config']['Labels'][key] = value
    print(json.dumps([image]))
elif args[0] == 'ps' and '--format' in args:
    # The running containers that carry one label, and whether each is a one-off test or build.
    key, _, value = args[-1].removeprefix('label=').partition('=')
    if json.loads(env.get('LIVE_LABELS', '{}')).get(key) == value:
        print(env.get('ONEOFF', 'False'))
elif 'ps' in args and '--services' in args:
    print('core')
    print('sim')
elif 'ps' in args and env.get('LIVE') and args[0] == 'compose':
    print('cid-core')
    print('cid-sim')
elif args[0] == 'inspect':
    service = args[-1].split('-')[1]
    if args[2] == '{{.Image}}':
        print(env.get('ACTUAL_SIM', 'id-sim') if service == 'sim' else 'id-core')
    else:
        print('|'.join(['edra-reference', env['COMPOSE_PROJECT_NAME'], service, os.getcwd()]))
elif 'pytest' in args:
    sys.exit(int(env.get('PYTEST_RC', 0)))
elif 'colcon' in args:
    assert env['EDRA_SKIP_DEV_OVERLAY'] == '1'
    install = Path(args[args.index('--install-base') + 1])
    assert not (install / '.edra-stamp').exists()
    install.mkdir(exist_ok=True)
    (install / 'local_setup.bash').touch()
    sys.exit(int(env.get('COLCON_RC', 0)))
elif '/opt/reference/tools/scenario.py' in args or '/workspace/tools/scenario.py' in args:
    print(env['PREFLIGHT'])
elif '--check' in args:
    print('edra-record: ' + env['PREFLIGHT'])
elif '-ec' in args:
    print('base-overlay')
""")
    docker.chmod(0o755)

    def run(*args, **extra):
        log = project / 'calls'
        log.write_text('')
        result = subprocess.run([tools / 'demo', *args], capture_output=True, text=True, env=os.environ | extra)
        return result, [json.loads(line) for line in log.read_text().splitlines()]

    return platform, project, run


def _write_manifest(project, name, service, *depends, description='d'):
    manifest = project / 'src' / name / 'package.xml'
    manifest.parent.mkdir(parents=True, exist_ok=True)
    manifest.write_text(
        f'<package format="3"><name>{name}</name><description>{description}</description>'
        + ''.join(f'<exec_depend>{depend}</exec_depend>' for depend in depends)
        + f'<export><edra_service>{service}</edra_service></export></package>\n'
    )


def test_workspace_packages_use_pinned_images_offline(consumer):
    _, project, run = consumer
    _write_manifest(project, 'radio', 'core', 'python3-serial', 'rclpy', 'viewer')
    _write_manifest(project, 'viewer', 'sim', 'jq')
    missing, calls = run('dev-build')
    assert missing.returncode == 2 and 'Run deps' in missing.stderr
    assert not any(args[0] == 'build' for args, _ in calls)
    prepared, calls = run('deps', BUILDX_BUILDER='a-container-builder')
    assert prepared.returncode == 0, prepared.stderr
    builds = [env for args, env in calls if args[0] == 'build']
    # A docker-container builder chosen by the user would keep the image in its cache.
    assert [env['BUILDX_BUILDER'] for env in builds] == ['rootless', 'rootless']
    resolve = next(args for args, _ in calls if 'rosdep' in args)
    assert resolve[:6] == ['run', '--rm', '--network', 'none', '--pull', 'never']
    assert [resolve[i + 1] for i, arg in enumerate(resolve) if arg == '-v'] == [
        f'{project}/src/{name}/package.xml:/deps/{name}/package.xml:ro' for name in ('client', 'radio')
    ]
    assert resolve[resolve.index('--skip-keys') + 1] == 'client radio viewer'
    for service, packages in [('core', 'python3-serial'), ('sim', 'jq')]:
        recipe = (project / f'{service}.recipe').read_text()
        assert recipe.startswith(f'FROM ghcr.io/org/{service}@{os.environ["BUNDLE_DIGEST"]}\nRUN dpkg -l ')
        assert ' | xargs -r apt-mark hold && ' in recipe
        assert f'--no-remove --no-upgrade {packages} && ' in recipe
    _write_manifest(project, 'radio', 'core', 'python3-serial', 'rclpy', 'viewer', description='other words')
    for command in [('dev-build',), ('test',), ('up', '--dev', '--software', '--check')]:
        result, calls = run(*command)
        assert result.returncode == 0, result.stderr
        assert not any(args[0] == 'build' for args, _ in calls)
        env = next(e for a, e in calls if 'colcon' in a or 'pytest' in a or 'scenario.py' in str(a))
        assert env['REFERENCE_CORE_IMAGE'].startswith('edra-workspace-core:')
        stamp = json.loads((project / 'install-core/.edra-stamp').read_text())
        assert env['REFERENCE_CORE_FINGERPRINT'] == stamp['image_fingerprint']
    _write_manifest(project, 'radio', 'core', 'python3-serial', 'python3-smbus')
    changed, _ = run('up', '--dev', '--software', '--check')
    assert changed.returncode == 2 and 'Run deps, then dev-build --clean' in changed.stderr
    _write_manifest(project, 'radio', 'core')
    _write_manifest(project, 'viewer', 'sim')
    stale, _ = run('dev-build')
    assert stale.returncode == 2 and 'Stale development stamp' in stale.stderr
    nothing, calls = run('deps')
    assert nothing.returncode == 0 and 'No extra system packages' in nothing.stderr
    assert not any(args[0] in ('build', 'image') for args, _ in calls)


@pytest.mark.parametrize(
    ('name', 'message'),
    [('wrong-name', "package radio: rosdep does not know 'wrong-name'"), ('pip-thing', 'Only apt packages')],
)
def test_workspace_packages_refuse_what_apt_cannot_give(consumer, name, message):
    _, project, run = consumer
    _write_manifest(project, 'radio', 'core', name)
    bad, calls = run('deps')
    assert bad.returncode == 2 and message in bad.stderr
    assert not any(args[0] == 'build' for args, _ in calls)


def test_workspace_packages_pin_and_apt_failure(consumer):
    _, project, run = consumer
    _write_manifest(project, 'radio', 'core', 'python3-serial')
    bad, _ = run('deps', BUILD_RC='1')
    assert bad.returncode == 2 and 'core: could not install python3-serial' in bad.stderr
    (project / '.edra-platform').unlink()
    bad, calls = run('deps')
    assert bad.returncode == 2 and 'platform_digest' in bad.stderr and not calls


def test_consumer_release_guard_and_platform_boundary(consumer):
    platform, _, run = consumer
    old = 'v1+' + '1' * 40
    skew, calls = run('up', SIM_RELEASE=old)
    assert skew.returncode == 2 and old in skew.stderr and os.environ['RELEASE'] in skew.stderr
    assert all(args[0] == 'image' or 'rosdep' in args for args, _ in calls)
    wrong_service, _ = run('up', SERVICE='core')
    assert wrong_service.returncode == 2 and 'expected service sim' in wrong_service.stderr
    for args in (['up', '--platform-dev'], ['test', '--platform-dev'], ['dev-build', '--platform-dev'], ['build']):
        result, calls = run(*args)
        assert result.returncode == 2 and not calls
    (platform / 'platform.json').write_text('{}')
    bad, calls = run('up')
    assert bad.returncode == 2 and not calls


def test_consumer_dev_build_and_core_only_launch(consumer):
    import platform_meta as pm

    platform, project, run = consumer
    result, calls = run('dev-build')
    assert result.returncode == 0, result.stderr
    (build,) = [(args, env) for args, env in calls if 'colcon' in args]
    assert build[1]['EDRA_SKIP_DEV_OVERLAY'] == '1'
    assert build[1]['REFERENCE_SIM_OVERLAYS'] == ''
    assert not (project / 'install-sim').exists()
    stamp = project / 'install-core/.edra-stamp'
    data = pm.validate_dev_stamp(json.loads(stamp.read_text()))
    assert data['overlay_id'] == 'base-overlay'
    assert data['overlays'] == ['/workspace/install-core']
    assert data['release_id'] == os.environ['RELEASE']
    launched, calls = run('up', '--dev', '--software')
    assert launched.returncode == 0, launched.stderr
    args, env = next((a, e) for a, e in calls if '/opt/reference/tools/scenario.py' in a)
    assert args[:5] == ['compose', '--project-directory', str(project), '-f', str(platform / 'compose.yaml')]
    assert str(platform / 'compose.models.yaml') in args
    assert f'{project}/scenarios:/workspace/scenarios:ro' in args
    assert env['REFERENCE_SCENARIO_PATH'] == '/opt/reference/scenarios:/workspace/scenarios'
    assert env['EDRA_EXPECT_RELEASE'] == data['release_id']
    assert env['REFERENCE_SIM_OVERLAYS'] == ''
    assert '/workspace/tools/' not in str(calls)
    launch = json.loads((project / '.runtime/launch.json').read_text())
    assert env['REFERENCE_CORE_FINGERPRINT'] == data['image_fingerprint']
    assert launch['core_fingerprint'] == data['image_fingerprint']
    assert launch['sim_fingerprint'].startswith('sha256:')
    assert launch['core_image_id'] == 'id-core' and launch['sim_image_id'] == 'id-sim'
    assert launch['platform_digest'] == os.environ['BUNDLE_DIGEST']
    assert launch['sim_overlays'] == ''


@pytest.mark.parametrize('folders', [('vehicles',), ('scenarios', 'vehicles')])
def test_consumer_vehicles_are_found_with_and_without_scenarios_of_its_own(consumer, folders):
    _, project, run = consumer
    shutil.rmtree(project / 'scenarios', ignore_errors=True)
    for folder in folders:
        (project / folder).mkdir()
    launched, calls = run('up', '--software')
    assert launched.returncode == 0, launched.stderr
    args, env = next((a, e) for a, e in calls if '/opt/reference/tools/scenario.py' in a)
    assert {arg for arg in args if ':/workspace/' in arg} == {
        f'{project}/{folder}:/workspace/{folder}:ro' for folder in folders
    }
    assert env['REFERENCE_SCENARIO_PATH'] == '/opt/reference/scenarios:/workspace/scenarios'


def test_consumer_clean_rebuild_and_invalidation(consumer):
    _, project, run = consumer
    assert run('dev-build')[0].returncode == 0
    stamp = project / 'install-core/.edra-stamp'
    stale = json.loads(stamp.read_text()) | {'release_id': 'v1+' + '1' * 40}
    stamp.write_text(json.dumps(stale))
    markers = [project / f'{prefix}-core/obsolete' for prefix in ('build', 'install', 'log')]
    for path in markers:
        path.touch()
    args = ('dev-build', '--packages-select', 'client')
    refused, calls = run(*args)
    assert refused.returncode == 2 and 'dev-build --clean' in refused.stderr
    assert not any('colcon' in cmd for cmd, _ in calls)
    assert json.loads(stamp.read_text()) == stale
    rebuilt, _ = run(*args, '--clean')
    assert rebuilt.returncode == 0, rebuilt.stderr
    assert all(not path.exists() for path in markers)
    assert json.loads(stamp.read_text())['release_id'] == os.environ['RELEASE']
    failed, _ = run('dev-build', COLCON_RC='42')
    assert failed.returncode == 42 and not stamp.exists()
    assert run(*args)[0].returncode == 2


def test_clean_refuses_symlinks_and_serializes_builds(consumer):
    import fcntl

    _, project, run = consumer
    (project / 'install-core').symlink_to(project / 'src')
    bad, calls = run('dev-build', '--clean')
    assert bad.returncode == 2 and 'Unsafe' in bad.stderr
    assert not any('colcon' in cmd for cmd, _ in calls)
    assert (project / 'src/client/package.xml').exists()
    fd = os.open(project / '.runtime', os.O_RDONLY)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        locked, calls = run('dev-build')
        assert locked.returncode == 2 and not calls
    finally:
        os.close(fd)


def test_lock_and_running_images_guard_operations_but_allow_logs_and_down(consumer):
    _, project, run = consumer
    assert run('up', '--software')[0].returncode == 0
    ok, calls = run('mission', LIVE='1')
    assert ok.returncode == 0, ok.stderr
    assert any('exec' in args for args, _ in calls)
    replaced, calls = run('mission', LIVE='1', ACTUAL_SIM='id-old')
    assert replaced.returncode == 2 and 'id-old' in replaced.stderr
    assert not any('exec' in args for args, _ in calls)
    (project / '.edra-platform').write_text('sha256:' + 'f' * 64)
    for action in (
        'mission',
        'verify',
        'test',
        'restart-core',
        'aruco',
        'evaluate-aruco',
        'camera',
        'camera-trace',
        'failsafe',
        'shell',
    ):
        result, calls = run(action, LIVE='1')
        assert result.returncode == 2 and 'platform_digest' in result.stderr, (action, result.stderr)
        assert not any(set(args) & {'exec', 'run', 'restart', 'stats'} for args, _ in calls)
    for action in ('logs', 'down'):
        result, calls = run(action, LIVE='1')
        assert result.returncode == 0, result.stderr
        assert any(args[0] == 'inspect' for args, _ in calls)
        assert any(action in args for args, _ in calls)
        assert not any(args[0] == 'image' for args, _ in calls)


def test_consumer_suite_routing_and_platform_shadowing(consumer):
    _, project, run = consumer
    result, calls = run('test', '--all')
    assert result.returncode == 0, result.stderr
    assert [args[args.index('-m', args.index('pytest')) + 1] for args, _ in calls if 'pytest' in args] == [
        'core',
        'sim',
    ]
    assert '/workspace/tools/' not in str(calls)
    assert run('test', '-m', 'repo')[0].returncode == 2
    _write_pkg_stub(project, 'src/nested/clash', 'mission_executor', 'core')
    for action in ('test', 'up', 'dev-build'):
        bad, calls = run(action)
        assert bad.returncode == 2 and 'mission_executor' in bad.stderr
        assert not any('run' in args and 'rosdep' not in args for args, _ in calls)


@pytest.mark.parametrize('overlay', ['compose.build.yaml', 'compose.platform-dev.yaml', '../compose.dev.yaml'])
def test_consumer_rejects_unshipped_restored_overlays(consumer, overlay):
    _, project, run = consumer
    runtime = project / '.runtime'
    runtime.mkdir()
    (runtime / 'launch.json').write_text(json.dumps({'overlays': [overlay]}))
    result, calls = run('logs')
    assert result.returncode == 2 and not calls


def test_platform_dev_selects_checkout_scripts_only_upstream(launch, tmp_path):
    for service in ('core', 'sim'):
        directory = tmp_path / f'install-{service}'
        directory.mkdir()
        (directory / 'local_setup.bash').touch()
    result = launch('--platform-dev', '--software')
    assert result.returncode == 0, result.stderr
    calls = (tmp_path / 'calls').read_text()
    assert '/workspace/tools/inside.sh python3 /workspace/tools/scenario.py' in calls
    assert '/workspace/tools/prepare_sim.py --check' in calls
    overlays = json.loads((tmp_path / '.runtime/launch.json').read_text())['overlays']
    assert overlays == ['compose.dev.yaml', 'compose.platform-dev.yaml', 'compose.software.yaml']


@pytest.mark.parametrize(('options', 'mode'), [((), 'ro'), (('--fix',), 'rw')])
def test_workspace_check_runs_only_pinned_tools(consumer, options, mode):
    _, project, run = consumer
    result, calls = run('check', *options, REFERENCE_TOOLS_IMAGE='wrong')
    assert result.returncode == 0, result.stderr
    (inspect, _), (check, _) = calls
    ref = 'ghcr.io/org/tools@' + os.environ['BUNDLE_DIGEST']
    assert inspect == ['image', 'inspect', ref]
    assert check[:5] == ['run', '--rm', '--network', 'none', '--read-only']
    assert f'{project}:/src:{mode}' in check
    assert check[check.index(ref) :] == [ref, '--workspace', *options]
    (project / '.edra-platform').unlink()
    bad, calls = run('check')
    assert bad.returncode == 2 and 'platform_digest' in bad.stderr and not calls


@pytest.mark.parametrize('actual', [None, 'sha256:' + 'a' * 64])
def test_wrong_or_unknown_platform_refused_before_first_launch(consumer, actual):
    platform, _, run = consumer
    ref = platform / '.image-ref'
    if actual:
        ref.write_text('ghcr.io/org/bundle@' + actual)
    else:
        ref.unlink()
    result, calls = run('up')
    assert result.returncode == 2 and 'platform_digest' in result.stderr and not calls


def test_live_project_refuses_rebuild_before_touching_stamp(consumer):
    _, project, run = consumer
    assert run('dev-build')[0].returncode == 0
    stamp = project / 'install-core/.edra-stamp'
    before = stamp.read_bytes()
    live = json.dumps({'reference.workspace': str(project)})
    result, calls = run('dev-build', '--clean', LIVE_LABELS=live, COMPOSE_PROJECT_NAME='other-name')
    assert result.returncode == 2 and 'down' in result.stderr
    assert stamp.read_bytes() == before and not any('colcon' in args for args, _ in calls)


@pytest.mark.parametrize('options', [(), ('--dev',), ('-m', 'core')])
def test_published_workspace_tests_use_project_and_plugin(consumer, options):
    platform, _, run = consumer
    result, calls = run('test', *options)
    assert result.returncode == 0, result.stderr
    suites = [args for args, _ in calls if 'pytest' in args]
    assert suites
    for args in suites:
        assert '/workspace/tests' in args and 'edra_pytest' in args
        assert str(platform / 'compose.dev.yaml') in args
    if 'core' in options:
        assert not any('org/sim@' in str(args) for args, _ in calls)


def test_consumer_unfiltered_dev_build_rejects_stale_and_unstamped_artifacts(consumer):
    _, project, run = consumer
    assert run('dev-build')[0].returncode == 0
    stamp = project / 'install-core/.edra-stamp'
    stale = json.loads(stamp.read_text()) | {'release_id': 'v1+' + '1' * 40}
    stamp.write_text(json.dumps(stale))
    # Unfiltered dev-build over stale stamp fails closed until --clean.
    refused, calls = run('dev-build')
    assert refused.returncode == 2 and 'Stale development stamp' in refused.stderr
    assert not any('colcon' in cmd for cmd, _ in calls)
    assert json.loads(stamp.read_text()) == stale
    # Unfiltered dev-build over unstamped build/install artifacts fails closed until --clean.
    stamp.unlink()
    unstamped, calls = run('dev-build')
    assert unstamped.returncode == 2 and 'Unstamped development build artifacts' in unstamped.stderr
    assert not any('colcon' in cmd for cmd, _ in calls)
    # --clean succeeds and rewrites the stamp.
    rebuilt, _ = run('dev-build', '--clean')
    assert rebuilt.returncode == 0, rebuilt.stderr
    assert json.loads(stamp.read_text())['release_id'] == os.environ['RELEASE']


def test_benchmark_ignores_stale_launch_json_and_compose_ps_requires_arg(tmp_path, monkeypatch):
    tools = tmp_path / 'tools'
    tools.mkdir()
    _install_launcher(tools)
    (tmp_path / '.runtime').mkdir()
    (tmp_path / '.runtime/launch.json').write_text(json.dumps({'overlays': ['compose.platform-dev.yaml']}))
    # Stub benchmark.py so tools/demo benchmark only exercises launch.json handling.
    (tools / 'benchmark.py').write_text('import sys; print("BENCH_OK"); sys.exit(0)\n')
    docker = tools / 'docker'  # says that no other simulator runs, whatever runs on this computer
    docker.write_text('#!/bin/sh\nexit 0\n')
    docker.chmod(0o755)
    env = os.environ | {'PATH': f'{tools}:{os.environ["PATH"]}'}
    bench = subprocess.run([tools / 'demo', 'benchmark'], capture_output=True, text=True, env=env)
    assert bench.returncode == 0 and bench.stdout.strip() == 'BENCH_OK', bench.stderr
    bad_ps = subprocess.run([tools / 'demo', '_compose-ps'], capture_output=True, text=True)
    assert bad_ps.returncode == 2 and 'unbound variable' not in bad_ps.stderr


def test_mission_executor_cpp_prefers_project_root_build_core(tmp_path, monkeypatch):
    import importlib.util

    platform_root = tmp_path / 'platform'
    project_root = tmp_path / 'project'
    baked = platform_root / 'build' / 'mission_executor' / 'test_mission_executor'
    dev = project_root / 'build-core' / 'mission_executor' / 'test_mission_executor'
    baked.parent.mkdir(parents=True)
    dev.parent.mkdir(parents=True)
    baked.touch()
    dev.touch()
    monkeypatch.setenv('REFERENCE_PLATFORM_ROOT', str(platform_root))
    monkeypatch.setenv('REFERENCE_PROJECT_ROOT', str(project_root))
    monkeypatch.delenv('REFERENCE_ROOT', raising=False)
    spec = importlib.util.spec_from_file_location(
        'test_mission_executor_cpp_mod', ROOT / 'tests' / 'platform' / 'test_mission_executor_cpp.py'
    )
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    assert mod._gtest_binary() == dev


def test_unknown_command_fails(saved_stack):
    _, run = saved_stack
    result, calls = run('verfy')
    assert result.returncode == 2 and 'verfy' in result.stderr and not calls
    for args in [(), ('help',), ('--help',), ('-h',)]:
        result, _ = run(*args)
        assert result.returncode == 0 and 'Usage' in result.stdout


@pytest.mark.parametrize('existing', [False, True])
@pytest.mark.parametrize('dead', ['core', 'sim'])
def test_up_reports_dead_service(launch, tmp_path, existing, dead):
    live = 'sim' if dead == 'core' else 'core'
    result = subprocess.run(
        [tmp_path / 'tools/demo', 'up', '--software'],
        capture_output=True,
        text=True,
        env=os.environ
        | {'PREFLIGHT': VALID, 'PREFLIGHT_RC': '0', 'STUB_PS': live if existing else '', 'STUB_SERVICES': live},
    )
    assert result.returncode != 0 and f'{dead} is not running' in result.stderr
    assert 'tools/demo logs' in result.stderr and 'mission to run again' not in result.stderr


def test_up_starts_a_stack_whose_containers_have_all_exited(launch, tmp_path):
    result = subprocess.run(
        [tmp_path / 'tools/demo', 'up', '--software'],
        capture_output=True,
        text=True,
        env=os.environ | {'PREFLIGHT': VALID, 'PREFLIGHT_RC': '0', 'STUB_PS': '', 'STUB_PS_ALL': 'exited-core'},
    )
    assert result.returncode == 0, result.stderr
    assert ' up -d --no-build sim core' in (tmp_path / 'calls').read_text()


@pytest.fixture
def flying_client(saved_stack, tmp_path):
    """Replace Docker with a client that recovers slowly once its token is removed."""
    docker = tmp_path / 'tools/docker'
    docker.write_text("""#!/usr/bin/env python3
import os, pathlib, sys, time
name = os.environ['CLIENT']
if 'ps' in sys.argv and '--services' in sys.argv:
    print('sim')
    print('core')
    sys.exit()
if 'exec' not in sys.argv:
    sys.exit()
if 'sim' in sys.argv:
    pathlib.Path(name + '-sim').touch()
    time.sleep(float(os.environ.get('SIM_CHECK_S', 0)))
    sys.exit()
pathlib.Path(name).touch()
if '--launcher-token' not in sys.argv:
    sys.exit(0)
token = pathlib.Path('.runtime') / sys.argv[sys.argv.index('--launcher-token') + 1]
deadline = time.monotonic() + 4
while token.exists():
    assert time.monotonic() < deadline
    time.sleep(0.01)
print('received cancellation', flush=True)
time.sleep(0.3)
print('finished recovery', flush=True)
pathlib.Path(name + '-recovered').touch()
sys.exit(130)
""")

    def started(name):
        deadline = time.monotonic() + 5
        while not (tmp_path / name).exists():
            assert time.monotonic() < deadline
            time.sleep(0.01)

    return started


@pytest.mark.parametrize('command', ['mission', 'verify'])
@pytest.mark.parametrize('sig', ['SIGINT', 'SIGTERM', 'SIGHUP', 'SIGQUIT'])
def test_interrupt_only_stops_own_client(flying_client, tmp_path, sig, command):
    def start(name):
        return subprocess.Popen(
            [tmp_path / 'tools/demo', command],
            start_new_session=True,
            text=True,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            env=os.environ | {'CLIENT': name},
        )

    first, second = start('first'), start('second')
    try:
        flying_client('first')
        flying_client('second')
        if sig == 'SIGINT':
            os.killpg(first.pid, signal.SIGINT)
        else:
            first.send_signal(getattr(signal, sig))
        assert first.stdout.readline().strip() == 'received cancellation'
        os.killpg(first.pid, signal.SIGINT)
        output, error = first.communicate(timeout=5)
        assert 'finished recovery' in output and first.returncode == 128 + getattr(signal, sig)
        assert 'Safe landing unconfirmed' in error
        assert second.poll() is None
        second.terminate()
        output, _ = second.communicate(timeout=5)
        assert 'finished recovery' in output and second.returncode != 0
        assert not list((tmp_path / '.runtime').glob('mission-*'))
    finally:
        for process in (first, second):
            if process.poll() is None:
                process.terminate()
                process.wait(timeout=5)


@pytest.mark.parametrize('sig', ['SIGINT', 'SIGTERM', 'SIGHUP', 'SIGQUIT'])
def test_verify_interrupted_during_the_simulator_check_never_flies(flying_client, tmp_path, sig):
    process = subprocess.Popen(
        [tmp_path / 'tools/demo', 'verify'],
        stderr=subprocess.PIPE,
        text=True,
        env=os.environ | {'CLIENT': 'client', 'SIM_CHECK_S': '0.5'},
    )
    flying_client('client-sim')
    process.send_signal(getattr(signal, sig))
    _, error = process.communicate(timeout=5)
    assert process.returncode == 128 + getattr(signal, sig) and 'Mission not sent' in error
    assert not (tmp_path / 'client').exists()


def test_closed_terminal_waits_for_recovery(flying_client, tmp_path):
    pid, terminal = pty.fork()
    if pid == 0:
        os.execve(tmp_path / 'tools/demo', ['demo', 'mission'], os.environ | {'CLIENT': 'client'})
    flying_client('client')
    os.close(terminal)  # The kernel sends SIGHUP, and every later write fails.
    _, status = os.waitpid(pid, 0)
    assert (tmp_path / 'client-recovered').exists()
    assert os.waitstatus_to_exitcode(status) == 128 + signal.SIGHUP


def test_closed_pipe_waits_for_recovery(flying_client, tmp_path):
    # Ctrl-C on "tools/demo mission 2>&1 | tee log" also ends tee.
    process = subprocess.Popen(
        [tmp_path / 'tools/demo', 'mission'],
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        env=os.environ | {'CLIENT': 'client'},
    )
    flying_client('client')
    process.stdout.close()
    process.send_signal(signal.SIGINT)
    assert process.wait(timeout=5) == 128 + signal.SIGINT
    assert (tmp_path / 'client-recovered').exists()


def test_cancel_does_not_need_a_launcher_token(saved_stack, tmp_path):
    _, run = saved_stack
    runtime = tmp_path / '.runtime'
    runtime.chmod(0o500)
    try:
        result, calls = run('mission', '--cancel')
    finally:
        runtime.chmod(0o700)
    assert result.returncode == 0, result.stderr
    assert 'run_mission.py --cancel' in calls and '--launcher-token' not in calls


def test_mission_shows_core_launch_exit_reason_when_core_stops(saved_stack, tmp_path):
    _, _ = saved_stack
    docker = tmp_path / 'tools/docker'
    docker.write_text("""#!/usr/bin/env bash
case " $* " in
  *" compose "*" ps --services --status running sim core"*) echo "sim";;
  *" compose "*" ps -a -q sim core"*) echo "core-cid";;
  *" compose "*" ps -a -q core"*) echo "core-cid";;
  *" inspect "*"{{.State.StartedAt}}"*) echo "2026-01-02T03:04:05Z";;
  *" inspect "*"{{.State.Running}}"*) echo "false|2026-01-02T03:04:05Z";;
  *" inspect "*) printf 'edra-reference|%s|core|%s\\n' "${COMPOSE_PROJECT_NAME:-}" "$(pwd -P)";;
  *" logs --since "*)
    echo "INFO noise"
    echo "[ERROR] [launch]: Caught exception in launch (see debug for traceback): mission_runner has exited, and the flight needs it"
    ;;
  *" exec "*) echo 'service "core" is not running' >&2; exit 1;;
esac
""")
    docker.chmod(0o755)
    res = subprocess.run([tmp_path / 'tools/demo', 'mission'], capture_output=True, text=True)
    assert res.returncode == 2
    assert 'mission_runner has exited, and the flight needs it' in res.stderr
    assert 'tools/demo restart-core' in res.stderr


def test_up_and_gui_warn_instead_of_refusing_foreign_split_stack(launch, tmp_path, monkeypatch):
    result = launch(
        vendors=('0x10de',),
        docker_ps_stack='foreign-sim\nforeign-core',
        docker_inspect='edra-ref-other|/other/same/repository',
    )
    assert result.returncode == 0, result.stderr
    warnings = [line for line in result.stderr.splitlines() if 'Another checkout runs reference containers' in line]
    assert warnings == [
        'Another checkout runs reference containers (simulator, tests or build) from /other/same/repository; both share this computer.'
    ]
    assert 'up -d --no-build sim core' in (tmp_path / 'calls').read_text()

    tools = tmp_path / 'tools'
    xauth = tools / 'xauth'
    xauth.write_text('#!/usr/bin/env bash\nexit 0\n')
    xauth.chmod(0o755)
    monkeypatch.setenv('DISPLAY', ':99')
    (tmp_path / 'calls').unlink()
    gui_res = subprocess.run(
        [tools / 'demo', 'gui', '--software'],
        capture_output=True,
        text=True,
        env=os.environ
        | {
            'PREFLIGHT': VALID,
            'PREFLIGHT_RC': '0',
            'STUB_PS': '',
            'STUB_PS_ALL': '',
            'STUB_DOCKER_PS_STACK': 'foreign-sim\nforeign-core',
            'STUB_INSPECT_SET': '1',
            'STUB_DOCKER_INSPECT': 'edra-ref-other|/other/gui-checkout',
        },
    )
    assert gui_res.returncode == 0, gui_res.stderr
    gui_warnings = [
        line for line in gui_res.stderr.splitlines() if 'Another checkout runs reference containers' in line
    ]
    assert gui_warnings == [
        'Another checkout runs reference containers (simulator, tests or build) from /other/gui-checkout; both share this computer.'
    ]
    assert 'up -d --no-build sim core' in (tmp_path / 'calls').read_text()


def test_legacy_reference_container_still_refused(launch, tmp_path):
    result = launch(
        vendors=('0x10de',),
        docker_ps_legacy='legacy-ref',
        docker_inspect='edra-legacy|/other/old-checkout',
    )
    assert result.returncode == 2
    assert 'one-container' in result.stderr and 'cannot run beside another simulator' in result.stderr
    assert '/other/old-checkout' in result.stderr
    calls = (tmp_path / 'calls').read_text()
    assert '--cancel' not in calls
    assert ' down ' not in calls
    assert ' up ' not in calls

    (tmp_path / 'calls').unlink()
    tools = tmp_path / 'tools'
    rc_res = subprocess.run(
        [tools / 'demo', 'restart-core'],
        capture_output=True,
        text=True,
        env=os.environ
        | {
            'STUB_PS_ALL': 'cid-core',
            'STUB_PS': 'cid-core',
            'STUB_DOCKER_PS_LEGACY': 'legacy-ref',
            'STUB_INSPECT_SET': '1',
            'STUB_DOCKER_INSPECT': 'edra-legacy|/other/old-checkout',
        },
    )
    assert rc_res.returncode == 2
    assert 'one-container' in rc_res.stderr and 'cannot run beside another simulator' in rc_res.stderr
    assert 'restart --no-deps core' not in (tmp_path / 'calls').read_text()

    # Failed inspect on a running legacy container still reports the legacy refusal.
    (tmp_path / 'calls').unlink()
    fail_inspect = subprocess.run(
        [tools / 'demo', 'restart-core'],
        capture_output=True,
        text=True,
        env=os.environ
        | {
            'STUB_PS_ALL': 'cid-core',
            'STUB_PS': 'cid-core',
            'STUB_DOCKER_PS_LEGACY': 'legacy-ref',
            'STUB_INSPECT_RC': '1',
        },
    )
    assert fail_inspect.returncode == 2
    assert 'one-container' in fail_inspect.stderr and 'legacy-ref' in fail_inspect.stderr
    assert 'restart --no-deps core' not in (tmp_path / 'calls').read_text()


def test_restart_core_warns_when_foreign_split_stack_runs(tmp_path, monkeypatch):
    tools = tmp_path / 'tools'
    tools.mkdir()
    _install_launcher(tools)
    docker = tools / 'docker'
    docker.write_text("""#!/usr/bin/env bash
echo "$*" >> calls
case " $* " in
  *" compose "*" ps -a -q sim core"*) echo "cid-core";;
  *" compose "*" ps -a -q core"*) echo "cid-core";;
  *" ps "*reference.stack=edra-reference*) echo "foreign-sim";;
  *" inspect "*" foreign-sim"*) echo "edra-ref-other|/other/checkout";;
  *" inspect "*) printf 'edra-reference|%s|core|%s\n' "${COMPOSE_PROJECT_NAME}" "$(pwd -P)";;
esac
""")
    docker.chmod(0o755)
    monkeypatch.setenv('PATH', f'{tools}:{os.environ["PATH"]}')
    (tmp_path / '.runtime').mkdir()
    res = subprocess.run([tools / 'demo', 'restart-core'], capture_output=True, text=True)
    assert res.returncode == 0, res.stderr
    assert (
        'Another checkout runs reference containers (simulator, tests or build) from /other/checkout; both share this computer.'
        in res.stderr
    )
    assert 'restart --no-deps core' in (tmp_path / 'calls').read_text()


def test_benchmark_and_measure_refuse_foreign_split_stack(tmp_path, monkeypatch):
    tools = tmp_path / 'tools'
    tools.mkdir()
    _install_launcher(tools)
    shutil.copy2(ROOT / 'tools/measure.sh', tools)
    (tools / 'benchmark.py').write_text('import sys; print("BENCH_RAN"); sys.exit(0)\n')
    docker = tools / 'docker'
    docker.write_text("""#!/usr/bin/env bash
if [[ "$1 $2" == "image inspect" ]]; then echo "$STUB_IMAGE"; exit 0; fi
echo "$*" >> calls
case " $* " in
  *" compose "*" ps -a -q sim core"*) echo "own-cid";;
  *" compose "*" ps -q sim core"*) echo "";;
  *" compose "*" ps -q sim"*) echo "own-sim";;
  *" compose "*" ps -q core"*) echo "own-core";;
  *" ps "*reference.stack=edra-reference*) echo "foreign-sim";;
  *" inspect "*" foreign-sim"*) echo "edra-ref-other|/other/checkout";;
  *" inspect "*) printf 'edra-reference|%s|core|%s\n' "${COMPOSE_PROJECT_NAME}" "$(pwd -P)";;
  *"/prepare_sim.py "*) echo "edra-record: $PREFLIGHT"; exit 0;;
  *" run "*) echo -n "$PREFLIGHT"; exit 0;;
esac
""")
    docker.chmod(0o755)
    monkeypatch.setenv('PATH', f'{tools}:{os.environ["PATH"]}')
    monkeypatch.setenv('REFERENCE_DRI_DIR', str(tmp_path / 'dri'))
    monkeypatch.setenv('REFERENCE_DRM_SYSFS_DIR', str(tmp_path / 'drm'))
    (tmp_path / '.runtime').mkdir()
    (tmp_path / '.runtime/scenario.json').write_text(json.dumps({'world': 'marker'}))
    env = os.environ | {'PREFLIGHT': VALID}

    bench = subprocess.run([tools / 'demo', 'benchmark'], capture_output=True, text=True, env=env)
    assert bench.returncode == 2
    assert 'BENCH_RAN' not in bench.stdout
    assert '/other/checkout' in bench.stderr and 'numbers would be wrong' in bench.stderr

    # benchmark --help works even while another checkout's container runs.
    bench_help = subprocess.run([tools / 'demo', 'benchmark', '--help'], capture_output=True, text=True, env=env)
    assert bench_help.returncode == 0 and 'BENCH_RAN' in bench_help.stdout

    # Both ordinary and --restart benchmark startups refuse when another checkout runs.
    for flags in (['up', '--software'], ['up', '--restart', '--software']):
        (tmp_path / 'calls').unlink(missing_ok=True)
        bench_up = subprocess.run(
            [tools / 'demo', *flags],
            capture_output=True,
            text=True,
            env=env | {'REFERENCE_TRIAL_ID': 'trial-1'},
        )
        assert bench_up.returncode == 2
        assert '/other/checkout' in bench_up.stderr and 'numbers would be wrong' in bench_up.stderr
        assert ' up ' not in (tmp_path / 'calls').read_text()

    for cmd in ([tools / 'demo', 'measure'], ['bash', tools / 'measure.sh']):
        (tmp_path / 'calls').unlink(missing_ok=True)
        meas = subprocess.run(cmd, cwd=tmp_path, capture_output=True, text=True, env=env)
        assert meas.returncode == 2
        assert '/other/checkout' in meas.stderr and 'numbers would be wrong' in meas.stderr
        recorded = (tmp_path / 'calls').read_text()
        assert not any(line.startswith('stats ') for line in recorded.splitlines())
        assert ' exec ' not in recorded


def test_preflight_explains_exhausted_docker_network_address_pool(launch, tmp_path):
    tools = tmp_path / 'tools'
    docker = tools / 'docker'
    docker.write_text(
        docker.read_text().replace(
            '  *" run "*) echo -n "$PREFLIGHT"; exit "$PREFLIGHT_RC";;',
            '  *" run "*) echo "$PREFLIGHT" >&2; exit "$PREFLIGHT_RC";;',
        )
    )
    result = subprocess.run(
        [tools / 'demo', 'up', '--software'],
        capture_output=True,
        text=True,
        env=os.environ
        | {
            'PREFLIGHT': 'Error response from daemon: all predefined address pools have been fully subnetted',
            'PREFLIGHT_RC': '1',
            'STUB_PS': '',
            'STUB_PS_ALL': '',
        },
    )
    assert result.returncode == 1
    assert 'all predefined address pools have been fully subnetted' in result.stderr
    assert 'docker network ls --filter "name=edra-ref-"' in result.stderr
    assert 'docker network rm' in result.stderr
    calls = (tmp_path / 'calls').read_text()
    assert 'up -d --no-build sim core' not in calls
    assert 'network rm' not in calls and 'network prune' not in calls

    # A plain stderr message from preflight still passes through without the pool hint.
    (tmp_path / 'calls').unlink()
    plain = subprocess.run(
        [tools / 'demo', 'up', '--software'],
        capture_output=True,
        text=True,
        env=os.environ | {'PREFLIGHT': 'boom', 'PREFLIGHT_RC': '37', 'STUB_PS': '', 'STUB_PS_ALL': ''},
    )
    assert plain.returncode == 37
    assert 'boom' in plain.stderr
    assert 'docker network ls' not in plain.stderr


def test_preflight_messages_show_while_it_runs(launch, tmp_path):
    tools = tmp_path / 'tools'
    docker = tools / 'docker'
    docker.write_text(
        docker.read_text().replace(
            '  *" run "*) echo -n "$PREFLIGHT"; exit "$PREFLIGHT_RC";;',
            '  *" run "*) echo Pulling >&2; for i in {1..100}; do [[ -e seen ]] && exit 37; sleep 0.1; done; exit 1;;',
        )
    )
    process = subprocess.Popen(
        [tools / 'demo', 'up', '--software'],
        stderr=subprocess.PIPE,
        text=True,
        env=os.environ | {'STUB_PS': '', 'STUB_PS_ALL': ''},
    )
    for line in process.stderr:
        if 'Pulling' in line:
            (tmp_path / 'seen').touch()  # only now may the check end
            break
    process.stderr.read()
    assert process.wait(timeout=30) == 37
    assert not list((tmp_path / '.runtime').glob('*.tmp'))


def test_same_checkout_under_different_project_name_is_refused(launch, tmp_path):
    tools = tmp_path / 'tools'
    own_dir = os.path.realpath(tmp_path)
    result = launch(
        docker_ps_stack='foreign-sim',
        docker_inspect=f'other-proj|{own_dir}|',
    )
    assert result.returncode == 2
    assert 'This checkout already runs containers as Compose project other-proj' in result.stderr
    assert 'COMPOSE_PROJECT_NAME=other-proj tools/demo down' in result.stderr
    calls = (tmp_path / 'calls').read_text()
    assert '--cancel' not in calls and ' down ' not in calls and ' up ' not in calls

    (tmp_path / 'calls').unlink()
    rc_res = subprocess.run(
        [tools / 'demo', 'restart-core'],
        capture_output=True,
        text=True,
        env=os.environ
        | {
            'STUB_PS_ALL': 'cid-core',
            'STUB_PS': 'cid-core',
            'STUB_DOCKER_PS_STACK': 'foreign-sim',
            'STUB_INSPECT_SET': '1',
            'STUB_DOCKER_INSPECT': f'other-proj|{own_dir}|',
        },
    )
    assert rc_res.returncode == 2
    assert 'COMPOSE_PROJECT_NAME=other-proj tools/demo down' in rc_res.stderr
    assert 'restart --no-deps core' not in (tmp_path / 'calls').read_text()


def test_up_and_restart_core_refuse_beside_running_benchmark(launch, tmp_path):
    tools = tmp_path / 'tools'
    for flags in (['--software'], ['--restart', '--software']):
        (tmp_path / 'calls').unlink(missing_ok=True)
        (tmp_path / '.runtime/scenario.json').write_text('unchanged')
        res = subprocess.run(
            [tools / 'demo', 'up', *flags],
            capture_output=True,
            text=True,
            env=os.environ
            | {
                'PREFLIGHT': VALID,
                'PREFLIGHT_RC': '0',
                'STUB_PS': '' if '--restart' not in flags else 'running',
                'STUB_PS_ALL': '' if '--restart' not in flags else 'running',
                'STUB_DOCKER_PS_STACK': 'foreign-trial',
                'STUB_INSPECT_SET': '1',
                'STUB_DOCKER_INSPECT': 'edra-ref-bench|/other/bench-checkout|trial-abc',
            },
        )
        assert res.returncode == 2, res.stderr
        assert 'A benchmark is running from /other/bench-checkout' in res.stderr
        assert 'COMPOSE_PROJECT_NAME=edra-ref-bench tools/demo down' in res.stderr
        calls = (tmp_path / 'calls').read_text()
        assert '--cancel' not in calls and ' down ' not in calls and ' up ' not in calls

    (tmp_path / 'calls').unlink(missing_ok=True)
    rc_res = subprocess.run(
        [tools / 'demo', 'restart-core'],
        capture_output=True,
        text=True,
        env=os.environ
        | {
            'STUB_PS_ALL': 'cid-core',
            'STUB_PS': 'cid-core',
            'STUB_DOCKER_PS_STACK': 'foreign-trial',
            'STUB_INSPECT_SET': '1',
            'STUB_DOCKER_INSPECT': 'edra-ref-bench|/other/bench-checkout|trial-abc',
        },
    )
    assert rc_res.returncode == 2
    assert 'A benchmark is running from /other/bench-checkout' in rc_res.stderr
    assert 'restart --no-deps core' not in (tmp_path / 'calls').read_text()


def test_measure_allows_own_containers_and_rechecks_after_sampling(tmp_path, monkeypatch):
    tools = tmp_path / 'tools'
    tools.mkdir()
    _install_launcher(tools)
    shutil.copy2(ROOT / 'tools/measure.sh', tools)
    docker = tools / 'docker'
    docker.write_text("""#!/usr/bin/env bash
echo "$*" >> calls
case " $* " in
  *" compose "*" ps -a -q sim core"*) echo "own-sim own-core";;
  *" compose "*" ps -q sim"*) echo "own-sim";;
  *" compose "*" ps -q core"*) echo "own-core";;
  *" ps "*reference.stack=edra-reference*)
    if [[ "${APPEAR_DURING_SAMPLE:-0}" == "1" && -e sampled ]]; then
      echo "own-sim own-core foreign-sim"
    else
      echo "own-sim own-core"
    fi
    ;;
  *" inspect "*" foreign-sim"*) echo "edra-ref-other|/other/checkout|";;
  *" inspect "*reference.stack*) printf 'edra-reference|%s|core|%s\n' "${COMPOSE_PROJECT_NAME}" "$(pwd -P)";;
  *" inspect "*) printf '%s|%s|\n' "${COMPOSE_PROJECT_NAME}" "$(pwd -P)";;
  *" exec -T sim "*) touch sampled; echo "real_time_factor: 1.0";;
  *" stats "*) echo "name=own cpu=10% mem=1GiB";;
esac
""")
    docker.chmod(0o755)
    monkeypatch.setenv('PATH', f'{tools}:{os.environ["PATH"]}')
    (tmp_path / '.runtime').mkdir()
    (tmp_path / '.runtime/scenario.json').write_text(json.dumps({'world': 'marker'}))
    env = os.environ | {'COMPOSE_PROJECT_NAME': 'own-proj'}

    # Own running containers in docker ps do not block measure.
    ok = subprocess.run([tools / 'demo', 'measure'], cwd=tmp_path, capture_output=True, text=True, env=env)
    assert ok.returncode == 0, ok.stderr
    assert 'Wrote artifacts/docker-stats.txt and artifacts/gazebo-stats.txt' in ok.stdout

    # Another checkout starting during sampling fails measure.
    (tmp_path / 'sampled').unlink(missing_ok=True)
    spoiled = subprocess.run(
        [tools / 'demo', 'measure'],
        cwd=tmp_path,
        capture_output=True,
        text=True,
        env=env | {'APPEAR_DURING_SAMPLE': '1'},
    )
    assert spoiled.returncode == 2
    assert 'Wrote artifacts/' not in spoiled.stdout
    assert 'during sampling' in spoiled.stderr
    assert not list((tmp_path / 'artifacts').glob('*-stats.txt'))


def test_foreign_check_refuses_on_docker_ps_and_inspect_failure(tmp_path, monkeypatch):
    tools = tmp_path / 'tools'
    tools.mkdir()
    _install_launcher(tools)
    shutil.copy2(ROOT / 'tools/measure.sh', tools)
    docker = tools / 'docker'
    docker.write_text("""#!/usr/bin/env bash
if [[ "$1 $2" == "image inspect" ]]; then echo "$STUB_IMAGE"; exit 0; fi
echo "$*" >> calls
case " $* " in
  *" compose "*" ps -a -q sim core"*) echo "own-cid";;
  *" compose "*" ps -a -q core"*) echo "own-core";;
  *" compose "*" ps -q sim"*) echo "own-sim";;
  *" compose "*" ps -q core"*) echo "own-core";;
  *" ps "*reference.stack=edra-reference*)
    if [[ "${PS_FAIL:-0}" == "1" ]]; then exit 1; fi
    echo "foreign-sim"
    ;;
  *" ps "*label=reference.trial_id*) exit "${LEGACY_PS_FAIL:-0}";;
  *" ps "*id=foreign-sim*) echo "foreign-sim";;
  *" inspect "*" foreign-sim"*) exit "${INSPECT_FAIL:-0}";;
  *" inspect "*) printf 'edra-reference|%s|core|%s\n' "${COMPOSE_PROJECT_NAME}" "$(pwd -P)";;
esac
""")
    docker.chmod(0o755)
    monkeypatch.setenv('PATH', f'{tools}:{os.environ["PATH"]}')
    (tmp_path / '.runtime').mkdir()
    (tmp_path / '.runtime/scenario.json').write_text(json.dumps({'world': 'marker'}))
    env = os.environ | {'COMPOSE_PROJECT_NAME': 'own-proj'}

    for cmd in ([tools / 'demo', 'restart-core'], [tools / 'demo', 'measure'], [tools / 'demo', 'benchmark']):
        res_ps = subprocess.run(cmd, cwd=tmp_path, capture_output=True, text=True, env=env | {'PS_FAIL': '1'})
        assert res_ps.returncode == 2 and 'Failed to list running reference' in res_ps.stderr, f'{cmd}: {res_ps.stderr}'
        res_old = subprocess.run(cmd, cwd=tmp_path, capture_output=True, text=True, env=env | {'LEGACY_PS_FAIL': '1'})
        assert res_old.returncode == 2 and 'legacy' in res_old.stderr, f'{cmd}: {res_old.stderr}'
        res_ins = subprocess.run(cmd, cwd=tmp_path, capture_output=True, text=True, env=env | {'INSPECT_FAIL': '1'})
        assert res_ins.returncode == 2 and 'Failed to verify running' in res_ins.stderr, f'{cmd}: {res_ins.stderr}'


def test_local_workspace_builds_its_own_packages_and_checks_without_starting(consumer, monkeypatch):
    platform, project, run = consumer
    monkeypatch.delenv('EDRA_PLATFORM_JSON')
    result, calls = run('dev-build')
    assert result.returncode == 0, result.stderr
    (build,) = [args for args, _ in calls if 'colcon' in args]
    assert 'client' in build and str(project) in build
    assert not (platform / 'install-core').exists()
    checked, calls = run('up', '--check', '--software')
    assert checked.returncode == 0, checked.stderr
    assert any('--check' in args for args, _ in calls)
    assert not any('up' in args for args, _ in calls)
    assert not (project / '.runtime/launch.json').exists()


def test_local_workspace_names_missing_build_and_package_collisions(consumer, monkeypatch):
    platform, _, run = consumer
    monkeypatch.delenv('EDRA_PLATFORM_JSON')
    _write_pkg_stub(platform, 'src/client', 'client', 'core')
    result, _ = run('dev-build')
    assert result.returncode == 2 and 'shadow platform packages: client' in result.stderr
    shutil.rmtree(platform / 'src/client')
    result, _ = run('up', '--check')
    assert result.returncode == 2 and 'dev-build' in result.stderr and 'project' in result.stderr


@pytest.mark.parametrize('running', [False, True])
@pytest.mark.parametrize('options', [(), ('--dev', '-m', 'core', 'tests/test_client.py')])
def test_local_project_test_uses_its_own_sources(consumer, monkeypatch, running, options):
    platform, _, run = consumer
    monkeypatch.delenv('EDRA_PLATFORM_JSON')
    assert run('dev-build')[0].returncode == 0
    if running:
        assert run('up', '--software')[0].returncode == 0
    result, calls = run('test', *options, LIVE='1' if running else '')
    assert result.returncode == 0, result.stderr
    suites = [(args, env) for args, env in calls if 'pytest' in args]
    assert len(suites) == (1 if options else 2)
    for args, env in suites:
        assert ('/project/tests/test_client.py' if options else '/project/tests') in args
        assert str(platform / 'compose.project.yaml') in args and '/workspace/tools/inside.sh' in args
        assert env['REFERENCE_CORE_OVERLAYS'] == '/project/install-core'
        assert ('exec' if running else 'run') in args


def test_local_project_exports_absolute_root(consumer, monkeypatch):
    _, project, run = consumer
    monkeypatch.delenv('EDRA_PLATFORM_JSON')
    monkeypatch.chdir(project.parent)
    result, calls = run('dev-build', EDRA_PROJECT_ROOT=project.name)
    assert result.returncode == 0, result.stderr
    assert calls[0][1]['EDRA_PROJECT_ROOT'] == str(project)


def test_local_project_benchmark_uses_project_directory(consumer, monkeypatch):
    import runpy

    _, project, _ = consumer
    monkeypatch.delenv('EDRA_PLATFORM_JSON')
    module = runpy.run_path(str(ROOT / 'tools/benchmark.py'))
    assert module['ROOT'] == project


@pytest.mark.parametrize('local', [False, True])
def test_consumer_can_land_during_manifest_edit(consumer, monkeypatch, local):
    _, project, run = consumer
    if local:
        monkeypatch.delenv('EDRA_PLATFORM_JSON')
    assert run('dev-build')[0].returncode == 0
    assert run('up', '--dev', '--software')[0].returncode == 0
    (project / 'src/client/package.xml').write_text('<package>')
    for command in (('land',), ('mission', '--cancel')):
        result, calls = run(*command, LIVE='1')
        assert result.returncode == 0, result.stderr
        assert any('exec' in args for args, _ in calls)


@pytest.mark.parametrize('local', [False, True])
@pytest.mark.parametrize('options', [(), ('-m', 'core')])
def test_a_failing_student_test_fails_test(consumer, monkeypatch, local, options):
    _, _, run = consumer
    if local:
        monkeypatch.delenv('EDRA_PLATFORM_JSON')
        assert run('dev-build')[0].returncode == 0
    result, calls = run('test', *options, PYTEST_RC='1')
    assert result.returncode == 1, result.stderr
    assert any('pytest' in args for args, _ in calls)


@pytest.mark.parametrize('folder', ['plain', 'my drone folder'])
def test_edra_runs_the_example_from_a_staged_bundle(consumer, monkeypatch, tmp_path, folder):
    platform, _, _ = consumer
    manifest = json.loads((platform / 'platform.json').read_text())
    manifest['launcher'] = {'dir': 'launcher', 'entry': 'tools/demo'}
    (tmp_path / 'manifest.json').write_text(json.dumps(manifest))
    bundle = stage_platform_bundle.stage_platform_bundle(ROOT, tmp_path / 'manifest.json', tmp_path / folder)
    workspace = tmp_path / folder / 'pad-workspace'
    shutil.copytree(bundle / 'example_workspace', workspace)
    shutil.copy2(platform / '.image-ref', bundle / '.image-ref')
    shutil.copy2(platform / '.image-ref', workspace / '.edra-platform')
    for key in ('EDRA_PROJECT_ROOT', 'EDRA_PLATFORM_JSON'):
        monkeypatch.delenv(key)

    def edra(*args, **extra):
        (workspace / 'calls').write_text('')
        result = subprocess.run(
            ['../platform/launcher/edra', *args], cwd=workspace, capture_output=True, text=True, env=os.environ | extra
        )
        return result, [json.loads(line)[0] for line in (workspace / 'calls').read_text().splitlines()]

    monkeypatch.setenv('PREFLIGHT', json.dumps(json.loads(VALID) | {'vehicle': {'cameras': {'down': {}, 'front': {}}}}))
    built, calls = edra('dev-build')
    assert built.returncode == 0, built.stderr
    assert len([args for args in calls if 'colcon' in args]) == 2
    # The launcher adds --dev, so the workspace's own build is mounted.
    for args in (('up', 'pad_visit', '--check', '--software'), ('up', 'pad_visit', '--software')):
        started, calls = edra(*args)
        assert started.returncode == 0, started.stderr
        preflight = next(call for call in calls if '--check' in call)
        assert str(workspace) in preflight and str(bundle / 'launcher/compose.dev.yaml') in preflight
    assert any('up' in call for call in calls)
    failed, calls = edra('test', PYTEST_RC='1')
    assert failed.returncode == 1, failed.stderr
    assert any('pytest' in call for call in calls)
    for command, target in [
        ('camera', 'camera_probe'),
        ('mission', 'run_mission.py'),
        ('land', 'land_now.py'),
        ('down', 'down'),
    ]:
        result, calls = edra(command, LIVE='1' if command != 'down' else '')
        assert result.returncode == 0, result.stderr
        assert any(target in str(call) for call in calls)


def _container_labels(args, env):
    """The labels Compose gives the core container of this `up` call."""
    labels = {}
    for flag, name in itertools.pairwise(args):
        if flag == '-f':
            labels |= yamlio.load_unique(Path(name).read_text())['services'].get('core', {}).get('labels', {})
    return {
        key: re.sub(r'\$\{(\w+)(?::[-?][^}]*)?\}', lambda match: env.get(match[1], ''), value)
        for key, value in labels.items()
    }


@pytest.mark.parametrize(
    'mode,start,in_use',
    [
        ('checkout', (), ()),
        ('checkout', ('--dev',), ('platform',)),
        ('published', (), ()),
        ('published', ('--dev',), ('project',)),
        ('local', (), ('platform', 'project')),
    ],
)
def test_rebuild_is_refused_only_for_a_build_the_running_stack_uses(consumer, monkeypatch, mode, start, in_use):
    platform, project, _ = consumer
    for compose in ROOT.glob('compose*.yaml'):
        shutil.copy2(compose, platform)
    _write_pkg_stub(platform, 'src/base', 'base', 'core')
    _write_pkg_stub(platform, 'src/base_sim', 'base_sim', 'sim')

    def demo(folder, *args, **extra):
        """Run in the platform checkout, or in the project the way this mode does it."""
        env = os.environ.copy()
        if folder == 'platform' or mode != 'published':
            env.pop('EDRA_PLATFORM_JSON')
        if folder == 'platform':
            env.pop('EDRA_PROJECT_ROOT')
        cwd = platform if folder == 'platform' else project
        (cwd / 'calls').write_text('')
        result = subprocess.run([platform / 'tools/demo', *args], capture_output=True, text=True, env=env | extra)
        return result, [json.loads(line) for line in (cwd / 'calls').read_text().splitlines()]

    runner = 'platform' if mode == 'checkout' else 'project'
    folders = ['platform'] if mode == 'checkout' else ['project'] if mode == 'published' else ['platform', 'project']
    for folder in folders:
        built, _ = demo(folder, 'dev-build')
        assert built.returncode == 0, built.stderr
    started, calls = demo(runner, 'up', '--software', *start)
    assert started.returncode == 0, started.stderr
    ((args, env),) = [(args, env) for args, env in calls if 'up' in args]
    live = json.dumps(_container_labels(args, env))
    for folder in folders:
        result, calls = demo(folder, 'dev-build', LIVE_LABELS=live)
        if folder in in_use:
            assert result.returncode == 2 and 'Land' in result.stderr, (folder, result.stderr)
            assert not any('colcon' in args for args, _ in calls)
        else:
            assert result.returncode == 0, (folder, result.stderr)


def test_rebuild_during_a_test_does_not_ask_to_land(consumer):
    _, project, run = consumer
    live = json.dumps({'reference.workspace': str(project)})
    result, calls = run('dev-build', LIVE_LABELS=live, ONEOFF='True')
    assert result.returncode == 2 and 'test' in result.stderr and 'land' not in result.stderr.lower()
    assert not any('colcon' in args for args, _ in calls)


@pytest.mark.parametrize(
    'command',
    [
        ('up', '--dev'),
        ('up', '--platform-dev'),
        ('up', '--dev', '--restart'),
        ('test', '--dev'),
        ('test', '--dev', '-m', 'core'),
    ],
)
def test_checkout_gives_new_containers_the_image_fingerprints(consumer, monkeypatch, command):
    # docker/env.sh refuses a development build whose stamp names another fingerprint than this one.
    platform, _, _ = consumer
    for key in ('EDRA_PROJECT_ROOT', 'EDRA_PLATFORM_JSON'):
        monkeypatch.delenv(key)
    for service in ('core', 'sim'):
        (platform / f'install-{service}').mkdir()
        (platform / f'install-{service}/local_setup.bash').touch()
    args = (*command, '--software') if command[0] == 'up' else command
    result = subprocess.run([platform / 'tools/demo', *args], capture_output=True, text=True)
    assert result.returncode == 0, result.stderr
    calls = [json.loads(line) for line in (platform / 'calls').read_text().splitlines()]
    runs = [(args, env) for args, env in calls if 'run' in args and str(platform / 'compose.dev.yaml') in args]
    assert {'sim' in args for args, _ in runs} == ({False} if 'core' in command else {False, True})
    fingerprint = image_fingerprint.fingerprint_from_docker_inspect(json.loads(os.environ['STUB_IMAGE'])[0])
    for args, env in runs:
        assert env['REFERENCE_SIM_FINGERPRINT' if 'sim' in args else 'REFERENCE_CORE_FINGERPRINT'] == fingerprint


@pytest.mark.parametrize(
    'broken', ['another lock', 'no lock', 'no image record', 'no launch record', 'another release', 'another sim']
)
def test_land_and_cancel_always_reach_a_running_drone(consumer, broken):
    platform, project, run = consumer
    env = {}
    assert run('up', '--software')[0].returncode == 0
    if broken == 'another lock':
        (project / '.edra-platform').write_text('sha256:' + 'f' * 64)
    elif broken == 'no lock':
        (project / '.edra-platform').unlink()
    elif broken == 'no image record':
        (platform / '.image-ref').unlink()
    elif broken == 'no launch record':
        (project / '.runtime/launch.json').unlink()
    elif broken == 'another release':
        env = {'EDRA_EXPECT_RELEASE': 'v9'}
    else:
        env = {'ACTUAL_SIM': 'id-other'}
    for command, script in ((('land',), 'land_now.py'), (('mission', '--cancel'), 'run_mission.py')):
        result, calls = run(*command, LIVE='1', **env)
        assert result.returncode == 0, result.stderr
        assert any('exec' in args and f'/opt/reference/tools/{script}' in args for args, _ in calls)
    if broken != 'another release':  # A new mission takes the expected release from the platform bundle.
        refused, _ = run('mission', LIVE='1', **env)
        assert refused.returncode == 2 and re.search('platform_digest|launch.json|Stale sim', refused.stderr)


@pytest.mark.parametrize('options', [(), ('--dev',)])
def test_tests_beside_a_stack_without_dev_use_the_project_build(consumer, options):
    _, _, run = consumer
    assert run('dev-build')[0].returncode == 0
    assert run('up', '--software')[0].returncode == 0
    result, calls = run('test', *options, '-m', 'core', LIVE='1')
    assert result.returncode == 0, result.stderr
    ((args, env),) = [(args, env) for args, env in calls if 'pytest' in args]
    assert 'run' in args and '/workspace/tests' in args
    assert env['REFERENCE_CORE_OVERLAYS'] == '/workspace/install-core'
    assert env['REFERENCE_CORE_FINGERPRINT']


@pytest.mark.parametrize(
    'options,needed',
    [
        (('-m', 'core and platform'), 'core'),
        (('-m', 'sim'), 'sim'),
        (('-m', 'repo'), 'core'),
        (('tests/test_core_only.py',), 'core'),
        ((), 'core sim'),
    ],
)
def test_checkout_tests_need_only_the_images_they_run_in(consumer, monkeypatch, options, needed):
    platform, _, _ = consumer
    for key in ('EDRA_PROJECT_ROOT', 'EDRA_PLATFORM_JSON'):
        monkeypatch.delenv(key)
    (platform / 'tests').mkdir()
    (platform / 'tests/test_core_only.py').write_text('def test_it(): pass\n')
    result = subprocess.run([platform / 'tools/demo', 'test', '--dev', *options], capture_output=True, text=True)
    assert result.returncode == 0, result.stderr
    calls = [json.loads(line)[0] for line in (platform / 'calls').read_text().splitlines()]
    inspected = {args[2] for args in calls if args[:2] == ['image', 'inspect']}
    assert inspected == {f'reference-{service}:local' for service in needed.split()}
