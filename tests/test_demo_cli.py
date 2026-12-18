"""Exercise a private copy of the host launcher with a recording Docker stub."""
import json
import os
from pathlib import Path
import shutil
import subprocess

import pytest

pytestmark = pytest.mark.repo
ROOT = Path(__file__).resolve().parents[1]
VALID = json.dumps(dict.fromkeys(('schema', 'name', 'vehicle', 'world', 'camera', 'mission', 'graphics')))


@pytest.fixture
def launch(tmp_path, monkeypatch):
    tools = tmp_path / 'tools'
    tools.mkdir()
    shutil.copy2(ROOT / 'tools/demo', tools)
    docker = tools / 'docker'
    docker.write_text('''#!/usr/bin/env bash
echo "$*" >> calls
case " $* " in
  *" run "*) echo -n "$PREFLIGHT"; exit "$PREFLIGHT_RC";;
  *" compose "*" ps "*) echo "${STUB_PS:-running}";;
  *" ps "*) echo "${STUB_DOCKER_PS:-}";;
  *" up "*) echo "${REFERENCE_RENDER_GID:-}" > gid;;
esac
''')
    docker.chmod(0o755)
    monkeypatch.setenv('PATH', f"{tools}:{os.environ['PATH']}")
    monkeypatch.setenv('REFERENCE_DRI_DIR', str(tmp_path / 'dri'))
    monkeypatch.setenv('REFERENCE_DRM_SYSFS_DIR', str(tmp_path / 'drm'))
    runtime = tmp_path / '.runtime'
    runtime.mkdir()
    (runtime / 'scenario.json').write_text('unchanged')

    def run(*args, vendors=(), output=VALID, rc=0, docker_ps=''):
        for index, vendor in enumerate(vendors, 128):
            name = f'renderD{index}'
            device = tmp_path / 'drm' / name / 'device'
            device.mkdir(parents=True)
            (device / 'vendor').write_text(vendor)
            (tmp_path / 'dri').mkdir(exist_ok=True)
            (tmp_path / 'dri' / name).touch()
        result = subprocess.run([tools / 'demo', 'up', '--restart', *args], text=True,
                                capture_output=True, env=os.environ | {
                                    'PREFLIGHT': output, 'PREFLIGHT_RC': str(rc),
                                    'STUB_DOCKER_PS': docker_ps})
        assert not (runtime / 'scenario.json.tmp').exists()
        calls = tmp_path / 'calls'
        if (result.returncode or '--help' in args or '-h' in args) and not docker_ps:
            assert (runtime / 'scenario.json').read_text() == 'unchanged'
            assert not (runtime / 'launch.json').exists()
            if calls.exists():
                assert len(calls.read_text().splitlines()) == 1
                assert ' run --rm -T --no-deps --entrypoint bash core /opt/reference/tools/inside.sh python3 ' in calls.read_text()
        return result

    return run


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
    assert launch_meta['overlays'] == ['compose.dri.yaml']
    assert launch_meta['core_image'] == 'reference-core:local'
    assert launch_meta['sim_image'] == 'reference-sim:local'
    assert (tmp_path / 'gid').read_text().strip() == str((tmp_path / 'dri/renderD129').stat().st_gid)
    calls = (tmp_path / 'calls').read_text()
    assert 'run --rm -T --no-deps --entrypoint bash core /opt/reference/tools/inside.sh python3 /opt/reference/tools/scenario.py' in calls
    assert 'exec -T core bash /opt/reference/tools/inside.sh python3 /opt/reference/tools/run_mission.py --cancel' in calls
    assert 'up -d --no-build sim core' in calls
    assert calls.index('scenario.py') < calls.index('--cancel') < calls.index(' down ')


def test_auto_falls_back_on_nvidia(launch, tmp_path):
    result = launch(vendors=('0x10de',))
    assert result.returncode == 0
    assert '--nvidia' in result.stderr and 'software' in result.stderr
    assert json.loads((tmp_path / '.runtime/launch.json').read_text())['overlays'] == ['compose.software.yaml']


@pytest.mark.parametrize('flag', ['-h', '--help'])
def test_help_does_not_restart(launch, flag):
    result = launch(flag, output='usage: scenario.py\n')
    assert result.returncode == 0
    assert result.stdout == 'usage: scenario.py\n'


@pytest.mark.parametrize('output', ['', 'junk', '{}', '[]', 'null', VALID + 'junk'])
def test_invalid_preflight_does_not_restart(launch, output):
    result = launch(output=output)
    assert result.returncode == 2
    assert 'Invalid scenario JSON' in result.stderr


def test_failed_preflight_preserves_exit_code(launch):
    assert launch(output='partial', rc=37).returncode == 37


def test_missing_dev_build_does_not_restart(launch):
    result = launch('--dev')
    assert result.returncode == 2
    assert 'Run tools/demo dev-build before starting --dev' in result.stderr


def test_single_instance_guard_checks_sim_core_and_legacy_reference(launch, tmp_path):
    result = launch(vendors=('0x10de',), docker_ps='foreign-cid')
    assert result.returncode == 2
    assert 'Another reference simulator is running' in result.stderr
    calls = (tmp_path / 'calls').read_text()
    assert 'ps -q --filter label=com.docker.compose.service=sim' in calls


def test_build_targets_core_sim_and_default(tmp_path, monkeypatch):
    tools = tmp_path / 'tools'
    tools.mkdir()
    shutil.copy2(ROOT / 'tools/demo', tools)
    docker = tools / 'docker'
    docker.write_text('#!/usr/bin/env bash\necho "$*" >> calls\n')
    docker.chmod(0o755)
    monkeypatch.setenv('PATH', f"{tools}:{os.environ['PATH']}")

    for args, expected in [
        ([], 'compose -f compose.yaml build core sim'),
        (['--core'], 'compose -f compose.yaml build core'),
        (['--sim'], 'compose -f compose.yaml build sim'),
        (['--no-cache', 'core'], 'compose -f compose.yaml build --no-cache core'),
    ]:
        (tmp_path / 'calls').unlink(missing_ok=True)
        res = subprocess.run([tools / 'demo', 'build', *args], capture_output=True, text=True, check=True)
        assert res.returncode == 0
        assert (tmp_path / 'calls').read_text().strip() == expected


def test_verify_and_shell_dispatch_to_split_services(tmp_path, monkeypatch):
    tools = tmp_path / 'tools'
    tools.mkdir()
    shutil.copy2(ROOT / 'tools/demo', tools)
    docker = tools / 'docker'
    docker.write_text('#!/usr/bin/env bash\necho "$*" >> calls\n')
    docker.chmod(0o755)
    monkeypatch.setenv('PATH', f"{tools}:{os.environ['PATH']}")

    subprocess.run([tools / 'demo', 'verify'], capture_output=True, text=True, check=True)
    calls = (tmp_path / 'calls').read_text().splitlines()
    assert calls == [
        'compose -f compose.yaml exec -T sim bash /opt/reference/tools/inside.sh python3 /opt/reference/tools/verify.py --sim-only',
        'compose -f compose.yaml exec -T core bash /opt/reference/tools/inside.sh python3 /opt/reference/tools/verify.py --core-only',
    ]

    (tmp_path / 'calls').unlink()
    subprocess.run([tools / 'demo', 'shell'], capture_output=True, text=True, check=True)
    subprocess.run([tools / 'demo', 'shell', 'sim'], capture_output=True, text=True, check=True)
    shell_calls = (tmp_path / 'calls').read_text().splitlines()
    assert shell_calls == [
        'compose -f compose.yaml exec core bash /opt/reference/tools/inside.sh bash',
        'compose -f compose.yaml exec sim bash /opt/reference/tools/inside.sh bash',
    ]
    bad = subprocess.run([tools / 'demo', 'shell', 'bogus'], capture_output=True, text=True)
    assert bad.returncode == 2
