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
  *" compose "*" ps "*) echo running;;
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

    def run(*args, vendors=(), output=VALID, rc=0):
        for index, vendor in enumerate(vendors, 128):
            name = f'renderD{index}'
            device = tmp_path / 'drm' / name / 'device'
            device.mkdir(parents=True)
            (device / 'vendor').write_text(vendor)
            (tmp_path / 'dri').mkdir(exist_ok=True)
            (tmp_path / 'dri' / name).touch()
        result = subprocess.run([tools / 'demo', 'up', '--restart', *args], text=True,
                                capture_output=True, env=os.environ | {
                                    'PREFLIGHT': output, 'PREFLIGHT_RC': str(rc)})
        assert not (runtime / 'scenario.json.tmp').exists()
        calls = tmp_path / 'calls'
        if result.returncode or '--help' in args or '-h' in args:
            assert (runtime / 'scenario.json').read_text() == 'unchanged'
            assert not (runtime / 'launch.json').exists()
            if calls.exists():
                assert len(calls.read_text().splitlines()) == 1
                assert ' run --rm -T --no-deps --entrypoint bash reference /opt/reference/tools/inside.sh python3 ' in calls.read_text()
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
    assert json.loads((tmp_path / '.runtime/launch.json').read_text())['overlays'] == ['compose.dri.yaml']
    assert (tmp_path / 'gid').read_text().strip() == str((tmp_path / 'dri/renderD129').stat().st_gid)
    calls = (tmp_path / 'calls').read_text()
    assert 'run --rm -T --no-deps --entrypoint bash reference /opt/reference/tools/inside.sh python3 /opt/reference/tools/scenario.py' in calls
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
