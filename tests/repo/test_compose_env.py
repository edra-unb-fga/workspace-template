import importlib.util
import json
import os
import subprocess
from pathlib import Path

import pytest

import edra_pytest
import packages
import yamlio

pytestmark = pytest.mark.repo


ROOT = edra_pytest.repo_root()


def _write_pkg(root: Path, rel_path: str, name: str, service: str) -> Path:
    manifest = root / rel_path / 'package.xml'
    manifest.parent.mkdir(parents=True, exist_ok=True)
    manifest.write_text(
        f'<?xml version="1.0"?>\n<package format="3"><name>{name}</name>'
        f'<export><build_type>ament_cmake</build_type><edra_service>{service}</edra_service></export></package>\n',
        encoding='utf-8',
    )
    return manifest


def test_compose_n2_split_and_overlay_contract():
    compose = yamlio.load_unique((ROOT / 'compose.yaml').read_text(encoding='utf-8'))
    services = compose['services']
    assert set(services.keys()) == {'sim', 'core'}

    sim = services['sim']
    core = services['core']
    builds = yamlio.load_unique((ROOT / 'compose.build.yaml').read_text())['services']
    for service, config in services.items():
        assert 'build' not in config
        assert builds[service]['build'] == {'context': '.', 'dockerfile': 'docker/Dockerfile', 'target': service}
        for key in ('EDRA_EXPECT_RELEASE', 'REFERENCE_SCENARIO_PATH', 'REFERENCE_OVERLAYS'):
            assert config['environment'][key] == '${' + key + ':-}'
        assert config['environment']['REFERENCE_PLATFORM_ROOT'] == '${REFERENCE_PLATFORM_ROOT:-/opt/reference}'
    assert sim['image'] == '${REFERENCE_SIM_IMAGE:-reference-sim:local}'
    assert core['image'] == '${REFERENCE_CORE_IMAGE:-reference-core:local}'

    for svc in (sim, core):
        assert svc['init'] is True
        assert svc['ipc'] == 'private'
        assert svc['networks'] == ['sim_bus']
        labels = svc['labels']
        assert labels['reference.stack'] == 'edra-reference'
        env = svc['environment']
        assert env['ROS_DOMAIN_ID'] == '${ROS_DOMAIN_ID:-0}'
        assert env['ROS_AUTOMATIC_DISCOVERY_RANGE'] == 'SUBNET'
        assert env['FASTDDS_BUILTIN_TRANSPORTS'] == 'UDPv4'

    assert '/tmp/reference-sim-ready' in ' '.join(sim['healthcheck']['test'])
    assert core['depends_on']['sim']['condition'] == 'service_healthy'

    sim_bus = compose['networks']['sim_bus']
    assert sim_bus['driver'] == 'bridge'
    assert sim_bus['internal'] is True
    assert sim_bus['driver_opts']['com.docker.network.bridge.gateway_mode_ipv4'] == 'isolated'

    for overlay_name in ('compose.gui.yaml', 'compose.dri.yaml', 'compose.nvidia.yaml', 'compose.software.yaml'):
        overlay = yamlio.load_unique((ROOT / overlay_name).read_text(encoding='utf-8'))
        assert set(overlay['services'].keys()) == {'sim'}, overlay_name

    dev = yamlio.load_unique((ROOT / 'compose.dev.yaml').read_text(encoding='utf-8'))
    assert set(dev['services'].keys()) == {'sim', 'core'}
    upstream = yamlio.load_unique((ROOT / 'compose.platform-dev.yaml').read_text())['services']
    for service, config in dev['services'].items():
        assert 'entrypoint' not in config
        assert config['volumes'] == ['.:/workspace']
        assert config['working_dir'] == '/workspace'
        assert config['environment'] == {
            'EDRA_IMAGE_FINGERPRINT': '${REFERENCE_' + service.upper() + '_FINGERPRINT:-}',
            'REFERENCE_PROJECT_ROOT': '/workspace',
            'HOME': '/tmp/reference-home',
            'REFERENCE_OVERLAYS': '${REFERENCE_' + service.upper() + '_OVERLAYS:-}',
            'EDRA_SKIP_DEV_OVERLAY': '${EDRA_SKIP_DEV_OVERLAY:-0}',
        }
        assert upstream[service]['entrypoint'] == ['bash', f'/workspace/docker/entrypoint-{service}.sh']
        assert upstream[service]['environment']['REFERENCE_PLATFORM_ROOT'] == '/workspace'
    models = yamlio.load_unique((ROOT / 'compose.models.yaml').read_text())['services']
    assert models == {'core': {'volumes': ['./models:/models:ro']}}
    drawings = yamlio.load_unique((ROOT / 'compose.drawings.yaml').read_text())['services']
    mount = './scenarios/drawings:/workspace/scenarios/drawings:ro'
    assert drawings == {'sim': {'volumes': [mount]}, 'core': {'volumes': [mount]}}
    for script in ('tools/inside.sh', 'docker/entrypoint-core.sh', 'docker/entrypoint-sim.sh'):
        assert 'source "${REFERENCE_PLATFORM_ROOT:-/opt/reference}/docker/env.sh"' in (ROOT / script).read_text()


def test_scenario_preflight_uses_sourced_environment():
    calls = [line for line in (ROOT / 'tools/demo').read_text().splitlines() if 'scenario.py' in line]
    assert len(calls) == 1
    assert '--entrypoint python3' not in calls[0]
    assert '--entrypoint bash core "$root/tools/inside.sh" python3 ' in calls[0]
    for workflow in (ROOT / '.github/workflows').glob('*.yaml'):
        text = workflow.read_text()
        assert '--entrypoint python3' not in text


def test_packages_discovery_and_cli(tmp_path):
    grouped = packages.by_service(ROOT)
    assert [pkg.name for pkg in grouped['sim']] == ['reference_bringup', 'reference_sim']
    assert len(grouped['core']) == 11
    assert grouped['core-vision'] == []

    sample = tmp_path / 'sample'
    _write_pkg(sample, 'src/core_pkg', 'core_pkg', 'core')
    _write_pkg(sample, 'src/sim/nested_sim', 'nested_sim', 'sim')
    _write_pkg(sample, 'src/vision/detector', 'detector', 'core-vision')
    _write_pkg(sample, 'src/px4_msgs', 'px4_msgs', 'core')
    ignored = _write_pkg(sample, 'src/ignored/sub', 'ignored_pkg', 'sim')
    (ignored.parent.parent / 'COLCON_IGNORE').touch()
    # Dangling symlink inside ignored subtree is ignored, while one outside fails.
    (ignored.parent.parent / 'dead').symlink_to('/nonexistent')

    discovered = packages.discover(sample)
    assert [(pkg.name, pkg.path, pkg.service) for pkg in discovered] == [
        ('core_pkg', 'src/core_pkg', 'core'),
        ('detector', 'src/vision/detector', 'core-vision'),
        ('nested_sim', 'src/sim/nested_sim', 'sim'),
    ]

    cli = [os.sys.executable, str(ROOT / 'tools/packages.py'), 'list', '--root', str(sample)]
    assert subprocess.check_output([*cli, '--service', 'sim', '--format', 'names'], text=True) == 'nested_sim\n'
    assert subprocess.check_output([*cli, '--service', 'sim', '--format', 'paths'], text=True) == 'src/sim/nested_sim\n'
    payload = json.loads(subprocess.check_output([*cli, '--format', 'json'], text=True))
    assert payload == [
        {'name': 'core_pkg', 'path': 'src/core_pkg', 'service': 'core'},
        {'name': 'detector', 'path': 'src/vision/detector', 'service': 'core-vision'},
        {'name': 'nested_sim', 'path': 'src/sim/nested_sim', 'service': 'sim'},
    ]

    # Empty service group allowed.
    empty = tmp_path / 'empty'
    (empty / 'src').mkdir(parents=True)
    assert packages.discover(empty, service='sim') == []

    # Duplicate package name rejected.
    dup = tmp_path / 'dup'
    _write_pkg(dup, 'src/a', 'same_name', 'core')
    _write_pkg(dup, 'src/b', 'same_name', 'sim')
    with pytest.raises(ValueError, match='Duplicate package name'):
        packages.discover(dup)

    # Misplaced and missing <edra_service> rejected.
    misplaced = tmp_path / 'misplaced'
    m = misplaced / 'src/bad/package.xml'
    m.parent.mkdir(parents=True)
    m.write_text('<package><name>bad</name><edra_service>core</edra_service><export/></package>\n', encoding='utf-8')
    with pytest.raises(ValueError, match='directly under <export>'):
        packages.discover(misplaced)

    missing_tag = tmp_path / 'missing_tag'
    m2 = missing_tag / 'src/bad/package.xml'
    m2.parent.mkdir(parents=True)
    m2.write_text('<package><name>bad</name><export><build_type>ament_cmake</build_type></export></package>\n')
    with pytest.raises(ValueError, match='Expected exactly one'):
        packages.discover(missing_tag)

    # Dangling package.xml symlink rejected.
    dangling = tmp_path / 'dangling'
    (dangling / 'src/bad').mkdir(parents=True)
    (dangling / 'src/bad/package.xml').symlink_to('/nonexistent-package.xml')
    with pytest.raises(ValueError, match='Dangling symlink'):
        packages.discover(dangling)


@pytest.fixture
def runtime_env(tmp_path):
    for prefix in (
        'ros/lyrical',
        'reference/vendor-install',
        'reference/install',
        'overlay/install',
        'workspace/install-core',
        'extra',
    ):
        directory = tmp_path / prefix
        directory.mkdir(parents=True)
        (directory / 'setup.bash').write_text(f'echo {prefix}\n')
        if prefix != 'ros/lyrical':
            (directory / 'local_setup.bash').write_text(f'echo local-{prefix}\n')
    (tmp_path / 'reference/tools').symlink_to(ROOT / 'tools')
    (tmp_path / 'reference/docker').mkdir()

    def translate(script):
        return script.replace('/opt/', f'{tmp_path}/').replace('/workspace', f'{tmp_path}/workspace')

    script = tmp_path / 'reference/docker/env.sh'
    script.write_text(translate((ROOT / 'docker/env.sh').read_text()))

    def run(command=None, *args, **env):
        if command is None:
            command = f'''
set -u
source "{script}"
status=$?
[[ "$-" == *u* ]] || exit 92
if declare -F _edra_source_setups; then exit 93; fi
exit "$status"
'''
        else:
            command = translate((ROOT / command).read_text())
        return subprocess.run(
            ['bash', '-c', command, 'runtime-test', *args],
            capture_output=True,
            text=True,
            env={
                'PATH': os.environ['PATH'],
                'REFERENCE_OVERLAYS': f'{tmp_path}/workspace/install-core:{tmp_path}/extra',
                **env,
            },
        )

    return run


@pytest.mark.parametrize(
    ('configured', 'expected'),
    [
        ('UDPv4', 'UDPv4?sockets_size=4MB'),
        ('UDPv4?sockets_size=8MB', 'UDPv4?sockets_size=8MB'),
        ('UDPv4?sockets_size=4MB', 'UDPv4?sockets_size=4MB'),
        ('LARGE_DATA', 'LARGE_DATA'),
        (None, '<unset>'),
    ],
)
def test_env_requests_4mb_udp_sockets_only_for_bare_udpv4(runtime_env, tmp_path, configured, expected):
    script = tmp_path / 'reference/docker/env.sh'
    env = {'PATH': os.environ['PATH'], 'REFERENCE_OVERLAYS': ''}
    if configured is not None:
        env['FASTDDS_BUILTIN_TRANSPORTS'] = configured
    result = subprocess.run(
        [
            'bash',
            '-c',
            f'set -u\nsource "{script}" >/dev/null || exit $?\necho "${{FASTDDS_BUILTIN_TRANSPORTS-<unset>}}"',
        ],
        capture_output=True,
        text=True,
        env=env,
    )
    assert result.returncode == 0, result.stderr
    assert result.stdout.splitlines() == [expected]


def test_env_order_skip_and_setup_failure(runtime_env, tmp_path):
    (tmp_path / 'reference/install/local_setup.bash').unlink()
    base = ['ros/lyrical', 'local-reference/vendor-install', 'reference/install', 'local-overlay/install']
    result = runtime_env()
    assert result.returncode == 0, result.stderr
    assert result.stdout.splitlines() == [*base, 'local-workspace/install-core', 'local-extra']
    (tmp_path / 'extra/local_setup.bash').write_text('return 37\n')
    assert runtime_env().returncode == 37
    assert runtime_env(EDRA_SKIP_DEV_OVERLAY='1').stdout.splitlines() == base
    missing = runtime_env(REFERENCE_OVERLAYS=f'{tmp_path}/missing')
    assert missing.returncode == 2 and 'dev-build --clean' in missing.stderr
    (tmp_path / 'ros/lyrical/setup.bash').write_text('return 38\n')
    assert runtime_env().returncode == 38


def test_env_rejects_stale_or_unpaired_stamp_before_sourcing(runtime_env, tmp_path):
    meta = tmp_path / 'reference/platform-meta.json'
    stamp = tmp_path / 'workspace/install-core/.edra-stamp'
    identity = {'release_id': 'v1+' + 'a' * 40, 'service': 'core'}
    data = identity | {
        'schema': 1,
        'image_fingerprint': 'sha256:' + 'b' * 64,
        'overlays': [str(stamp.parent), str(tmp_path / 'extra')],
        'overlay_id': 'overlay-v1',
    }
    stamp.write_text(json.dumps(data))
    assert runtime_env().returncode == 2
    meta.write_text(json.dumps(identity))
    (tmp_path / 'overlay/overlay-id').write_text('overlay-v1\n')
    assert runtime_env(EDRA_IMAGE_FINGERPRINT=data['image_fingerprint']).returncode == 0
    stale = runtime_env(EDRA_IMAGE_FINGERPRINT='sha256:' + 'f' * 64)
    assert stale.returncode == 2 and 'fingerprint' in stale.stderr and not stale.stdout
    for mutation in (
        {'service': 'sim'},
        {'overlays': data['overlays'][::-1]},
        {'overlay_id': 'stale'},
        {'release_id': 'v0+' + '0' * 40},
    ):
        stamp.write_text(json.dumps(data | mutation))
        result = runtime_env()
        assert result.returncode == 2 and 'dev-build --clean' in result.stderr
        assert 'local-workspace' not in result.stdout
        assert runtime_env(EDRA_SKIP_DEV_OVERLAY='1').returncode == 0
    stamp.unlink()
    assert runtime_env().returncode == 2


def test_env_rejects_unnormalized_and_symlink_overlay_paths_and_normalizes_blank_overlay_id(runtime_env, tmp_path):
    meta = tmp_path / 'reference/platform-meta.json'
    stamp = tmp_path / 'workspace/install-core/.edra-stamp'
    identity = {'release_id': 'v1+' + 'a' * 40, 'service': 'core'}
    meta.write_text(json.dumps(identity))
    # Blank/whitespace overlay-id normalizes to None, matching dev-build.
    (tmp_path / 'overlay/overlay-id').write_text('   \n')
    data = identity | {
        'schema': 1,
        'image_fingerprint': 'sha256:' + 'b' * 64,
        'overlays': [str(stamp.parent)],
        'overlay_id': None,
    }
    stamp.write_text(json.dumps(data))
    ok = runtime_env(REFERENCE_OVERLAYS=str(stamp.parent))
    assert ok.returncode == 0, ok.stderr

    # Unnormalized overlay paths fail before sourcing setup scripts even with a valid stamp.
    for bad in (
        f'{tmp_path}/workspace/./install-core',
        f'//{str(tmp_path).lstrip("/")}/workspace/install-core',
        f'{tmp_path}/workspace/install-core/../install-core',
        f'{tmp_path}/workspace/install-core/',
        'relative/install-core',
    ):
        res = runtime_env(REFERENCE_OVERLAYS=bad)
        assert res.returncode == 2 and 'non-canonical' in res.stderr, (bad, res.stdout, res.stderr)
        assert 'local-workspace' not in res.stdout

    # Symlink overlay path is rejected before sourcing setup scripts.
    link = tmp_path / 'workspace/install-link'
    link.symlink_to(stamp.parent)
    res_link = runtime_env(REFERENCE_OVERLAYS=str(link))
    assert res_link.returncode == 2 and 'symlink' in res_link.stderr
    assert 'local-workspace' not in res_link.stdout


@pytest.mark.parametrize('service', ['core', 'sim'])
def test_entrypoints_require_release(runtime_env, tmp_path, service):
    script = f'docker/entrypoint-{service}.sh'
    expected = {'EDRA_EXPECT_RELEASE': 'R2', 'REFERENCE_OVERLAYS': ''}
    missing = runtime_env(script, **expected)
    assert missing.returncode == 2 and 'R2' in missing.stderr and 'platform-meta.json' in missing.stderr
    meta = {'service': service, 'release_id': 'R1'}
    (tmp_path / 'reference/platform-meta.json').write_text(json.dumps(meta))
    skew = runtime_env(script, **expected)
    assert skew.returncode == 2 and 'R1' in skew.stderr and 'R2' in skew.stderr


@pytest.mark.parametrize('drone', [{}, {'EDRA_DRONE_SCENARIO': 'hover', 'EDRA_DRONE_VEHICLE': 'mine'}])
def test_core_starts_as_before_unless_it_is_told_to_be_on_a_drone(runtime_env, tmp_path, drone):
    launch = {'launch': {'package': 'pkg', 'file': 'a.launch.py'}}
    record = tmp_path / 'record/scenario.json'
    if not drone:
        record.parent.mkdir()
        record.write_text(json.dumps(launch))
    (tmp_path / 'reference/tools').unlink()
    (tmp_path / 'reference/tools').mkdir()
    for tool in ('platform_meta.py', 'yamlio.py'):
        (tmp_path / 'reference/tools' / tool).symlink_to(ROOT / 'tools' / tool)
    (tmp_path / 'reference/tools/scenario.py').write_text(
        f'import json, sys\nprint(json.dumps({launch} | {{"use_sim_time": False, "asked": sys.argv[1:]}}))\n'
    )
    programs = tmp_path / 'programs'
    programs.mkdir()
    (programs / 'ros2').write_text('#!/bin/sh\necho "ros2 $*"\n')
    (programs / 'ros2').chmod(0o755)
    entrypoint = tmp_path / 'entrypoint.sh'
    text = (ROOT / 'docker/entrypoint-core.sh').read_text()
    entrypoint.write_text(text.replace('/run/reference', str(record.parent)).replace('/opt/', f'{tmp_path}/'))
    result = subprocess.run(
        ['bash', entrypoint],
        capture_output=True,
        text=True,
        env={'PATH': f'{programs}:{os.environ["PATH"]}', 'HOME': str(tmp_path / 'home')} | drone,
    )
    assert result.returncode == 0, result.stderr
    expected = 'ros2 launch pkg a.launch.py'
    if drone:
        expected += ' use_sim_time:=false'
        assert json.loads(record.read_text())['asked'] == ['hover', '--drone', '--vehicle', 'mine']
    assert result.stdout.splitlines()[-1] == expected


def test_sim_checks_px4_digest_without_expected_release(runtime_env, tmp_path):
    binary = tmp_path / 'px4/build/px4_sitl_default/bin/px4'
    binary.parent.mkdir(parents=True)
    binary.write_text('wrong')
    (tmp_path / 'reference/platform-meta.json').write_text(
        json.dumps({'service': 'sim', 'px4_binary_sha256': 'a' * 64})
    )
    result = runtime_env('docker/entrypoint-sim.sh', REFERENCE_OVERLAYS='')
    assert result.returncode == 2 and 'PX4 binary SHA256 mismatch' in result.stderr


def test_inside_respects_baked_service_and_legacy_detection(runtime_env, tmp_path):
    (tmp_path / 'px4').mkdir()
    tools = str(tmp_path / 'reference/tools')
    for service, expected in [('core', 'core'), ('sim', 'sim'), ('', 'sim')]:
        result = runtime_env(
            'tools/inside.sh',
            'bash',
            '-c',
            'echo "$EDRA_SERVICE"; echo "$PATH"; echo "$PYTHONPATH"',
            EDRA_SERVICE=service,
            REFERENCE_OVERLAYS='',
        )
        assert result.returncode == 0, result.stderr
        actual, path, pythonpath = result.stdout.splitlines()[-3:]
        assert actual == expected
        assert path.startswith(f'{tools}/bin:') == (expected == 'sim')
        assert pythonpath.split(':')[0] == tools


@pytest.mark.parametrize('building', ['0', '1'])
def test_local_project_checks_platform_stamp_before_sourcing(runtime_env, tmp_path, building):
    identity = {'release_id': 'v1+' + 'a' * 40, 'service': 'core'}
    (tmp_path / 'reference/platform-meta.json').write_text(json.dumps(identity))
    stamp = tmp_path / 'workspace/install-core/.edra-stamp'
    (tmp_path / 'workspace/tools').symlink_to(ROOT / 'tools')
    data = identity | {'schema': 1, 'image_fingerprint': 'sha256:' + 'b' * 64, 'overlays': [str(stamp.parent)]}
    env = {
        'REFERENCE_PLATFORM_ROOT': str(tmp_path / 'workspace'),
        'REFERENCE_PROJECT_ROOT': '/project',
        'REFERENCE_OVERLAYS': str(tmp_path / 'extra'),
        'EDRA_SKIP_DEV_OVERLAY': building,
    }
    for invalid in (None, data | {'release_id': 'v0+' + '0' * 40}, data | {'overlays': []}):
        if invalid:
            stamp.write_text(json.dumps(invalid))
        result = runtime_env(**env)
        assert result.returncode == 2 and str(stamp) in result.stderr and 'dev-build --clean' in result.stderr
        assert not result.stdout
    stamp.write_text(json.dumps(data))
    stale = runtime_env(**env, EDRA_IMAGE_FINGERPRINT='sha256:' + 'd' * 64)
    assert stale.returncode == 2 and 'fingerprint' in stale.stderr and not stale.stdout
    ok = runtime_env(**env, EDRA_IMAGE_FINGERPRINT=data['image_fingerprint'])
    assert ok.returncode == 0, ok.stderr
    expected = ['local-workspace/install-core'] + (['local-extra'] if building == '0' else [])
    assert ok.stdout.splitlines()[-len(expected) :] == expected


def test_px4_logs_survive_restarts_and_rotate_only_our_files(tmp_path, monkeypatch):
    artifacts = tmp_path / 'artifacts'
    artifacts.mkdir()
    other = artifacts / 'other.ulg'
    other.touch()
    helper = ROOT / 'tools/bin/px4_logs.py'
    for i in range(12):
        work = tmp_path / str(i)
        work.mkdir()
        subprocess.run(['python3', helper, artifacts], cwd=work, check=True)
        # PX4 can reuse both names after a restart.
        session = work / 'log/sess001'
        session.mkdir()
        (session / 'log001.ulg').write_text(str(i))
    assert {p.read_text() for p in artifacts.rglob('log001.ulg')} == {str(i) for i in range(2, 12)}
    assert other.exists()
    # One run that cannot be removed must not keep the later ones.
    stuck = (min(artifacts.glob('px4-logs-*')) / 'sess001/log001.ulg').stat().st_ino
    unlink = os.unlink

    def refuse(path, *args, dir_fd=None, **kwargs):  # File permissions do not stop root, and CI runs as root.
        if os.stat(path, dir_fd=dir_fd).st_ino == stuck:
            raise PermissionError(path)
        unlink(path, *args, dir_fd=dir_fd, **kwargs)

    spec = importlib.util.spec_from_file_location('px4_logs', helper)
    px4_logs = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(px4_logs)
    monkeypatch.setattr(os, 'unlink', refuse)
    for i in range(12, 15):
        work = tmp_path / str(i)
        work.mkdir()
        monkeypatch.chdir(work)
        px4_logs.prepare(artifacts)
    monkeypatch.undo()
    assert len(list(artifacts.glob('px4-logs-*'))) == 11
    # An unavailable destination leaves PX4 free to use its normal local directory.
    subprocess.run(['python3', helper, other], cwd=tmp_path, check=True)
    assert not (tmp_path / 'log').is_symlink()
