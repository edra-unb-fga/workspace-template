import json
import os
import re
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
    assert sim['build']['target'] == 'sim'
    assert core['build']['target'] == 'core'
    assert sim['image'] == '${REFERENCE_SIM_IMAGE:-reference-sim:local}'
    assert core['image'] == '${REFERENCE_CORE_IMAGE:-reference-core:local}'

    for svc in (sim, core):
        assert svc['init'] is True
        assert svc['ipc'] == 'private'
        assert svc['networks'] == ['sim_bus']
        labels = svc['labels']
        assert labels['reference.stack'] == 'edra-reference'
        assert labels['reference.trial_id'] == '${REFERENCE_TRIAL_ID:-}'
        env = svc['environment']
        assert env['ROS_DOMAIN_ID'] == '${ROS_DOMAIN_ID:-0}'
        assert env['ROS_AUTOMATIC_DISCOVERY_RANGE'] == 'SUBNET'
        assert env['FASTDDS_BUILTIN_TRANSPORTS'] == 'UDPv4'

    assert sim['environment']['PX4_PARAM_UXRCE_DDS_DOM_ID'] == '${ROS_DOMAIN_ID:-0}'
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
    assert dev['services']['sim']['entrypoint'] == ['bash', '/workspace/docker/entrypoint-sim.sh']
    assert dev['services']['core']['entrypoint'] == ['bash', '/workspace/docker/entrypoint-core.sh']
    assert dev['services']['sim']['environment']['REFERENCE_OVERLAY'] == '/workspace/install-sim'
    assert dev['services']['core']['environment']['REFERENCE_OVERLAY'] == '/workspace/install-core'

    inside_sh = (ROOT / 'tools' / 'inside.sh').read_text(encoding='utf-8')
    assert 'install-core' in inside_sh and 'install-sim' in inside_sh
    assert '-d /opt/px4' in inside_sh


def test_scenario_preflight_uses_sourced_environment():
    calls = [line for line in (ROOT / 'tools/demo').read_text().splitlines() if 'scenario.py' in line]
    assert len(calls) == 1
    assert '--entrypoint python3' not in calls[0]
    assert '--entrypoint bash core /opt/reference/tools/inside.sh python3 ' in calls[0]
    for workflow in (ROOT / '.github/workflows').glob('*.yaml'):
        text = workflow.read_text()
        assert '--entrypoint python3' not in text


def test_docker_only_walkthrough_labels_both_services_for_single_instance_guard():
    doc = (ROOT / 'docs' / 'docker-only-walkthrough.md').read_text(encoding='utf-8')
    for service_name, image_ref in (
        ('reference-sim', 'reference-sim:local'),
        ('reference-core', 'reference-core:local'),
    ):
        match = re.search(
            rf'docker run -d --name {re.escape(service_name)}\b.*?\b{re.escape(image_ref)}',
            doc,
            re.DOTALL,
        )
        assert match, f'missing docker run block for {service_name}'
        block = match.group(0)
        assert '--label reference.stack=edra-reference' in block, service_name
        assert '--init' in block, service_name
        assert '--ipc=private' in block, service_name
        assert '--network reference-sim-bus' in block, service_name


def test_packages_discovery_and_cli(tmp_path):
    grouped = packages.by_service(ROOT)
    assert [pkg.name for pkg in grouped['sim']] == ['reference_bringup', 'reference_sim']
    assert len(grouped['core']) == 7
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
