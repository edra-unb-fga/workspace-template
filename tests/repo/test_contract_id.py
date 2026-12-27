"""Unit tests for the deterministic ROS-free contract ID generator."""

import json
import re
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

import contract_id
import edra_pytest
import platform_meta

pytestmark = pytest.mark.repo
ROOT = edra_pytest.repo_root()
SHA256_RE = re.compile(r'^sha256:[0-9a-f]{64}$')


def _copy_contract_tree(dest: Path) -> Path:
    for rel in (
        'src/flight_interfaces',
        'src/target_interfaces',
        'docker/patches',
        'docker/bt-source.sh',
        'docker/application-dependencies.sh',
        'docker/pins.json',
        'src/camera_tools/camera_tools/topics.py',
        'src/px4_flight_adapter/px4_flight_adapter/topics.py',
    ):
        src = ROOT / rel
        target = dest / rel
        if src.is_dir():
            shutil.copytree(src, target)
        else:
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(src, target)
    return dest


def test_contract_id_deterministic_and_cli_matches_library():
    first = contract_id.compute_contract_id(ROOT)
    second = contract_id.compute_contract_id(ROOT)
    assert SHA256_RE.match(first)
    assert first == second

    cli_plain = subprocess.check_output(
        [sys.executable, '-S', str(ROOT / 'tools/contract_id.py'), '--root', str(ROOT)],
        text=True,
    ).strip()
    assert cli_plain == first

    cli_json = json.loads(
        subprocess.check_output(
            [sys.executable, '-S', str(ROOT / 'tools/contract_id.py'), '--root', str(ROOT), '--json'],
            text=True,
        )
    )
    assert cli_json['contract_id'] == first
    assert cli_json['inputs'] == contract_id.collect_contract_inputs(ROOT)
    assert set(cli_json['inputs']) == {
        'format_version',
        'flight_interfaces',
        'target_interfaces',
        'pins',
        'docker_inputs',
        'topics',
        'api_versions',
    }
    pins = cli_json['inputs']['pins']
    assert 'tools_base_image' not in pins
    assert set(pins['python']['constraints']) == {'numpy', 'setuptools'}
    assert set(pins['python']['requirements']) == {'setuptools'}


@pytest.mark.parametrize(
    'rel_path',
    [
        'src/flight_interfaces/CMakeLists.txt',
        'src/flight_interfaces/package.xml',
        'src/flight_interfaces/msg/VehicleState.msg',
        'src/flight_interfaces/srv/BeginMission.srv',
        'src/flight_interfaces/action/Takeoff.action',
        'src/target_interfaces/msg/TargetList.msg',
        'src/target_interfaces/srv/MarkTarget.srv',
        'src/target_interfaces/package.xml',
        'src/target_interfaces/CMakeLists.txt',
        'docker/patches/bt-lifecycle.patch',
        'docker/bt-source.sh',
        'docker/application-dependencies.sh',
    ],
)
def test_contract_id_sensitive_to_hashed_files(tmp_path, rel_path):
    repo = _copy_contract_tree(tmp_path / 'repo')
    baseline = contract_id.compute_contract_id(repo)
    target = repo / rel_path
    target.write_text(target.read_text(encoding='utf-8') + '\n# change\n', encoding='utf-8')
    assert contract_id.compute_contract_id(repo) != baseline


def test_contract_id_sensitive_to_added_interface_and_patch(tmp_path):
    repo = _copy_contract_tree(tmp_path / 'repo')
    baseline = contract_id.compute_contract_id(repo)

    (repo / 'src/flight_interfaces/msg/Extra.msg').write_text('int32 value\n', encoding='utf-8')
    after_msg = contract_id.compute_contract_id(repo)
    assert after_msg != baseline

    (repo / 'docker/patches/extra.patch').write_text('diff --git a/x b/x\n', encoding='utf-8')
    assert contract_id.compute_contract_id(repo) != after_msg


@pytest.mark.parametrize(
    'mutate',
    [
        lambda p: p.__setitem__('base_image', 'ros:lyrical-ros-base-resolute@sha256:' + '0' * 64),
        lambda p: p['px4'].__setitem__('version', 'v1.18.1'),
        lambda p: p['px4'].__setitem__('sha', '1' * 40),
        lambda p: p['px4'].__setitem__('xrce_protocol', '3.x'),
        lambda p: p['px4_msgs'].__setitem__('version', 'v1.18.1'),
        lambda p: p['px4_msgs'].__setitem__('sha', '2' * 40),
        lambda p: p['micro_xrce_dds_agent'].__setitem__('sha', '3' * 40),
        lambda p: p['micro_xrce_dds_agent']['superbuild'].__setitem__('fastdds_sha', '4' * 40),
        lambda p: p['behaviortree_ros2'].__setitem__('sha', '5' * 40),
        lambda p: p['behaviortree_cpp'].__setitem__('allowed_minor_regex', '^4\\.12\\.'),
        lambda p: p['python']['constraints'].__setitem__('numpy', '>=2.4.0,<3'),
        lambda p: (
            p['python']['requirements'].__setitem__('setuptools', '79.0.0'),
            p['python']['constraints'].__setitem__('setuptools', '==79.0.0'),
        ),
    ],
)
def test_contract_id_sensitive_to_runtime_abi_pins(tmp_path, mutate):
    repo = _copy_contract_tree(tmp_path / 'repo')
    baseline = contract_id.compute_contract_id(repo)
    pins_path = repo / 'docker/pins.json'
    pins = json.loads(pins_path.read_text(encoding='utf-8'))
    mutate(pins)
    pins_path.write_text(json.dumps(pins, indent=2), encoding='utf-8')
    assert contract_id.compute_contract_id(repo) != baseline


@pytest.mark.parametrize(
    ('attr', 'new_value'),
    [
        ('CONTRACT_FORMAT_VERSION', 2),
        ('SCENARIO_SCHEMA_VERSIONS', (1, 2, 3)),
        ('LAUNCHER_API_VERSION', 2),
        ('BOOTSTRAP_API_VERSION', 2),
        ('PACKAGE_TAG_API_VERSION', 2),
        ('RUNTIME_ENV_API_VERSION', 2),
    ],
)
def test_contract_id_sensitive_to_platform_meta_versions(tmp_path, monkeypatch, attr, new_value):
    repo = _copy_contract_tree(tmp_path / 'repo')
    baseline = contract_id.compute_contract_id(repo)
    monkeypatch.setattr(platform_meta, attr, new_value)
    assert contract_id.compute_contract_id(repo) != baseline


def test_contract_id_sensitive_to_topic_semantics(tmp_path):
    repo = _copy_contract_tree(tmp_path / 'repo')
    baseline = contract_id.compute_contract_id(repo)

    cam_path = repo / 'src/camera_tools/camera_tools/topics.py'
    cam_orig = cam_path.read_text(encoding='utf-8')
    cam_path.write_text(cam_orig.replace('/camera/image_raw', '/camera/rgb'), encoding='utf-8')
    assert contract_id.compute_contract_id(repo) != baseline
    cam_path.write_text(cam_orig, encoding='utf-8')

    px4_path = repo / 'src/px4_flight_adapter/px4_flight_adapter/topics.py'
    px4_orig = px4_path.read_text(encoding='utf-8')
    px4_path.write_text(px4_orig.replace('/fmu/out/vehicle_status', '/fmu/out/status'), encoding='utf-8')
    assert contract_id.compute_contract_id(repo) != baseline

    px4_path.write_text(
        px4_orig.replace(
            "versioned_px4_topic('/fmu/out/vehicle_status', VehicleStatus)",
            "versioned_px4_topic('/fmu/out/vehicle_status', OffboardControlMode)",
        ),
        encoding='utf-8',
    )
    assert contract_id.compute_contract_id(repo) != baseline

    mutated_rule = px4_orig.replace('{base_topic}_v{version}', '{base_topic}_ver{version}')
    assert mutated_rule != px4_orig
    px4_path.write_text(mutated_rule, encoding='utf-8')
    assert contract_id.compute_contract_id(repo) != baseline


def test_contract_id_insensitive_to_excluded_inputs_and_formatting(tmp_path):
    repo = _copy_contract_tree(tmp_path / 'repo')
    baseline = contract_id.compute_contract_id(repo)

    # Modify the flight node, docs, tests, entrypoints, and env.sh.
    adapter = repo / 'src/px4_flight_adapter/px4_flight_adapter/flight_node.py'
    adapter.write_text('print("adapter v2")\n', encoding='utf-8')
    (repo / 'docs').mkdir()
    (repo / 'docs/guide.md').write_text('# updated\n', encoding='utf-8')
    (repo / 'README.md').write_text('# readme\n', encoding='utf-8')
    (repo / 'tests').mkdir()
    (repo / 'tests/test_extra.py').write_text('def test_ok(): pass\n', encoding='utf-8')
    (repo / 'docker/entrypoint-core.sh').write_text('#!/bin/bash\necho core\n', encoding='utf-8')
    (repo / 'docker/entrypoint-sim.sh').write_text('#!/bin/bash\necho sim\n', encoding='utf-8')
    (repo / 'docker/env.sh').write_text('# env\n', encoding='utf-8')

    # Reformat both topics.py files with comments, docstrings, whitespace, and quote style changes.
    cam_path = repo / 'src/camera_tools/camera_tools/topics.py'
    cam_text = cam_path.read_text(encoding='utf-8')
    cam_body = cam_text.split('\n', 1)[1]
    cam_path.write_text(
        '"""Rewritten docstring."""\n\n# comment\n' + cam_body.replace("'", '"') + '\n# trailing comment\n',
        encoding='utf-8',
    )
    px4_path = repo / 'src/px4_flight_adapter/px4_flight_adapter/topics.py'
    px4_text = px4_path.read_text(encoding='utf-8')
    px4_text = px4_text.replace(
        'def versioned_px4_topic(base_topic, msg_cls):\n',
        'def versioned_px4_topic(base_topic, msg_cls):\n    """New docstring."""\n    # comment\n\n',
    )
    px4_text = px4_text.replace("'", '"') + '\n# trailing\n'
    px4_path.write_text(px4_text, encoding='utf-8')

    # Mutate excluded pins.
    pins_path = repo / 'docker/pins.json'
    pins = json.loads(pins_path.read_text(encoding='utf-8'))
    pins['tools_base_image'] = 'python:3.14-slim-trixie@sha256:' + '9' * 64
    pins['px4']['repo'] = 'https://example.invalid/px4.git'
    pins['px4_msgs']['repo'] = 'https://example.invalid/px4_msgs.git'
    pins['behaviortree_ros2']['repo'] = 'https://example.invalid/bt.git'
    pins['python']['requirements']['pytest'] = '9.9.9'
    pins['python']['requirements']['PyYAML'] = '6.9.9'
    pins['python']['constraints']['iniconfig'] = '==9.9.9'
    pins['python']['constraints']['packaging'] = '==99.0'
    pins['python']['constraints']['pluggy'] = '==9.9.9'
    pins['python']['constraints']['Pygments'] = '==9.9.9'
    pins_path.write_text(json.dumps(pins, indent=2), encoding='utf-8')

    assert contract_id.compute_contract_id(repo) == baseline


def test_contract_id_fails_closed_on_invalid_inputs(tmp_path):
    # Missing CMakeLists.txt.
    missing = _copy_contract_tree(tmp_path / 'missing')
    (missing / 'src/flight_interfaces/CMakeLists.txt').unlink()
    with pytest.raises(ValueError, match=r'CMakeLists\.txt'):
        contract_id.compute_contract_id(missing)

    # Empty msg/ directory.
    empty_msg = _copy_contract_tree(tmp_path / 'empty_msg')
    for msg in (empty_msg / 'src/flight_interfaces/msg').iterdir():
        msg.unlink()
    with pytest.raises(ValueError, match='must not be empty'):
        contract_id.compute_contract_id(empty_msg)

    # Symlink in docker/patches/.
    sym_patch = _copy_contract_tree(tmp_path / 'sym_patch')
    (sym_patch / 'docker/patches/link.patch').symlink_to(sym_patch / 'docker/bt-source.sh')
    with pytest.raises(ValueError, match='symlink'):
        contract_id.compute_contract_id(sym_patch)

    # Missing required pin field.
    bad_pins = _copy_contract_tree(tmp_path / 'bad_pins')
    pins_path = bad_pins / 'docker/pins.json'
    pins = json.loads(pins_path.read_text(encoding='utf-8'))
    del pins['python']['constraints']['numpy']
    pins_path.write_text(json.dumps(pins), encoding='utf-8')
    with pytest.raises(ValueError, match='numpy'):
        contract_id.compute_contract_id(bad_pins)

    # Unsupported statement in topics.py.
    bad_topics = _copy_contract_tree(tmp_path / 'bad_topics')
    cam_path = bad_topics / 'src/camera_tools/camera_tools/topics.py'
    cam_path.write_text(cam_path.read_text(encoding='utf-8') + '\nprint("side effect")\n', encoding='utf-8')
    with pytest.raises(ValueError, match='Unsupported statement'):
        contract_id.compute_contract_id(bad_topics)

    # CLI exits non-zero on failure.
    res = subprocess.run(
        [sys.executable, str(ROOT / 'tools/contract_id.py'), '--root', str(missing)],
        capture_output=True,
        text=True,
    )
    assert res.returncode == 1
    assert 'CMakeLists.txt' in res.stderr


def test_cross_arch_abi_parity_ignores_ros_bloom_timestamps_only():
    amd64 = {
        'ros-lyrical-behaviortree-cpp': '4.11.2-1resolute.20261215.234912',
        'ros-lyrical-rclcpp': '32.0.7-1resolute.20261215.224951',
        'ros-lyrical-cv-bridge': '4.1.0-3resolute.20261215.234643',
        'python3-opencv': '4.10.0+dfsg-1',
        'python3-numpy': '2.3.5-1',
    }
    arm64 = {
        'ros-lyrical-behaviortree-cpp': '4.11.2-1resolute.20261215.235535',
        'ros-lyrical-rclcpp': '32.0.7-1resolute.20261215.224942',
        'ros-lyrical-cv-bridge': '4.1.0-3resolute.20261216.083119',
        'python3-opencv': '4.10.0+dfsg-1',
        'python3-numpy': '2.3.5-1',
    }
    assert contract_id.check_cross_arch_abi_parity(amd64, arm64) == []
    assert contract_id.normalize_abi_version('ros-lyrical-rclcpp', amd64['ros-lyrical-rclcpp']) == '32.0.7-1resolute'

    # Debian revision bump fails even when timestamps differ.
    bad_rev = dict(arm64, **{'ros-lyrical-cv-bridge': '4.1.0-4resolute.20261216.083119'})
    assert len(contract_id.check_cross_arch_abi_parity(amd64, bad_rev)) == 1

    # Non-ROS package timestamp difference fails closed.
    bad_non_ros = dict(arm64, **{'python3-opencv': '4.10.0+dfsg-1.20261216.083119'})
    assert len(contract_id.check_cross_arch_abi_parity(amd64, bad_non_ros)) == 1

    # Missing package fails closed.
    missing_pkg = dict(arm64)
    missing_pkg.pop('python3-numpy')
    assert 'missing in arm64' in contract_id.check_cross_arch_abi_parity(amd64, missing_pkg)[0]


def test_contract_id_rejects_malformed_pins_empty_topics_and_shadowing(tmp_path):
    # Missing required superbuild key.
    missing_sb = _copy_contract_tree(tmp_path / 'missing_sb')
    pins_path = missing_sb / 'docker/pins.json'
    pins = json.loads(pins_path.read_text(encoding='utf-8'))
    del pins['micro_xrce_dds_agent']['superbuild']['fastdds_sha']
    pins_path.write_text(json.dumps(pins), encoding='utf-8')
    with pytest.raises(ValueError, match='superbuild'):
        contract_id.compute_contract_id(missing_sb)

    # Malformed PX4 SHA.
    bad_sha = _copy_contract_tree(tmp_path / 'bad_sha')
    pins_path = bad_sha / 'docker/pins.json'
    pins = json.loads(pins_path.read_text(encoding='utf-8'))
    pins['px4']['sha'] = 'bad'
    pins_path.write_text(json.dumps(pins), encoding='utf-8')
    with pytest.raises(ValueError, match=r'px4\.sha'):
        contract_id.compute_contract_id(bad_sha)

    # Tag-only base_image.
    tag_only = _copy_contract_tree(tmp_path / 'tag_only')
    pins_path = tag_only / 'docker/pins.json'
    pins = json.loads(pins_path.read_text(encoding='utf-8'))
    pins['base_image'] = 'ros:lyrical-ros-base-resolute'
    pins_path.write_text(json.dumps(pins), encoding='utf-8')
    with pytest.raises(ValueError, match='base_image'):
        contract_id.compute_contract_id(tag_only)

    # Missing or mismatched setuptools constraint.
    no_st = _copy_contract_tree(tmp_path / 'no_st')
    pins_path = no_st / 'docker/pins.json'
    pins = json.loads(pins_path.read_text(encoding='utf-8'))
    del pins['python']['constraints']['setuptools']
    pins_path.write_text(json.dumps(pins), encoding='utf-8')
    with pytest.raises(ValueError, match='setuptools'):
        contract_id.compute_contract_id(no_st)

    bad_st = _copy_contract_tree(tmp_path / 'bad_st')
    pins_path = bad_st / 'docker/pins.json'
    pins = json.loads(pins_path.read_text(encoding='utf-8'))
    pins['python']['constraints']['setuptools'] = '==79.0.0'
    pins_path.write_text(json.dumps(pins), encoding='utf-8')
    with pytest.raises(ValueError, match='setuptools'):
        contract_id.compute_contract_id(bad_st)

    # Empty camera topic literal.
    empty_cam = _copy_contract_tree(tmp_path / 'empty_cam')
    cam_path = empty_cam / 'src/camera_tools/camera_tools/topics.py'
    cam_path.write_text(cam_path.read_text(encoding='utf-8').replace('/camera/image_raw', ''), encoding='utf-8')
    with pytest.raises(ValueError, match='non-empty string'):
        contract_id.compute_contract_id(empty_cam)

    # Post-definition import rebinding versioned_px4_topic.
    shadowed = _copy_contract_tree(tmp_path / 'shadowed')
    px4_path = shadowed / 'src/px4_flight_adapter/px4_flight_adapter/topics.py'
    px4_path.write_text(
        px4_path.read_text(encoding='utf-8') + '\nfrom other import versioned_px4_topic\n',
        encoding='utf-8',
    )
    with pytest.raises(ValueError, match='Shadowed binding'):
        contract_id.compute_contract_id(shadowed)
