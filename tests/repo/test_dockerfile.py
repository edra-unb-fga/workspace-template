import ast
import json
import os
import re
import subprocess
from pathlib import Path

import pytest

import edra_pytest
import packages
import platform_meta
import yamlio

pytestmark = pytest.mark.repo


ROOT = edra_pytest.repo_root()


def _pins():
    return json.loads((ROOT / 'docker/pins.json').read_text())


def _logical_instructions(path: Path) -> list[str]:
    """Return Dockerfile logical instructions with backslash continuations joined."""
    instructions: list[str] = []
    buf: list[str] = []
    for raw in path.read_text(encoding='utf-8').splitlines():
        line = raw.strip()
        if not line or line.startswith('#'):
            continue
        if line.endswith('\\'):
            buf.append(line[:-1].rstrip())
        else:
            buf.append(line)
            instructions.append(' '.join(buf))
            buf = []
    if buf:
        instructions.append(' '.join(buf))
    return instructions


def _stages(path: Path) -> list[tuple[str, list[str]]]:
    stages: list[tuple[str, list[str]]] = []
    current_name = None
    current_instrs: list[str] = []
    for instr in _logical_instructions(path):
        match = re.match(r'^FROM\s+\S+\s+AS\s+(\S+)$', instr)
        if match:
            if current_name is not None:
                stages.append((current_name, current_instrs))
            current_name = match.group(1)
            current_instrs = [instr]
        else:
            current_instrs.append(instr)
    if current_name is not None:
        stages.append((current_name, current_instrs))
    return stages


def _find_index(instructions: list[str], predicate, description: str) -> int:
    for idx, instr in enumerate(instructions):
        if predicate(instr):
            return idx
    raise AssertionError(f'Missing expected instruction: {description}')


def _copies_package(instruction, package):
    return instruction.startswith('COPY ') and f'src/{package}' in instruction.split()[1:-1]


def _copied_src_paths(instructions: list[str]) -> list[tuple[int, str]]:
    found: list[tuple[int, str]] = []
    for idx, instr in enumerate(instructions):
        if not instr.startswith('COPY '):
            continue
        tokens = instr.split()[1:-1]
        for tok in tokens:
            if tok.startswith('src/'):
                found.append((idx, tok.rstrip('/')))
    return found


def _build_layers(instructions: list[str]) -> list[tuple[int, list[str]]]:
    layers: list[tuple[int, list[str]]] = []
    for idx, instr in enumerate(instructions):
        if instr.startswith('RUN ') and 'colcon build' in instr and '--packages-select ' in instr:
            pkgs = instr.partition('--packages-select ')[2].partition(' --')[0].split()
            if pkgs != ['px4_msgs']:
                layers.append((idx, pkgs))
    return layers


def test_package_copy_requires_an_exact_source_path():
    copy = 'COPY src/pad_detector /opt/reference/src/pad'
    assert _copies_package(copy, 'pad_detector')
    assert not _copies_package(copy, 'pad')


def test_dockerfile_split_stages_isolation_and_package_coverage():
    assert not (ROOT / 'docker/packages.json').exists()
    assert 'packages.json' not in (ROOT / 'tools/demo').read_text(encoding='utf-8')
    grouped = packages.by_service(ROOT)
    core_pkgs = grouped['core']
    sim_pkgs = grouped['sim']
    assert grouped['core-vision'] == []

    assert not (ROOT / 'docker' / 'Dockerfile.arm64').exists()
    assert not (ROOT / 'docker' / 'entrypoint.sh').exists()
    assert (ROOT / 'docker' / 'entrypoint-core.sh').is_file()
    assert (ROOT / 'docker' / 'entrypoint-sim.sh').is_file()

    app_deps = (ROOT / 'docker' / 'application-dependencies.sh').read_text(encoding='utf-8')
    assert 'rviz' not in app_deps

    dockerfile_path = ROOT / 'docker' / 'Dockerfile'
    dockerfile_text = dockerfile_path.read_text(encoding='utf-8')
    assert 'vision-install' not in dockerfile_text
    assert 'vision-source.sh' not in dockerfile_text
    assert not (ROOT / 'docker' / 'vision-source.sh').exists()
    assert not (ROOT / 'docker' / 'vision-requirements.txt').exists()
    assert not (ROOT / 'docker' / 'patches' / 'cv-bridge-opencv5.patch').exists()

    stages = _stages(dockerfile_path)
    stage_names = [name for name, _ in stages]
    assert stage_names[:2] == ['core-base', 'core']
    assert stage_names[-4:] == ['sim-base', 'sim-px4', 'sim-agent', 'sim']
    assert set(stage_names[2:-4]) <= {'core-vision'}
    stage_map = dict(stages)
    for service in ('core', 'sim'):
        assert f'ENV EDRA_SERVICE={service}' in stage_map[service]
        assert 'ENV PIP_CONSTRAINT=/opt/reference/docker/constraints.txt' in stage_map[service]
        assert any(
            step.startswith('COPY ') and 'docker/env.sh' in step.split() and step.endswith(' /opt/reference/docker/')
            for step in stage_map[service]
        )
        for helper in ('tools/yamlio.py', 'tools/edra_pytest.py', 'tools/packages.py', 'tools/platform_meta.py'):
            assert any(
                step.startswith('COPY ') and helper in step.split() and step.endswith(' /opt/reference/tools/')
                for step in stage_map[service]
            ), f'Missing {helper} COPY in {service} stage'

    # Linear chains ensure GHA mode=min caches every layer cleanly and core precedes sim.
    assert stage_map['core'][0] == 'FROM core-base AS core'
    assert stage_map['sim-px4'][0] == 'FROM sim-base AS sim-px4'
    assert stage_map['sim-agent'][0] == 'FROM sim-px4 AS sim-agent'
    assert stage_map['sim'][0] == 'FROM sim-agent AS sim'

    core_all = stage_map['core-base'] + stage_map['core']
    core_text = '\n'.join(core_all)
    assert not any(re.match(r'^COPY\s+\.\s', s) for s in core_all)
    for forbidden_sim_pkg in sim_pkgs:
        assert not re.search(rf'\b{re.escape(forbidden_sim_pkg.name)}\b', core_text), (
            f'sim package {forbidden_sim_pkg.name} leaked into core'
        )
    for forbidden in (
        '/opt/px4',
        'gz-jetty',
        'ros-lyrical-rviz2',
        'ros-lyrical-ros-gz-bridge',
        'ros-lyrical-vision-msgs-rviz-plugins',
        'MicroXRCEAgent',
        'prepare_sim.py',
        'bridge.py',
        'tools/bin',
    ):
        assert forbidden not in core_text, f'forbidden simulator dependency {forbidden} leaked into core'

    assert 'ARG TARGETARCH' in stage_map['core-base']
    idx_px4_clone = _find_index(
        core_all,
        lambda s: s.startswith('RUN ') and 'px4_msgs.git' in s and _pins()['px4_msgs']['sha'] in s,
        'clone px4_msgs at pinned v1.18.0 SHA',
    )
    idx_px4_build = _find_index(
        core_all,
        lambda s: s.startswith('RUN ')
        and 'source /opt/ros/lyrical/setup.bash' in s
        and 'colcon build' in s
        and '--packages-select px4_msgs' in s
        and '--symlink-install' in s,
        'pre-build px4_msgs',
    )
    idx_app_deps = _find_index(
        core_all,
        lambda s: s.startswith('COPY ') and 'application-dependencies.sh' in s,
        'copy application-dependencies.sh',
    )
    idx_req_copy = _find_index(
        core_all,
        lambda s: s.startswith('COPY ')
        and 'docker/requirements.txt' in s
        and 'docker/constraints.txt' in s
        and 'docker/check-bt-version.sh' in s
        and '/opt/reference/docker/' in s,
        'copy requirements and check-bt-version.sh',
    )
    idx_req_run = _find_index(
        core_all,
        lambda s: s.startswith('RUN ')
        and '-r /opt/reference/docker/requirements.txt' in s
        and '-c /opt/reference/docker/constraints.txt' in s
        and '/opt/reference/docker/check-bt-version.sh' in s,
        'pip install requirements and check BT version',
    )
    idx_core_ep_copy = _find_index(
        core_all,
        lambda s: s.startswith('COPY ') and 'docker/entrypoint-core.sh' in s,
        'copy core entrypoint',
    )
    idx_core_chmod = _find_index(
        core_all,
        lambda s: s.startswith('RUN chmod +x ') and '/opt/reference/docker/entrypoint-core.sh' in s,
        'chmod core entrypoint',
    )
    assert core_all[-1] == 'ENTRYPOINT ["/opt/reference/docker/entrypoint-core.sh"]'
    assert idx_px4_clone < idx_px4_build < idx_app_deps < idx_req_copy < idx_req_run < idx_core_ep_copy < idx_core_chmod

    # Compare the union of Dockerfile COPY paths and colcon build layers against <edra_service> discovery.
    core_copies = _copied_src_paths(core_all)
    core_copy_idx = {path: idx for idx, path in core_copies}
    assert len(core_copy_idx) == len(core_copies), 'Duplicate core COPY src/ path'
    core_layers = _build_layers(core_all)
    assert len(core_layers) == 2
    assert set(core_layers[0][1]) == {
        'flight_interfaces',
        'target_interfaces',
        'mission_executor',
        'downstream_example',
    }
    assert set(core_layers[1][1]) == {
        'px4_flight_adapter',
        'reference_missions',
        'node_tools',
        'camera_tools',
        'aruco_perception',
        'pad_perception',
        'target_map',
    }
    core_layer_names = [pkg for _, layer in core_layers for pkg in layer]
    core_set = {pkg.name for pkg in core_pkgs}
    core_paths = {pkg.path for pkg in core_pkgs}
    assert set(core_copy_idx) == core_paths
    assert len(core_layer_names) == len(set(core_layer_names))
    assert set(core_layer_names) == core_set
    pkg_build_idx = {}
    for layer_idx, layer_pkgs in core_layers:
        assert idx_req_run < layer_idx < idx_core_ep_copy
        assert '--symlink-install' in core_all[layer_idx]
        for pkg_name in layer_pkgs:
            pkg_build_idx[pkg_name] = layer_idx
    for pkg in core_pkgs:
        assert idx_req_run < core_copy_idx[pkg.path] < pkg_build_idx[pkg.name]
    assert pkg_build_idx['flight_interfaces'] < pkg_build_idx['px4_flight_adapter']
    assert pkg_build_idx['flight_interfaces'] < pkg_build_idx['reference_missions']

    # Check sim stage isolation, caching, and package coverage.
    sim_all = stage_map['sim-base'] + stage_map['sim-px4'] + stage_map['sim-agent'] + stage_map['sim']
    sim_final = stage_map['sim']
    assert not any(re.match(r'^COPY\s+\.\s', s) for s in sim_all)
    sim_text = '\n'.join(sim_all)
    for forbidden_core_pkg in core_pkgs:
        assert not re.search(rf'\b{re.escape(forbidden_core_pkg.name)}\b', sim_text), (
            f'core package {forbidden_core_pkg.name} leaked into sim'
        )

    idx_sim_req = _find_index(
        sim_final,
        lambda s: s.startswith('RUN ') and '-r /opt/reference/docker/requirements.txt' in s,
        'pip install requirements in sim',
    )
    idx_sim_ep_copy = _find_index(
        sim_final,
        lambda s: s.startswith('COPY ') and 'docker/entrypoint-sim.sh' in s,
        'copy sim entrypoint',
    )
    idx_sim_chmod = _find_index(
        sim_final,
        lambda s: s.startswith('RUN chmod +x ')
        and '/opt/reference/docker/entrypoint-sim.sh' in s
        and '/opt/reference/tools/bin/gz' in s,
        'chmod sim entrypoint and gz wrapper',
    )
    assert sim_final[-1] == 'ENTRYPOINT ["/opt/reference/docker/entrypoint-sim.sh"]'
    sim_copies = _copied_src_paths(sim_final)
    sim_copy_idx = {path: idx for idx, path in sim_copies}
    assert len(sim_copy_idx) == len(sim_copies), 'Duplicate sim COPY src/ path'
    sim_layers = _build_layers(sim_final)
    sim_layer_names = [pkg for _, layer in sim_layers for pkg in layer]
    sim_set = {pkg.name for pkg in sim_pkgs}
    sim_paths = {pkg.path for pkg in sim_pkgs}
    assert set(sim_copy_idx) == sim_paths
    assert len(sim_layer_names) == len(set(sim_layer_names))
    assert set(sim_layer_names) == sim_set
    sim_build_idx = {}
    for layer_idx, layer_pkgs in sim_layers:
        assert idx_sim_req < layer_idx < idx_sim_ep_copy < idx_sim_chmod
        assert '--symlink-install' in sim_final[layer_idx]
        for pkg_name in layer_pkgs:
            sim_build_idx[pkg_name] = layer_idx
    for pkg in sim_pkgs:
        assert idx_sim_req < sim_copy_idx[pkg.path] < sim_build_idx[pkg.name]
    assert core_set.isdisjoint(sim_set)


def _assert_bounded_jobs_snippet(text: str, label: str) -> None:
    assert '-j2' not in text, f'{label} still hardcodes -j2'
    assert 'jobs=$(nproc)' in text, f'{label} must compute jobs from nproc'
    cap_matches = re.findall(r'\(\(\s*jobs\s*>\s*(\d+)\s*\)\).*?jobs=(\d+)', text)
    assert cap_matches, f'{label} must cap parallel jobs'
    for cond_cap, assign_cap in cap_matches:
        assert int(cond_cap) == int(assign_cap)
        assert 1 <= int(assign_cap) <= 4
    for literal in re.findall(r'-j(\d+)', text):
        assert int(literal) <= 4


def test_bounded_build_parallelism_and_agent_isolation_in_dockerfile():
    stage_map = dict(_stages(ROOT / 'docker' / 'Dockerfile'))
    sim_px4_instrs = stage_map['sim-px4']
    sim_agent_instrs = stage_map['sim-agent']
    jetty_idx = _find_index(
        sim_px4_instrs,
        lambda s: s.startswith('RUN ') and 'gz-jetty-sim-cli' in s and 'apt-get install' in s,
        'cached OSRF Gazebo Jetty apt install instruction',
    )
    px4_idx = _find_index(
        sim_px4_instrs,
        lambda s: s.startswith('RUN ') and 'make px4_sitl_default -j"$jobs"' in s,
        'bounded PX4 SITL build instruction',
    )
    assert jetty_idx < px4_idx
    px4_instr = sim_px4_instrs[px4_idx]
    for snippet in (
        '--no-sim-tools',
        'PIP_NO_CACHE_DIR=1',
        '/opt/px4-stage/build/px4_sitl_default/src/modules/simulation/gz_plugins',
        '/opt/px4/build/px4_sitl_default/bin',
        '/opt/px4/build/px4_sitl_default/etc',
        '/opt/px4/build/px4_sitl_default/rootfs',
        '/opt/px4/Tools/simulation/gz/models',
        '/opt/px4/Tools/simulation/gz/worlds',
        '/opt/px4/Tools/simulation/gz/server.config',
        '/opt/px4/LICENSE',
        'cd / && rm -rf /opt/px4 && mv /opt/px4-stage /opt/px4',
        'find /opt/px4 -xtype l',
        'ldd /opt/px4/build/px4_sitl_default/bin/px4 /opt/px4/build/px4_sitl_default/src/modules/simulation/gz_plugins/*.so',
        "! grep -q 'not found'",
    ):
        assert snippet in px4_instr, f'Missing {snippet!r} in sim-px4 combined RUN'
    agent_instr = sim_agent_instrs[
        _find_index(
            sim_agent_instrs,
            lambda s: s.startswith('RUN ') and 'cmake --build build -j"$jobs"' in s,
            'bounded Micro-XRCE-DDS-Agent build instruction',
        )
    ]
    assert '-DUAGENT_SUPERBUILD=ON' in agent_instr
    assert '-DCMAKE_INSTALL_PREFIX=/opt/microxrce-install' in agent_instr
    assert '/usr/local/bin/MicroXRCEAgent' in agent_instr
    assert 'cp /opt/microxrce/LICENSE /opt/microxrce-install/LICENSE' in agent_instr
    assert 'cd / && rm -rf /opt/microxrce' in agent_instr
    assert 'LD_LIBRARY_PATH=/opt/microxrce-install/lib ldd /opt/microxrce-install/bin/MicroXRCEAgent' in agent_instr
    assert "! grep -q 'not found'" in agent_instr
    for sha in _pins()['micro_xrce_dds_agent']['superbuild'].values():
        assert sha in agent_instr

    _assert_bounded_jobs_snippet(px4_instr, 'PX4 SITL RUN instruction')
    _assert_bounded_jobs_snippet(agent_instr, 'Micro-XRCE-DDS-Agent RUN instruction')


def _ast_sim_test_files() -> set[str]:
    sim_files: set[str] = set()
    for path in sorted((ROOT / 'tests').rglob('test_*.py')):
        if 'fixtures' in path.parts:
            continue
        rel = path.relative_to(ROOT)
        if rel.parts[:2] == ('tests', 'repo'):
            continue
        tree = ast.parse(path.read_text(encoding='utf-8'))
        has_sim = False
        for node in ast.walk(tree):
            if (
                isinstance(node, ast.Attribute)
                and node.attr == 'sim'
                and isinstance(node.value, ast.Attribute)
                and node.value.attr == 'mark'
            ):
                has_sim = True
                break
        if has_sim:
            sim_files.add(rel.as_posix())
    return sim_files


def test_dockerfile_tests_copy_isolation_and_sim_ast_parity():
    stage_map = dict(_stages(ROOT / 'docker' / 'Dockerfile'))
    for service in ('core', 'sim'):
        copies = [instr for instr in stage_map[service] if instr.startswith('COPY ')]
        for instr in copies:
            sources = instr.split()[1:-1]
            assert 'tests' not in sources and 'tests/' not in sources, f'Broad COPY tests in {service}: {instr}'
            assert not any(src == 'tests/repo' or src.startswith('tests/repo/') for src in sources), (
                f'tests/repo leaked into {service}: {instr}'
            )

    core_test_copies = [
        (src, instr.split()[-1])
        for instr in stage_map['core']
        if instr.startswith('COPY ')
        for src in instr.split()[1:-1]
        if src.startswith('tests/')
    ]
    assert core_test_copies == [
        ('tests/conftest.py', '/opt/reference/tests/'),
        ('tests/platform', '/opt/reference/tests/platform'),
        ('tests/reference', '/opt/reference/tests/reference'),
    ]

    sim_test_copies = [
        (src, instr.split()[-1])
        for instr in stage_map['sim']
        if instr.startswith('COPY ')
        for src in instr.split()[1:-1]
        if src.startswith('tests/')
    ]
    expected_sim_files = _ast_sim_test_files()
    assert expected_sim_files == {
        'tests/platform/test_bridge.py',
        'tests/platform/test_gz_env.py',
        'tests/platform/test_px4_settings.py',
        'tests/platform/test_sim_assets.py',
        'tests/reference/test_reference_assets.py',
    }
    sim_copy_map = dict(sim_test_copies)
    assert len(sim_copy_map) == len(sim_test_copies)
    assert set(sim_copy_map) == {'tests/conftest.py'} | expected_sim_files
    assert sim_copy_map['tests/conftest.py'] == '/opt/reference/tests/'
    for rel in expected_sim_files:
        expected_dest = f'/opt/reference/{Path(rel).parent.as_posix()}/'
        assert sim_copy_map[rel] == expected_dest


def test_dockerfiles_define_labels_and_platform_meta_late():
    default_args = {
        'ARG EDRA_VERSION=dev',
        'ARG EDRA_REVISION=0000000000000000000000000000000000000000',
    }
    main_stages = dict(_stages(ROOT / 'docker' / 'Dockerfile'))
    for service, abi_attr in (('core', 'CORE_ABI_APT_PACKAGES'), ('sim', 'SIM_ABI_APT_PACKAGES')):
        instrs = main_stages[service]
        assert default_args <= set(instrs), f'Missing safe-default ARGs in {service}'
        idx_last_copy = max(i for i, s in enumerate(instrs) if s.startswith('COPY '))
        idx_arg = min(i for i, s in enumerate(instrs) if s.startswith('ARG EDRA_VERSION='))
        idx_label = _find_index(instrs, lambda s: s.startswith('LABEL '), f'LABEL in {service}')
        idx_meta = _find_index(
            instrs,
            lambda s: s.startswith('RUN ') and 'PLATFORM_META_PATH' in s and 'validate_platform_meta' in s,
            f'platform-meta.json RUN in {service}',
        )
        idx_workdir = _find_index(instrs, lambda s: s == 'WORKDIR /opt/reference', f'WORKDIR in {service}')
        assert idx_last_copy < idx_arg < idx_label < idx_meta < idx_workdir
        label_instr = instrs[idx_label]
        for key in platform_meta.REQUIRED_IMAGE_LABELS:
            assert f'{key}=' in label_instr, f'Missing label {key} in {service}'
        assert f'org.edra.platform.service="{service}"' in label_instr
        meta_instr = instrs[idx_meta]
        assert 'dpkg-query' in meta_instr and abi_attr in meta_instr
        if service == 'sim':
            assert 'px4_binary_sha256' in meta_instr and '/opt/px4/build/px4_sitl_default/bin/px4' in meta_instr
        else:
            assert 'px4_binary_sha256' not in meta_instr

    ((tools_stage, tools_instrs),) = _stages(ROOT / 'docker/tools/Dockerfile')
    assert tools_stage == 'tools'
    assert default_args <= set(tools_instrs)
    idx_tools_label = _find_index(tools_instrs, lambda s: s.startswith('LABEL '), 'LABEL in tools')
    for key in platform_meta.REQUIRED_IMAGE_LABELS:
        assert f'{key}=' in tools_instrs[idx_tools_label]
    assert 'org.edra.platform.service="tools"' in tools_instrs[idx_tools_label]
    assert idx_tools_label < len(tools_instrs) - 1

    ((plat_stage, plat_instrs),) = _stages(ROOT / 'docker/platform/Dockerfile')
    assert plat_stage == 'platform'
    assert plat_instrs[0] == 'FROM scratch AS platform'
    assert 'COPY platform/ /platform' in plat_instrs
    assert default_args <= set(plat_instrs)
    idx_plat_label = _find_index(plat_instrs, lambda s: s.startswith('LABEL '), 'LABEL in platform')
    for key in platform_meta.REQUIRED_IMAGE_LABELS:
        assert f'{key}=' in plat_instrs[idx_plat_label]
    assert 'org.edra.platform.service="platform"' in plat_instrs[idx_plat_label]


def _write_pkg(root: Path, rel_path: str, name: str, service: str) -> Path:
    manifest = root / rel_path / 'package.xml'
    manifest.parent.mkdir(parents=True, exist_ok=True)
    manifest.write_text(
        f'<?xml version="1.0"?>\n<package format="3"><name>{name}</name>'
        f'<export><build_type>ament_cmake</build_type><edra_service>{service}</edra_service></export></package>\n',
        encoding='utf-8',
    )
    return manifest


def test_check_core_isolation_accepts_clean_and_rejects_leaks(tmp_path):
    script = ROOT / 'tools/check_core_isolation.sh'
    fake_root = tmp_path / 'root'
    (fake_root / 'opt/reference/src').mkdir(parents=True)
    checkout = tmp_path / 'checkout'
    _write_pkg(checkout, 'src/core_app', 'core_app', 'core')
    _write_pkg(checkout, 'src/reference_sim', 'reference_sim', 'sim')
    _write_pkg(checkout, 'src/sim/extra_sim', 'extra_sim', 'sim')
    ignored = _write_pkg(checkout, 'src/ignored_sim', 'ignored_sim', 'sim')
    (ignored.parent / 'COLCON_IGNORE').touch()
    stub_bin = tmp_path / 'bin'
    stub_bin.mkdir()
    dpkg = stub_bin / 'dpkg-query'
    dpkg.write_text("""#!/usr/bin/env bash
pkg="${@: -1}"
if [[ "${STUB_DPKG_MODE:-clean}" == "installed" && "$pkg" == "gz-jetty-sim" ]]; then
  echo "installed"
  exit 0
elif [[ "${STUB_DPKG_MODE:-clean}" == "error" ]]; then
  echo "dpkg database locked" >&2
  exit 2
elif [[ "${STUB_DPKG_MODE:-clean}" == "unexpected-rc1" ]]; then
  echo "unexpected failure" >&2
  exit 1
elif [[ "$pkg" == "ros-lyrical-rviz2" ]]; then
  echo "not-installed"
  exit 0
fi
echo "dpkg-query: no packages found matching $pkg" >&2
exit 1
""")
    dpkg.chmod(0o755)
    base_env = os.environ | {
        'PATH': f'{stub_bin}:{os.environ["PATH"]}',
        'REFERENCE_ISOLATION_ROOT': str(fake_root),
    }

    clean = subprocess.run([script, checkout], capture_output=True, text=True, env=base_env)
    assert clean.returncode == 0, clean.stderr
    assert 'CORE_ISOLATION_OK' in clean.stdout

    missing = subprocess.run([script, tmp_path / 'absent'], capture_output=True, text=True, env=base_env)
    assert missing.returncode != 0 and 'Missing src/' in missing.stderr

    # Malformed manifest fails closed.
    bad_checkout = tmp_path / 'bad-checkout'
    bad_manifest = bad_checkout / 'src/bad_pkg/package.xml'
    bad_manifest.parent.mkdir(parents=True)
    bad_manifest.write_text('<package><name>bad_pkg</name>', encoding='utf-8')
    invalid = subprocess.run([script, bad_checkout], capture_output=True, text=True, env=base_env)
    assert invalid.returncode != 0 and 'Malformed package manifest' in invalid.stderr

    # Dangling symlink in checkout src/ fails closed.
    dangling_checkout = tmp_path / 'dangling-checkout'
    (dangling_checkout / 'src').mkdir(parents=True)
    (dangling_checkout / 'src/broken').symlink_to('/nonexistent-target')
    dangling_src = subprocess.run([script, dangling_checkout], capture_output=True, text=True, env=base_env)
    assert dangling_src.returncode != 0 and 'Dangling symlink' in dangling_src.stderr

    # Missing or invalid <edra_service> fails closed.
    bad_svc_checkout = tmp_path / 'bad-svc'
    _write_pkg(bad_svc_checkout, 'src/bad_svc', 'bad_svc', 'unknown')
    bad_svc = subprocess.run([script, bad_svc_checkout], capture_output=True, text=True, env=base_env)
    assert bad_svc.returncode != 0 and 'Invalid <edra_service>' in bad_svc.stderr

    # Empty sim group is allowed for downstream checkouts.
    empty_sim = tmp_path / 'empty-sim'
    _write_pkg(empty_sim, 'src/only_core', 'only_core', 'core')
    assert subprocess.run([script, empty_sim], capture_output=True, text=True, env=base_env).returncode == 0

    for rel in ('opt/microxrce-install', 'opt/reference/src/extra_sim', 'opt/reference/src/sim/extra_sim'):
        leak = fake_root / rel
        leak.mkdir(parents=True)
        res = subprocess.run([script, checkout], capture_output=True, text=True, env=base_env)
        assert res.returncode != 0 and rel in res.stderr
        leak.rmdir()
    (fake_root / 'opt/reference/src/sim').rmdir()

    dangling = fake_root / 'opt/reference/src/extra_sim'
    dangling.symlink_to('/nonexistent-target')
    res = subprocess.run([script, checkout], capture_output=True, text=True, env=base_env)
    assert res.returncode != 0 and 'extra_sim' in res.stderr
    dangling.unlink()

    fake_gz = stub_bin / 'gz'
    fake_gz.write_text('#!/usr/bin/env bash\nexit 0\n')
    fake_gz.chmod(0o755)
    res = subprocess.run([script, checkout], capture_output=True, text=True, env=base_env)
    assert res.returncode != 0 and 'forbidden simulator executable present in core: gz' in res.stderr
    fake_gz.unlink()

    for mode, expected in (
        ('installed', 'forbidden simulator package present in core: gz-jetty-sim'),
        ('error', 'failed to query package status'),
        ('unexpected-rc1', 'failed to query package status'),
    ):
        res = subprocess.run(
            [script, checkout], capture_output=True, text=True, env=base_env | {'STUB_DPKG_MODE': mode}
        )
        assert res.returncode != 0 and expected in res.stderr


def test_cpp_warnings_are_private_to_owned_targets_and_werror_is_opt_in():
    for package, targets in (
        (
            'mission_executor',
            ('mission_runner', 'flight_nodes', 'mission_nodes', 'target_nodes', 'test_mission_executor'),
        ),
        ('downstream_example', ('example_nodes',)),
    ):
        cmake = (ROOT / 'src' / package / 'CMakeLists.txt').read_text()
        assert 'option(EDRA_WERROR "Treat warnings as errors" OFF)' in cmake
        assert 'add_compile_options(' not in cmake
        for target in targets:
            assert (
                f'target_compile_options({target} PRIVATE -Wall -Wextra -Wpedantic $<$<BOOL:${{EDRA_WERROR}}>:-Werror>)'
            ) in cmake
    interfaces = (ROOT / 'src/flight_interfaces/CMakeLists.txt').read_text()
    for flag in ('EDRA_WERROR', '-Wall', '-Wextra', '-Wpedantic', '-Werror'):
        assert flag not in interfaces
    assert '-DEDRA_WERROR=ON' not in (ROOT / 'docker/Dockerfile').read_text()


def test_licenses_travel_with_edra_code():
    stages = dict(_stages(ROOT / 'docker/Dockerfile'))
    for name in ('core', 'sim'):
        assert 'COPY LICENSE /opt/reference/LICENSE' in stages[name]
    assert 'COPY LICENSE /opt/edra-tools/LICENSE' in _logical_instructions(ROOT / 'docker/tools/Dockerfile')
    assert (ROOT / 'example_workspace/LICENSE').read_bytes() == (ROOT / 'LICENSE').read_bytes()


def test_the_drones_images_use_the_same_base_and_agent_as_the_platforms():
    platform, drone = (ROOT / name for name in ('docker/Dockerfile', 'drone/Dockerfile'))

    def agent(path):
        [found] = [line for line in _logical_instructions(path) if 'Micro-XRCE-DDS-Agent.git' in line]
        return found

    assert agent(drone) == agent(platform)
    bases = {line.split()[1] for line in _logical_instructions(drone) if line.startswith('FROM ')}
    assert bases == {_pins()['base_image']}


def test_the_drone_starts_everything_but_a_mission():
    services = yamlio.load_unique((ROOT / 'drone/compose.yaml').read_text())['services']
    assert set(services) == {'link', 'camera', 'core'}
    assert all(service['restart'] == 'unless-stopped' for service in services.values())
    # The image's own entrypoint starts the application, which waits for a person's command.
    assert not {'command', 'entrypoint'} & set(services['core'])
    assert 'EDRA_DRONE_SCENARIO' in services['core']['environment']
