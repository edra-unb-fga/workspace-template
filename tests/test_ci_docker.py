import json
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
import yaml

pytestmark = pytest.mark.repo


ROOT = Path(__file__).resolve().parents[1]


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


def _find_index(instructions: list[str], predicate, description: str) -> int:
    for idx, instr in enumerate(instructions):
        if predicate(instr):
            return idx
    raise AssertionError(f'Missing expected instruction: {description}')


def test_dockerfile_arm64_layer_and_prebuild_ordering():
    arm_text = (ROOT / 'docker' / 'Dockerfile.arm64').read_text(encoding='utf-8')
    assert 'reference_sim' not in arm_text
    assert 'reference_bringup' not in arm_text
    assert 'vision-install' not in arm_text
    assert 'vision-source.sh' not in arm_text
    instructions = _logical_instructions(ROOT / 'docker' / 'Dockerfile.arm64')
    assert not any(re.match(r'^COPY\s+\.\s', s) for s in instructions)

    idx_px4_clone = _find_index(
        instructions,
        lambda s: s.startswith('RUN ')
        and 'px4_msgs.git' in s
        and _pins()['px4_msgs']['sha'] in s,
        'clone px4_msgs at pinned v1.18.0 SHA',
    )
    idx_px4_build = _find_index(
        instructions,
        lambda s: s.startswith('RUN ')
        and 'source /opt/ros/lyrical/setup.bash' in s
        and 'colcon build' in s
        and '--packages-select px4_msgs' in s
        and '--symlink-install' in s,
        'pre-build px4_msgs',
    )
    idx_app_deps = _find_index(
        instructions,
        lambda s: s.startswith('COPY ') and 'application-dependencies.sh' in s,
        'copy application-dependencies.sh',
    )
    idx_req_copy = _find_index(
        instructions,
        lambda s: s.startswith('COPY ')
        and 'docker/requirements.txt' in s
        and 'docker/constraints.txt' in s
        and 'docker/check-bt-version.sh' in s
        and '/opt/reference/docker/' in s,
        'copy requirements and check-bt-version.sh',
    )
    idx_req_run = _find_index(
        instructions,
        lambda s: s.startswith('RUN ')
        and '-r /opt/reference/docker/requirements.txt' in s
        and '-c /opt/reference/docker/constraints.txt' in s
        and '/opt/reference/docker/check-bt-version.sh' in s,
        'pip install requirements and check BT version',
    )
    idx_cpp_copy = [
        _find_index(
            instructions,
            lambda s, pkg=pkg: s.startswith('COPY ') and f'src/{pkg}' in s,
            f'copy C++ package {pkg}',
        )
        for pkg in ('flight_interfaces', 'mission_executor', 'downstream_example')
    ]
    idx_cpp_build = _find_index(
        instructions,
        lambda s: s.startswith('RUN ')
        and 'source /opt/ros/lyrical/setup.bash' in s
        and 'source /opt/reference/install/setup.bash' in s
        and 'source /opt/reference/vendor-install/setup.bash' in s
        and '--packages-select flight_interfaces mission_executor downstream_example' in s
        and '--symlink-install' in s,
        'colcon build C++ packages',
    )
    idx_py_copy = [
        _find_index(
            instructions,
            lambda s, pkg=pkg: s.startswith('COPY ') and f'src/{pkg}' in s,
            f'copy Python/sim package {pkg}',
        )
        for pkg in (
            'px4_flight_adapter',
            'reference_missions',
            'camera_tools',
            'aruco_perception',
        )
    ]
    idx_py_build = _find_index(
        instructions,
        lambda s: s.startswith('RUN ')
        and 'source /opt/ros/lyrical/setup.bash' in s
        and 'source /opt/reference/install/setup.bash' in s
        and 'source /opt/reference/vendor-install/setup.bash' in s
        and '--packages-select px4_flight_adapter reference_missions camera_tools aruco_perception' in s
        and '--symlink-install' in s,
        'colcon build Python/mission packages',
    )

    assert idx_px4_clone < idx_px4_build < idx_app_deps
    assert idx_app_deps < idx_req_copy < idx_req_run < min(idx_cpp_copy)
    assert max(idx_cpp_copy) < idx_cpp_build < min(idx_py_copy)
    assert max(idx_py_copy) < idx_py_build


def test_dockerfile_desktop_layer_ordering_and_package_coverage():
    desktop_text = (ROOT / 'docker' / 'Dockerfile').read_text(encoding='utf-8')
    assert 'vision-install' not in desktop_text
    assert 'vision-source.sh' not in desktop_text
    assert not (ROOT / 'docker' / 'vision-source.sh').exists()
    assert not (ROOT / 'docker' / 'vision-requirements.txt').exists()
    assert not (ROOT / 'docker' / 'patches' / 'cv-bridge-opencv5.patch').exists()
    instructions = _logical_instructions(ROOT / 'docker' / 'Dockerfile')

    idx_px4_clone = _find_index(
        instructions,
        lambda s: s.startswith('RUN ')
        and 'px4_msgs.git' in s
        and _pins()['px4_msgs']['sha'] in s,
        'clone px4_msgs at pinned v1.18.0 SHA',
    )
    idx_px4_build = _find_index(
        instructions,
        lambda s: s.startswith('RUN ')
        and 'source /opt/ros/lyrical/setup.bash' in s
        and 'colcon build' in s
        and '--packages-select px4_msgs' in s
        and '--symlink-install' in s,
        'pre-build px4_msgs',
    )
    idx_req_copy = _find_index(
        instructions,
        lambda s: s.startswith('COPY ')
        and 'docker/requirements.txt' in s
        and 'docker/constraints.txt' in s
        and 'docker/check-bt-version.sh' in s
        and '/opt/reference/docker/' in s,
        'copy requirements and check-bt-version.sh',
    )
    idx_req_run = _find_index(
        instructions,
        lambda s: s.startswith('RUN ')
        and '-r /opt/reference/docker/requirements.txt' in s
        and '-c /opt/reference/docker/constraints.txt' in s
        and '/opt/reference/docker/check-bt-version.sh' in s,
        'pip install requirements and check BT version',
    )
    cpp_pkgs = ('flight_interfaces', 'mission_executor', 'downstream_example')
    idx_cpp_copy = [
        _find_index(
            instructions,
            lambda s, pkg=pkg: s.startswith('COPY ') and f'src/{pkg}' in s,
            f'copy C++ package {pkg}',
        )
        for pkg in cpp_pkgs
    ]
    idx_cpp_build = _find_index(
        instructions,
        lambda s: s.startswith('RUN ')
        and 'source /opt/ros/lyrical/setup.bash' in s
        and 'source /opt/reference/install/setup.bash' in s
        and 'source /opt/reference/vendor-install/setup.bash' in s
        and '--packages-select flight_interfaces mission_executor downstream_example' in s
        and '--symlink-install' in s,
        'colcon build C++ packages',
    )
    py_pkgs = (
        'px4_flight_adapter',
        'reference_missions',
        'reference_sim',
        'camera_tools',
        'aruco_perception',
        'reference_bringup',
    )
    idx_py_copy = [
        _find_index(
            instructions,
            lambda s, pkg=pkg: s.startswith('COPY ') and f'src/{pkg}' in s,
            f'copy Python/sim/bringup package {pkg}',
        )
        for pkg in py_pkgs
    ]
    idx_py_build = _find_index(
        instructions,
        lambda s: s.startswith('RUN ')
        and 'source /opt/ros/lyrical/setup.bash' in s
        and 'source /opt/reference/install/setup.bash' in s
        and 'source /opt/reference/vendor-install/setup.bash' in s
        and '--packages-select' in s
        and all(pkg in s for pkg in py_pkgs)
        and '--symlink-install' in s,
        'colcon build Python/sim/bringup packages',
    )
    idx_copy_all = _find_index(
        instructions,
        lambda s: s == 'COPY . /opt/reference/',
        'final COPY . /opt/reference/',
    )
    idx_chmod = _find_index(
        instructions,
        lambda s: s.startswith('RUN chmod +x ')
        and '/opt/reference/docker/entrypoint.sh' in s
        and '/opt/reference/tools/bin/gz' in s,
        'chmod entrypoints after COPY .',
    )

    assert idx_px4_clone < idx_px4_build < idx_req_copy < idx_req_run < min(idx_cpp_copy)
    assert max(idx_cpp_copy) < idx_cpp_build < min(idx_py_copy)
    assert max(idx_py_copy) < idx_py_build < idx_copy_all < idx_chmod

    # Every tracked ROS package under src/ (excluding cloned px4_msgs and COLCON_IGNORE subtrees)
    # must be built in one of the layers.
    src_root = ROOT / 'src'
    repo_src_pkgs: set[str] = set()
    for manifest in src_root.rglob('package.xml'):
        if 'px4_msgs' in manifest.relative_to(src_root).parts:
            continue
        if any(
            (parent / 'COLCON_IGNORE').exists()
            for parent in (manifest.parent, *manifest.parents)
            if parent == src_root or src_root in parent.parents
        ):
            continue
        pkg_name = ET.parse(manifest).getroot().findtext('name')
        assert pkg_name, f'Missing package <name> in {manifest}'
        repo_src_pkgs.add(pkg_name.strip())
    assert set(cpp_pkgs) | set(py_pkgs) == repo_src_pkgs


def _assert_bounded_jobs_snippet(text: str, label: str) -> None:
    assert '-j2' not in text, f'{label} still hardcodes -j2'
    assert 'jobs=$(nproc)' in text, f'{label} must compute jobs from nproc'
    cap_matches = re.findall(r'\(\(\s*jobs\s*>\s*(\d+)\s*\)\).*?jobs=(\d+)', text)
    assert cap_matches, f'{label} must cap parallel jobs'
    for cond_cap, assign_cap in cap_matches:
        assert int(cond_cap) == int(assign_cap)
        assert 1 <= int(assign_cap) <= 4
    # Ensure no unbounded -j flag or literal -j > 4 exists.
    for literal in re.findall(r'-j(\d+)', text):
        assert int(literal) <= 4


def test_bounded_build_parallelism_and_agent_isolation_in_dockerfile():
    dockerfile_instructions = _logical_instructions(ROOT / 'docker' / 'Dockerfile')
    px4_instr = dockerfile_instructions[
        _find_index(
            dockerfile_instructions,
            lambda s: s.startswith('RUN ') and 'make px4_sitl_default -j"$jobs"' in s,
            'bounded PX4 SITL build instruction',
        )
    ]
    agent_instr = dockerfile_instructions[
        _find_index(
            dockerfile_instructions,
            lambda s: s.startswith('RUN ') and 'cmake --build build -j"$jobs"' in s,
            'bounded Micro-XRCE-DDS-Agent build instruction',
        )
    ]
    assert 'gz-jetty' in px4_instr
    assert '--no-sim-tools' in px4_instr
    assert '-DUAGENT_SUPERBUILD=ON' in agent_instr
    assert '-DCMAKE_INSTALL_PREFIX=/opt/microxrce-install' in agent_instr
    assert '/usr/local/bin/MicroXRCEAgent' in agent_instr
    for sha in _pins()['micro_xrce_dds_agent']['superbuild'].values():
        assert sha in agent_instr

    _assert_bounded_jobs_snippet(px4_instr, 'PX4 SITL RUN instruction')
    _assert_bounded_jobs_snippet(agent_instr, 'Micro-XRCE-DDS-Agent RUN instruction')


def test_ci_workflow_parallel_desktop_jobs_and_cache_contract():
    ci = yaml.safe_load((ROOT / '.github' / 'workflows' / 'ci.yaml').read_text(encoding='utf-8'))
    assert ci['concurrency']['group'] == '${{ github.workflow }}-${{ github.ref }}'
    assert 'pull_request' in str(ci['concurrency']['cancel-in-progress'])
    jobs = ci['jobs']

    assert 'desktop' not in jobs
    assert set(jobs.keys()) == {
        'desktop-build',
        'desktop-core',
        'desktop-missions',
        'desktop-aruco',
        'arm64',
    }

    def _build_step(job_dict: dict) -> dict:
        matches = [
            step
            for step in job_dict['steps']
            if str(step.get('uses', '')).startswith('docker/build-push-action@')
        ]
        assert len(matches) == 1
        return matches[0]

    # arm64 builds without loading image into daemon, keeping GHA max cache.
    arm_build = _build_step(jobs['arm64'])['with']
    assert arm_build['file'] == 'docker/Dockerfile.arm64'
    assert arm_build['load'] is False
    assert arm_build['cache-from'] == 'type=gha,scope=arm64'
    assert arm_build['cache-to'] == 'type=gha,scope=arm64,mode=max'

    # desktop-build populates the desktop GHA cache without loading into daemon.
    desktop_build = _build_step(jobs['desktop-build'])['with']
    assert desktop_build['file'] == 'docker/Dockerfile'
    assert desktop_build['load'] is False
    assert desktop_build['cache-from'] == 'type=gha,scope=desktop'
    assert desktop_build['cache-to'] == 'type=gha,scope=desktop,mode=max'

    expected_artifacts = {
        'desktop-core': 'desktop-core-logs',
        'desktop-missions': 'desktop-missions-logs',
        'desktop-aruco': 'desktop-aruco-logs',
    }
    for job_name, artifact_name in expected_artifacts.items():
        job = jobs[job_name]
        needs = job['needs']
        assert needs == ['desktop-build'] or needs == 'desktop-build'
        uses_list = [str(step.get('uses', '')) for step in job['steps']]
        assert './.github/actions/prepare-runner' in uses_list
        assert any(u.startswith('docker/setup-buildx-action@') for u in uses_list)

        bwith = _build_step(job)['with']
        assert bwith['context'] == desktop_build['context']
        assert bwith['file'] == desktop_build['file']
        assert bwith['tags'] == desktop_build['tags']
        assert bwith['load'] is True
        assert bwith['cache-from'] == desktop_build['cache-from']
        assert bwith['cache-from'] == 'type=gha,scope=desktop'
        assert 'cache-to' not in bwith
        assert bwith.get('no-cache') is not True

        joined_runs = '\n'.join(step.get('run', '') for step in job['steps'])
        assert 'artifacts/image-id.txt' in joined_runs
        tag_idx = joined_runs.index('docker tag reference-starter:ci reference-starter:local')
        demo_idx = joined_runs.index('tools/demo')
        assert tag_idx < demo_idx

        cleanup_steps = [
            step for step in job['steps'] if step.get('name') == 'Logs and cleanup'
        ]
        assert len(cleanup_steps) == 1
        assert cleanup_steps[0].get('if') == 'always()'

        upload_steps = [
            step
            for step in job['steps']
            if str(step.get('uses', '')).startswith('actions/upload-artifact@')
        ]
        assert len(upload_steps) == 1
        assert upload_steps[0].get('if') == 'always()'
        assert upload_steps[0]['with']['name'] == artifact_name

    # Coverage invariants across the three parallel desktop verification jobs.
    core_runs = '\n'.join(step.get('run', '') for step in jobs['desktop-core']['steps'])
    assert 'pytest -q /opt/reference/tests' in core_runs
    masked = ('/opt/px4', '/opt/reference/src/reference_sim', '/opt/reference/src/reference_bringup')
    assert any(all(f'--tmpfs {path}:ro' in line for path in masked)
               and 'pytest -q -m core /opt/reference/tests' in line for line in core_runs.splitlines())
    assert '/opt/reference/build/mission_executor/test_mission_executor' in core_runs
    assert 'x500_down' in core_runs
    assert 'verify' in core_runs
    assert 'tools/measure.sh' in core_runs
    assert 'image-id.txt' in core_runs

    missions_runs = '\n'.join(step.get('run', '') for step in jobs['desktop-missions']['steps'])
    assert 'downstream_example' in missions_runs
    assert 'mission_route' in missions_runs
    assert 'tools/demo verify' in missions_runs
    assert 'artifacts/$scenario-container.log' in missions_runs

    aruco_runs = '\n'.join(step.get('run', '') for step in jobs['desktop-aruco']['steps'])
    assert 'mission_multi_flight' in aruco_runs
    assert 'tools/demo verify' in aruco_runs
    assert 'aruco_inspection --camera-resolution 360p' in aruco_runs
    assert 'evaluate-aruco --seconds 60' in aruco_runs
    assert 'tools/demo mission' in aruco_runs
    assert 'wait "$evaluation_pid"' in aruco_runs
    assert 'artifacts/mission_multi_flight-container.log' in aruco_runs
    assert 'artifacts/aruco_inspection-container.log' in aruco_runs


def test_prepare_runner_action_has_disk_headroom_threshold():
    action_path = ROOT / '.github' / 'actions' / 'prepare-runner' / 'action.yaml'
    action = yaml.safe_load(action_path.read_text(encoding='utf-8'))
    steps = action['runs']['steps']
    assert len(steps) == 1
    step = steps[0]
    assert step['if'] == "runner.environment == 'github-hosted'"
    script = step['run']
    assert 'df -B1 --output=avail /' in script
    assert '28 * 1024 * 1024 * 1024' in script
    assert 'avail_bytes < threshold_bytes' in script
    rm_idx = script.index('sudo rm -rf')
    cond_idx = script.index('avail_bytes < threshold_bytes')
    assert cond_idx < rm_idx
    assert 'wait "$pid"' in script


def test_pin_manifest_matches_dockerfiles_scripts_requirements_and_docs():
    pins = _pins()
    assert pins['schema'] == 1
    docker = ROOT / 'docker'
    docs = (ROOT / 'docs/dependencies.md').read_text()
    desktop = _logical_instructions(docker / 'Dockerfile')
    arm = _logical_instructions(docker / 'Dockerfile.arm64')
    bt = pins['behaviortree_cpp']
    for instructions, sources in [(desktop, ('px4_msgs', 'px4', 'micro_xrce_dds_agent')),
                                  (arm, ('px4_msgs',))]:
        assert instructions[0] == 'FROM ' + pins['base_image']
        assert any(bt['apt_package'] in line.split() for line in instructions if 'apt-get install' in line)
        for name in sources:
            pin = pins[name]
            clone, = [line for line in instructions if pin['repo'] in line.split()]
            assert re.fullmatch('[0-9a-f]{40}', pin['sha'])
            assert f"git checkout {pin['sha']}" in clone
            assert 'test "$(git rev-parse HEAD)" = ' + pin['sha'] in clone
            assert any(pin['version'] in line and pin['sha'] in line for line in docs.splitlines())
    assert pins['base_image'] in docs
    assert f"client still speaks the {pins['px4']['xrce_protocol']}" in docs
    assert pins['px4']['version'] == pins['px4_msgs']['version']
    agent = pins['micro_xrce_dds_agent']
    assert set(agent['superbuild']) == {'fastcdr_sha', 'fastdds_sha', 'foonathan_memory_sha'}
    for key, sha in agent['superbuild'].items():
        tag = f"set(_{key.removesuffix('_sha')}_tag {sha})"
        assert any(line.count(tag) == 2 for line in desktop)
        assert sha in docs
    wrappers = pins['behaviortree_ros2']
    script = (docker / 'bt-source.sh').read_text()
    assert f"git clone {wrappers['repo']} " in script
    assert f"checkout {wrappers['sha']}\n" in script
    assert f"rev-parse HEAD)\" = {wrappers['sha']}\n" in script
    assert wrappers['sha'] in docs
    check = (docker / 'check-bt-version.sh').read_text()
    assert f" {bt['apt_package']})" in check and bt['apt_package'] in docs
    assert f" =~ {bt['allowed_minor_regex']} ]]" in check
    minors = re.findall(r'`(\d+\.\d+\.)\*`', docs)
    assert set(minors) == {f'4.{i}.' for i in range(100) if re.match(bt['allowed_minor_regex'], f'4.{i}.')}
    assert set(pins['python']) == {'requirements', 'constraints'}
    for filename, versions in pins['python'].items():
        expected = [name + ('==' if filename == 'requirements' else '') + version
                    for name, version in versions.items()]
        lines = (docker / f'{filename}.txt').read_text().splitlines()
        assert sorted(line for line in lines if line and not line.startswith('#')) == sorted(expected)
        assert all(f'`{entry}`' in docs for entry in expected)


def test_scenario_preflight_uses_sourced_environment():
    for file, count in [('tools/demo', 1), ('.github/workflows/matrix.yaml', 2),
                        ('.github/workflows/release.yaml', 2)]:
        calls = [line for line in (ROOT / file).read_text().splitlines() if 'scenario.py' in line]
        assert len(calls) == count
        for line in calls:
            assert '--entrypoint python3' not in line
            assert '--entrypoint bash' in line
            assert '/opt/reference/tools/inside.sh python3 ' in line
