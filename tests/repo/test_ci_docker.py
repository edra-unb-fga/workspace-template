import hashlib
import io
import json
import os
import re
import subprocess
import tarfile
import tomllib
from pathlib import Path

import pytest
from packaging.requirements import Requirement

import edra_pytest
import install_ci_binaries
import packages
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
        for helper in ('tools/yamlio.py', 'tools/edra_pytest.py', 'tools/packages.py'):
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
    assert set(core_layers[0][1]) == {'flight_interfaces', 'mission_executor', 'downstream_example'}
    assert set(core_layers[1][1]) == {'px4_flight_adapter', 'reference_missions', 'camera_tools', 'aruco_perception'}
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
    px4_instr = sim_px4_instrs[
        _find_index(
            sim_px4_instrs,
            lambda s: s.startswith('RUN ') and 'make px4_sitl_default -j"$jobs"' in s,
            'bounded PX4 SITL build instruction',
        )
    ]
    agent_instr = sim_agent_instrs[
        _find_index(
            sim_agent_instrs,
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


def _workflow(name):
    return yamlio.load_unique((ROOT / '.github/workflows' / f'{name}.yaml').read_text(encoding='utf-8'))


def _runs(job):
    return '\n'.join(step.get('run', '') for step in job.get('steps', ()))


def _build_steps(job):
    return [step for step in job['steps'] if step.get('uses', '').startswith('docker/build-push-action@')]


def _needs(job):
    needs = job.get('needs', [])
    return {needs} if isinstance(needs, str) else set(needs)


def test_reusable_static_checks_run_without_docker():
    for name in ('ci', 'matrix', 'release'):
        caller = _workflow(name)['jobs']['static-checks']
        assert caller['uses'] == './.github/workflows/static-checks.yaml'
    workflow = _workflow('static-checks')
    call = workflow[True]['workflow_call']  # PyYAML reads unquoted "on" as True.
    assert set(call['inputs']) == {'event_name', 'base_sha', 'head_sha'}
    assert all(value['type'] == 'string' and not value.get('required') for value in call['inputs'].values())
    assert call['outputs']['run_docker']['value'] == '${{ jobs.checks.outputs.run_docker }}'
    assert workflow['permissions'] == {'contents': 'read'}
    checks = workflow['jobs']['checks']
    assert checks['runs-on'] == 'ubuntu-24.04'
    assert checks['timeout-minutes'] == 10
    assert not _build_steps(checks)
    checkout = checks['steps'][0]
    assert re.fullmatch(r'actions/checkout@[0-9a-f]{40}', checkout['uses'])
    assert checkout['with']['fetch-depth'] == 0
    runs = _runs(checks)
    for command in (
        'install --only-binary=:all: --require-hashes -r docker/tools/requirements.txt',
        'pip --python "$RUNNER_TEMP/ci" check',
        'python3 tools/install_ci_binaries.py --dest "$RUNNER_TEMP/ci/bin"',
        'echo "$RUNNER_TEMP/ci/bin" >> "$GITHUB_PATH"',
        'bash tools/check.sh',
        'PYTHONPATH=tools python3 -m edra_lint.blame_revs --check-ancestry .git-blame-ignore-revs',
        'pytest -q -m repo tests',
    ):
        assert command in runs
    assert '--no-deps' not in runs
    assert checks['outputs']['run_docker'] == '${{ steps.changes.outputs.run_docker }}'
    (changes,) = [step for step in checks['steps'] if step.get('id') == 'changes']
    assert changes['env'] == {key.upper(): '${{ inputs.' + key + ' }}' for key in call['inputs']}
    assert changes['run'] == (
        'python3 tools/ci_changes.py --event "$EVENT_NAME" --base "$BASE_SHA" --head "$HEAD_SHA" >> "$GITHUB_OUTPUT"'
    )


def test_ci_static_checks_gate_both_builds_and_report_one_final_check():
    workflow = _workflow('ci')
    events = workflow[True]
    assert events['pull_request']['types'] == ['opened', 'synchronize', 'reopened', 'ready_for_review']
    assert events['push']['branches'] == ['main']
    assert 'workflow_dispatch' in events
    jobs = workflow['jobs']
    assert jobs['static-checks']['with'] == {
        'event_name': '${{ github.event_name }}',
        'base_sha': '${{ github.event.pull_request.base.sha }}',
        'head_sha': '${{ github.event.pull_request.head.sha }}',
    }
    for name in ('build-core', 'build-sim', 'arm64'):
        assert _needs(jobs[name]) == {'static-checks'}
        assert jobs[name]['if'] == (
            "github.event_name != 'pull_request' || (!github.event.pull_request.draft && needs.static-checks.outputs.run_docker == 'true')"
        )
    gate = jobs['gate']
    assert gate['name'] == (
        "${{ github.event_name == 'pull_request' && github.event.pull_request.draft && 'ci-draft' || 'ci-gate' }}"
    )
    assert gate['if'] == 'always()'
    assert gate['runs-on'] == 'ubuntu-24.04'
    assert gate['timeout-minutes'] == 5
    assert gate['permissions'] == {'contents': 'read'}
    assert (
        _needs(gate)
        == set(jobs) - {'gate'}
        == {
            'static-checks',
            'build-core',
            'build-sim',
            'desktop-core',
            'desktop-missions',
            'desktop-aruco',
            'arm64',
        }
    )
    (step,) = [step for step in gate['steps'] if step.get('run') == 'python3 tools/ci_gate.py']
    assert step['env'] == {
        'NEEDS': '${{ toJSON(needs) }}',
        'EVENT': '${{ github.event_name }}',
        'DRAFT': "${{ github.event.pull_request.draft || 'false' }}",
        'RUN_DOCKER': '${{ needs.static-checks.outputs.run_docker }}',
    }


def test_release_ancestry_and_matrix_gates():
    assert _needs(_workflow('matrix')['jobs']['matrix']) == {'static-checks'}
    jobs = _workflow('release')['jobs']
    for name in ('test-amd64', 'test-arm64'):
        assert _needs(jobs[name]) == {'static-checks', 'verify-release-ref'}
    assert jobs['test-arm64']['steps'][0]['name'] == 'Require a native ARM64 runner'
    verify = jobs['verify-release-ref']
    assert verify['steps'][0]['with']['fetch-depth'] == 0
    runs = _runs(verify)
    assert runs.index('git fetch --no-tags origin main:refs/remotes/origin/main') < runs.index(
        'git merge-base --is-ancestor "$GITHUB_SHA" refs/remotes/origin/main'
    )


def test_blame_ignore_revs_contains_full_commit_ids():
    lines = (ROOT / '.git-blame-ignore-revs').read_text().splitlines()
    revisions = [line for line in lines if line.strip() and not line.startswith('#')]
    assert revisions
    for revision in revisions:
        assert re.fullmatch(r'[0-9a-f]{40}', revision)


def test_image_metadata_failures_stop_the_step(tmp_path):
    # GitHub's default Linux shell uses bash -e. A surrounding echo would hide exit 42.
    outputs = str(tmp_path / 'outputs')
    for name in ('docker', 'python3'):
        stub = tmp_path / name
        stub.write_text('#!/bin/bash\nif [[ "$*" == *"$FAIL_ON"* ]]; then exit 42; fi\necho ok\n')
        stub.chmod(0o755)
    for workflow, job_name in (
        ('ci', 'build-core'),
        ('ci', 'build-sim'),
        ('release', 'test-amd64'),
        ('release', 'test-arm64'),
    ):
        steps = _workflow(workflow)['jobs'][job_name]['steps']
        for step in steps:
            script = step.get('run', '')
            for query in ('image inspect', 'local reference-core', 'local reference-sim'):
                if query not in script:
                    continue
                result = subprocess.run(
                    ['/bin/bash', '-e', '-c', script],
                    cwd=tmp_path,
                    text=True,
                    capture_output=True,
                    env={'PATH': str(tmp_path), 'FAIL_ON': query, 'GITHUB_ENV': outputs, 'GITHUB_OUTPUT': outputs},
                )
                assert result.returncode == 42, (job_name, query, result.stderr)


def test_workflows_use_guarded_cleanup_even_on_failure():
    assert _workflow('matrix')['concurrency']['group']
    for workflow in ('ci', 'matrix', 'release'):
        for name, job in _workflow(workflow)['jobs'].items():
            runs = _runs(job)
            assert not re.search(r'\bdocker(?:-|\s+)compose\b[^\n]*\bdown\b', runs), name
            if 'tools/demo up' in runs:
                assert any(
                    step.get('if') == 'always()' and re.search(r'^\s*tools/demo down\s*$', step.get('run', ''), re.M)
                    for step in job['steps']
                ), name


def test_workflows_run_checkout_isolation_and_gtests_via_core_pytest():
    assert os.access(ROOT / 'tools/check_core_isolation.sh', os.X_OK)
    for workflow, names, image in (
        ('ci', ('build-core', 'arm64'), 'reference-core:ci'),
        ('release', ('test-amd64', 'test-arm64'), 'reference-core:local'),
    ):
        for name in names:
            runs = _runs(_workflow(workflow)['jobs'][name]).replace('\\\n', ' ')
            commands = [line for line in runs.splitlines() if '/workspace/tools/check_core_isolation.sh' in line]
            assert len(commands) == 1, name
            for part in ('docker run', '/workspace:ro', image, '/opt/reference/tools/inside.sh'):
                assert part in commands[0], name
            assert 'test_mission_executor' not in runs
            assert runs.count('pytest -q -m core /opt/reference/tests') == 1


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
if [[ "${STUB_DPKG_MODE:-clean}" == "installed" && "$pkg" == "gz-jetty" ]]; then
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
        ('installed', 'forbidden simulator package present in core: gz-jetty'),
        ('error', 'failed to query package status'),
        ('unexpected-rc1', 'failed to query package status'),
    ):
        res = subprocess.run(
            [script, checkout], capture_output=True, text=True, env=base_env | {'STUB_DPKG_MODE': mode}
        )
        assert res.returncode != 0 and expected in res.stderr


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


def test_arm64_rejects_wrong_host_or_image_before_testing(tmp_path):
    release_arm = _workflow('release')['jobs']['test-arm64']
    release_first = release_arm['steps'][0]
    assert 'uname -m' in release_first.get('run', '')
    assert 'aarch64' in release_first['run'] and 'arm64' in release_first['run']
    job = _workflow('ci')['jobs']['arm64']
    (build,) = _build_steps(job)
    assert build['with']['platforms'] == 'linux/arm64'
    steps = job['steps']
    (host,) = [step for step in steps if 'uname -m' in step.get('run', '')]
    (image,) = [step for step in steps if '{{.Os}}/{{.Architecture}}' in step.get('run', '')]
    (tests,) = [step for step in steps if 'pytest' in step.get('run', '')]
    assert steps.index(host) < steps.index(build) < steps.index(image) < steps.index(tests)
    assert 'docker image inspect reference-core:ci' in image['run']

    # Exercise both guards with a stub-only PATH, including a misconfigured runner override.
    for step, command, accepted, rejected in (
        (host, 'uname', ('aarch64', 'arm64'), 'x86_64'),
        (image, 'docker', ('linux/arm64',), 'linux/amd64'),
    ):
        stub = tmp_path / command
        stub.write_text('#!/bin/bash\necho "$PROBE_RESULT"\n')
        stub.chmod(0o755)
        for value in (*accepted, rejected):
            result = subprocess.run(
                ['/bin/bash', '-e', '-c', step['run']],
                cwd=tmp_path,
                text=True,
                capture_output=True,
                env={'PATH': str(tmp_path), 'PROBE_RESULT': value},
            )
            assert (result.returncode == 0) == (value in accepted), (value, result.stderr)


def test_ci_workflow_parallel_desktop_jobs_and_cache_contract():
    ci = _workflow('ci')
    assert ci['concurrency']['group'] == '${{ github.workflow }}-${{ github.ref }}'
    assert 'pull_request' in str(ci['concurrency']['cancel-in-progress'])
    jobs = ci['jobs']

    assert 'desktop-build' not in jobs

    # build-core and build-sim run in parallel as the sole amd64 cache writers (mode=min).
    for job_name, target, tag, scope, timeout_min, fp_key, id_file, artifact_name in (
        (
            'build-core',
            'core',
            'reference-core:ci',
            'core-amd64',
            60,
            'core_fingerprint',
            'artifacts/core-image-id.txt',
            'build-core-logs',
        ),
        (
            'build-sim',
            'sim',
            'reference-sim:ci',
            'sim-amd64',
            90,
            'sim_fingerprint',
            'artifacts/sim-image-id.txt',
            'build-sim-logs',
        ),
    ):
        job = jobs[job_name]
        assert _needs(job) == {'static-checks'}
        assert job['timeout-minutes'] == timeout_min
        uses_list = [str(step.get('uses', '')) for step in job['steps']]
        assert './.github/actions/prepare-runner' in uses_list
        assert any(u.startswith('docker/setup-buildx-action@') for u in uses_list)
        bsteps = _build_steps(job)
        assert len(bsteps) == 1
        build = bsteps[0]['with']
        assert build['file'] == 'docker/Dockerfile'
        assert build['target'] == target and build['tags'] == tag
        assert build['load'] is True and build['provenance'] is False
        assert build['cache-from'] == f'type=gha,scope={scope}'
        assert build['cache-to'] == f'type=gha,scope={scope},mode=min'
        assert set(job['outputs'].keys()) == {fp_key}
        runs = _runs(job)
        assert f'tools/image_fingerprint.py local {tag}' in runs
        assert id_file in runs
        upload_steps = [
            step for step in job['steps'] if str(step.get('uses', '')).startswith('actions/upload-artifact@')
        ]
        assert len(upload_steps) == 1 and upload_steps[0].get('if') == 'always()'
        assert upload_steps[0]['with']['name'] == artifact_name

    bc_runs = _runs(jobs['build-core'])
    assert 'docker rmi reference-core:ci' not in bc_runs
    assert 'pytest -q -m core /opt/reference/tests' in bc_runs
    assert 'pytest -q -m repo /workspace/tests' in bc_runs
    assert 'pytest -q -m sim /opt/reference/tests' in _runs(jobs['build-sim'])

    # Enforce single-writer cache invariant across all CI jobs.
    cache_writers = {}
    for job_name, job in jobs.items():
        if 'steps' not in job:
            continue
        for bstep in _build_steps(job):
            if 'cache-to' in bstep['with']:
                scope = bstep['with']['cache-to'].split('scope=', 1)[1].split(',', 1)[0]
                cache_writers.setdefault(scope, []).append(job_name)
    assert cache_writers == {
        'core-amd64': ['build-core'],
        'sim-amd64': ['build-sim'],
        'core-arm64': ['arm64'],
    }

    # The native ARM64 job is the sole cache writer for core-arm64.
    arm_steps = _build_steps(jobs['arm64'])
    assert len(arm_steps) == 1
    arm_build = arm_steps[0]['with']
    assert arm_build['file'] == 'docker/Dockerfile'
    assert arm_build['target'] == 'core'
    assert arm_build['tags'] == 'reference-core:ci'
    assert arm_build['load'] is True
    assert arm_build['provenance'] is False
    assert arm_build['cache-from'] == 'type=gha,scope=core-arm64'
    assert arm_build['cache-to'] == 'type=gha,scope=core-arm64,mode=min'
    arm_runs = _runs(jobs['arm64'])
    assert 'arm64-image-id.txt' in arm_runs

    expected_artifacts = {
        'desktop-core': 'desktop-core-logs',
        'desktop-missions': 'desktop-missions-logs',
        'desktop-aruco': 'desktop-aruco-logs',
    }
    for job_name, artifact_name in expected_artifacts.items():
        job = jobs[job_name]
        assert _needs(job) == {'build-core', 'build-sim'}
        uses_list = [str(step.get('uses', '')) for step in job['steps']]
        assert './.github/actions/prepare-runner' in uses_list
        assert any(u.startswith('docker/setup-buildx-action@') for u in uses_list)

        bsteps = _build_steps(job)
        assert len(bsteps) == 2
        for bstep, scope, tag, target in (
            (bsteps[0]['with'], 'type=gha,scope=core-amd64', 'reference-core:ci', 'core'),
            (bsteps[1]['with'], 'type=gha,scope=sim-amd64', 'reference-sim:ci', 'sim'),
        ):
            assert bstep['file'] == 'docker/Dockerfile'
            assert bstep['target'] == target
            assert bstep['tags'] == tag
            assert bstep['load'] is True
            assert bstep['provenance'] is False
            assert bstep['cache-from'] == scope
            assert 'cache-to' not in bstep
            assert bstep.get('no-cache') is not True

        joined_runs = _runs(job)
        assert 'artifacts/image-id.txt' in joined_runs
        assert (
            'tools/image_fingerprint.py verify-local reference-core:ci "${{ needs.build-core.outputs.core_fingerprint }}"'
            in joined_runs
        )
        assert (
            'tools/image_fingerprint.py verify-local reference-sim:ci "${{ needs.build-sim.outputs.sim_fingerprint }}"'
            in joined_runs
        )
        core_tag_idx = joined_runs.index('docker tag reference-core:ci reference-core:local')
        sim_tag_idx = joined_runs.index('docker tag reference-sim:ci reference-sim:local')
        demo_idx = joined_runs.index('tools/demo')
        assert core_tag_idx < demo_idx and sim_tag_idx < demo_idx

        assert any(
            step.get('if') == 'always()' and 'tools/demo logs --no-follow --no-color' in step.get('run', '')
            for step in job['steps']
        )
        upload_steps = [
            step for step in job['steps'] if str(step.get('uses', '')).startswith('actions/upload-artifact@')
        ]
        assert len(upload_steps) == 1 and upload_steps[0].get('if') == 'always()'
        assert upload_steps[0]['with']['name'] == artifact_name

    core_runs = _runs(jobs['desktop-core'])
    assert 'check_core_isolation.sh' not in core_runs
    assert 'pytest' not in core_runs
    assert 'tools/demo up x500_down' in core_runs
    assert 'tools/measure.sh' in core_runs
    assert 'x500_down-container.log' in core_runs
    assert 'tools/demo up mission_multi_flight --camera-resolution 360p' in core_runs
    assert 'artifacts/mission_multi_flight.log' in core_runs
    assert 'mission_multi_flight-container.log' in core_runs
    assert core_runs.count('tools/demo verify') == 2
    x500_idx = core_runs.index('tools/demo up x500_down')
    mf_idx = core_runs.index('tools/demo up mission_multi_flight --camera-resolution 360p')
    assert 'tools/demo down' in core_runs[x500_idx:mf_idx]

    missions_runs = _runs(jobs['desktop-missions'])
    assert 'downstream_example' in missions_runs
    assert 'mission_route' in missions_runs
    assert 'tools/demo verify' in missions_runs
    assert 'artifacts/$scenario-container.log' in missions_runs

    aruco_runs = _runs(jobs['desktop-aruco'])
    assert 'mission_multi_flight' not in aruco_runs
    assert 'aruco_inspection --camera-resolution 360p' in aruco_runs
    assert 'aruco_inspection-container.log' in aruco_runs
    assert '--output /artifacts/aruco-evaluation.json' in aruco_runs
    assert 'aruco_absent --camera-resolution 360p' in aruco_runs
    assert 'aruco_absent-container.log' in aruco_runs
    assert '--output /artifacts/aruco-absent-evaluation.json' in aruco_runs
    assert aruco_runs.count('evaluate-aruco --seconds 60') == 2
    assert aruco_runs.count('tools/demo mission') == 2
    assert aruco_runs.count('wait "$evaluation_pid"') == 2
    inspection_idx = aruco_runs.index('aruco_inspection --camera-resolution 360p')
    absent_idx = aruco_runs.index('aruco_absent --camera-resolution 360p')
    assert 'tools/demo down' in aruco_runs[inspection_idx:absent_idx]

    # Matrix & release workflows read caches only (single-writer invariant) and keep tested provenance.
    matrix = _workflow('matrix')
    for bstep in _build_steps(matrix['jobs']['matrix']):
        assert 'cache-to' not in bstep['with']
    matrix_runs = _runs(matrix['jobs']['matrix'])
    assert 'tools/demo up "$scenario"' in matrix_runs
    assert 'tools/demo failsafe' in matrix_runs
    assert '--remove-orphans' not in matrix_runs

    release = _workflow('release')
    assert {'test-amd64', 'test-arm64', 'publish'} <= release['jobs'].keys()
    for rel_job in ('test-amd64', 'test-arm64'):
        for bstep in _build_steps(release['jobs'][rel_job]):
            assert 'cache-to' not in bstep['with']
            assert 'platforms' in bstep['with']
    amd64_runs = _runs(release['jobs']['test-amd64'])
    arm64_runs = _runs(release['jobs']['test-arm64'])
    for rel_job_name, runs in (('test-amd64', amd64_runs), ('test-arm64', arm64_runs)):
        assert 'TESTED_CORE_FP=' in runs
        assert 'tools/image_fingerprint.py local reference-core:local' in runs
        assert 'tools/image_fingerprint.py verify-registry' in runs
        verify_steps = [
            step
            for step in release['jobs'][rel_job_name]['steps']
            if 'tools/image_fingerprint.py verify-registry' in step.get('run', '')
        ]
        assert len(verify_steps) == 1
        assert verify_steps[0].get('env', {}).get('REGISTRY_USERNAME') == '${{ github.actor }}'
        assert verify_steps[0].get('env', {}).get('REGISTRY_PASSWORD') == '${{ secrets.GITHUB_TOKEN }}'
        assert 'GITHUB_TOKEN' not in verify_steps[0]['run']
    assert 'TESTED_SIM_FP=' in amd64_runs
    assert 'tools/image_fingerprint.py local reference-sim:local' in amd64_runs

    pub_runs = _runs(release['jobs']['publish'])
    assert '--prefer-index=false' in pub_runs
    assert 'docker pull' not in pub_runs
    assert "'imagetools', 'inspect', '--raw'" in pub_runs
    assert '/core:${{ github.ref_name }}' in pub_runs
    assert '/sim:${{ github.ref_name }}' in pub_runs


def test_release_lowercases_registry_names(tmp_path):
    for name in ('test-amd64', 'test-arm64', 'publish'):
        steps = _workflow('release')['jobs'][name]['steps']
        (setup,) = [step['run'] for step in steps if 'GHCR_REPO=' in step.get('run', '')]
        output = tmp_path / name
        subprocess.run(
            ['/bin/bash', '-e', '-c', setup],
            check=True,
            cwd=tmp_path,
            env={'GITHUB_ENV': str(output), 'GITHUB_REPOSITORY': 'Owner/Project'},
        )
        assert 'GHCR_REPO=ghcr.io/owner/project' in output.read_text().splitlines()


def test_suite_marker_parsing(tmp_path):
    assert (ROOT / 'tests/conftest.py').read_text(encoding='utf-8').strip().endswith("pytest_plugins = ['edra_pytest']")
    assert edra_pytest.repo_root() == ROOT
    nested = tmp_path / 'sub' / 'dir'
    nested.mkdir(parents=True)
    (tmp_path / 'pytest.ini').write_text('[pytest]\n', encoding='utf-8')
    assert edra_pytest.repo_root(nested) == tmp_path.resolve()

    # Verify annotated pytestmark, list pytestmark, and parenthesized marker expressions.
    ann = tmp_path / 'test_ann.py'
    ann.write_text('pytestmark: object = pytest.mark.sim\n', encoding='utf-8')
    assert edra_pytest._file_suite_markers(ann) == {'sim'}

    lst = tmp_path / 'test_lst.py'
    lst.write_text('pytestmark = [pytest.mark.repo]\n', encoding='utf-8')
    assert edra_pytest._file_suite_markers(lst) == {'repo'}

    assert edra_pytest._satisfiable_suites('not (sim)') == {'core', 'repo'}
    assert edra_pytest._satisfiable_suites('not(core)') == {'sim', 'repo'}
    assert edra_pytest._satisfiable_suites('core and not sim') == {'core'}
    assert edra_pytest._satisfiable_suites('core and platform') == {'core'}
    assert edra_pytest._satisfiable_suites('sim and reference') == {'sim'}
    assert edra_pytest._satisfiable_suites('platform') == {'core', 'sim', 'repo'}
    assert edra_pytest._satisfiable_suites('core') == {'core'}
    assert edra_pytest._satisfiable_suites('slow') == {'core', 'sim', 'repo'}


def test_prepare_runner_action_has_disk_headroom_threshold():
    action_path = ROOT / '.github' / 'actions' / 'prepare-runner' / 'action.yaml'
    action = yamlio.load_unique(action_path.read_text(encoding='utf-8'))
    steps = action['runs']['steps']
    assert len(steps) == 2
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

    bs_step = steps[1]
    assert bs_step['if'] == "runner.environment == 'self-hosted' && startsWith(runner.name, 'blacksmith-')"
    bs_script = bs_step['run']
    marker_guard = re.search(
        r'if \[\[ -z "\$\{BLACKSMITH_RUNNER_ACQUIRE_JOB_MS:-\}" \]\]; then.*?exit 0\s+fi',
        bs_script,
        re.DOTALL,
    )
    assert marker_guard is not None, 'Blacksmith marker guard must exit 0 when env var is unset'
    sysctl_path = '/proc/sys/net/bridge/bridge-nf-call-iptables'
    assert marker_guard.end() < bs_script.index(sysctl_path)

    exists_guard = re.search(
        r'if \[\[ -e /proc/sys/net/bridge/bridge-nf-call-iptables \]\]; then',
        bs_script,
    )
    assert exists_guard is not None, 'Must guard sysctl read/write behind file-existence check'
    read_stmt = 'current="$(cat /proc/sys/net/bridge/bridge-nf-call-iptables)"'
    assert exists_guard.end() < bs_script.index(read_stmt)

    zero_guard = re.search(
        r'if \[\[ "\$current" != "0" \]\]; then\s+sudo sysctl -w net\.bridge\.bridge-nf-call-iptables=0\s+fi',
        bs_script,
    )
    assert zero_guard is not None, 'Must only write sysctl when current value is non-zero'
    assert bs_script.index(read_stmt) < zero_guard.start()


def test_pin_manifest_matches_dockerfiles_scripts_requirements_and_docs():
    pins = _pins()
    assert pins['schema'] == 1
    docker = ROOT / 'docker'
    docs = (ROOT / 'docs/dependencies.md').read_text()
    stage_map = dict(_stages(docker / 'Dockerfile'))
    bt = pins['behaviortree_cpp']

    assert stage_map['core-base'][0] == f'FROM {pins["base_image"]} AS core-base'
    assert stage_map['sim-base'][0] == f'FROM {pins["base_image"]} AS sim-base'
    assert any(bt['apt_package'] in line.split() for line in stage_map['core-base'] if 'apt-get install' in line)

    for stage_name, pin_name in [('core-base', 'px4_msgs'), ('sim-px4', 'px4'), ('sim-agent', 'micro_xrce_dds_agent')]:
        pin = pins[pin_name]
        (clone,) = [line for line in stage_map[stage_name] if pin['repo'] in line.split()]
        assert re.fullmatch('[0-9a-f]{40}', pin['sha'])
        assert f'git checkout {pin["sha"]}' in clone
        assert 'test "$(git rev-parse HEAD)" = ' + pin['sha'] in clone
        assert any(pin['version'] in line and pin['sha'] in line for line in docs.splitlines())

    assert pins['base_image'] in docs
    assert f'client still speaks the {pins["px4"]["xrce_protocol"]}' in docs
    assert pins['px4']['version'] == pins['px4_msgs']['version']
    agent = pins['micro_xrce_dds_agent']
    assert set(agent['superbuild']) == {'fastcdr_sha', 'fastdds_sha', 'foonathan_memory_sha'}
    for key, sha in agent['superbuild'].items():
        tag = f'set(_{key.removesuffix("_sha")}_tag {sha})'
        assert any(line.count(tag) == 2 for line in stage_map['sim-agent'])
        assert sha in docs

    wrappers = pins['behaviortree_ros2']
    script = (docker / 'bt-source.sh').read_text()
    assert f'git clone {wrappers["repo"]} ' in script
    assert f'checkout {wrappers["sha"]}\n' in script
    assert f'rev-parse HEAD)" = {wrappers["sha"]}\n' in script
    assert wrappers['sha'] in docs

    check = (docker / 'check-bt-version.sh').read_text()
    assert f' {bt["apt_package"]})' in check and bt['apt_package'] in docs
    assert f' =~ {bt["allowed_minor_regex"]} ]]' in check
    minors = re.findall(r'`(\d+\.\d+\.)\*`', docs)
    assert set(minors) == {f'4.{i}.' for i in range(100) if re.match(bt['allowed_minor_regex'], f'4.{i}.')}

    assert set(pins['python']) == {'requirements', 'constraints'}
    for filename, versions in pins['python'].items():
        expected = [name + ('==' if filename == 'requirements' else '') + version for name, version in versions.items()]
        lines = (docker / f'{filename}.txt').read_text().splitlines()
        assert sorted(line for line in lines if line and not line.startswith('#')) == sorted(expected)
        assert all(f'`{entry}`' in docs for entry in expected)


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


def test_workflows_use_fork_safe_runner_variables():
    desktop_expr = "${{ vars.CI_DESKTOP_RUNNER || 'ubuntu-24.04' }}"
    arm64_expr = "${{ vars.CI_ARM64_RUNNER || 'ubuntu-24.04-arm' }}"

    ci = _workflow('ci')
    for job_name in ('build-core', 'build-sim', 'desktop-core', 'desktop-missions', 'desktop-aruco'):
        assert ci['jobs'][job_name]['runs-on'] == desktop_expr, job_name
    assert ci['jobs']['arm64']['runs-on'] == arm64_expr

    matrix = _workflow('matrix')
    assert matrix['jobs']['matrix']['runs-on'] == desktop_expr

    release = _workflow('release')
    for job_name in ('test-amd64', 'publish'):
        assert release['jobs'][job_name]['runs-on'] == desktop_expr, job_name
    assert release['jobs']['test-arm64']['runs-on'] == arm64_expr

    for workflow in sorted((ROOT / '.github' / 'workflows').glob('*.yaml')):
        text = workflow.read_text(encoding='utf-8')
        assert 'blacksmith-' not in text, f'{workflow.name} must not hardcode Blacksmith runner labels'


def test_cpp_warnings_are_private_to_owned_targets_and_werror_is_opt_in():
    for package, targets in (
        ('mission_executor', ('mission_runner', 'flight_nodes', 'test_mission_executor')),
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


def test_tools_image_is_pinned_and_installs_both_locks():
    base = _pins()['tools_base_image']
    assert re.fullmatch(r'python:3\.14-slim-trixie@sha256:[0-9a-f]{64}', base)
    assert base in (ROOT / 'docs/dependencies.md').read_text()
    ((stage, instructions),) = _stages(ROOT / 'docker/tools/Dockerfile')
    assert stage == 'tools' and instructions[0] == f'FROM {base} AS tools'
    copies = [line for line in instructions if line.startswith('COPY ')]
    assert all('#' not in line and line.split()[-1].startswith('/opt/edra-tools/') for line in copies)
    assert {name for line in copies for name in line.split()[1:-1]} == {
        'tools/edra_lint',
        'tools/check.sh',
        'tools/yamlio.py',
        'tools/packages.py',
        'tools/install_ci_binaries.py',
        'pyproject.toml',
        '.clang-format',
        '.shellcheckrc',
        'docker/tools/requirements.txt',
        'docker/tools/binaries.json',
    }
    runs = '\n'.join(instructions)
    assert '--no-deps' not in runs
    assert 'python -m pip install --only-binary=:all: --require-hashes -r /opt/edra-tools/requirements.txt' in runs
    assert 'python -m pip check' in runs
    assert 'install_ci_binaries.py --manifest /opt/edra-tools/binaries.json' in runs
    assert '--dest /opt/edra-tools/bin --licenses-dir /opt/edra-tools/LICENSES/' in runs
    assert instructions[-1] == 'ENTRYPOINT ["bash", "/opt/edra-tools/bin/check.sh"]'
    assert os.access(ROOT / 'tools/check.sh', os.X_OK)


def test_tools_wheel_lock_matches_ruff_and_shared_python_pins():
    pins = _pins()['python']
    ruff = tomllib.loads((ROOT / 'pyproject.toml').read_text())['tool']['ruff']
    expected = {
        'ruff': ruff['required-version'],
        'clang-format': '==21.1.8',
        **{name.lower(): '==' + pins['requirements'][name] for name in ('pytest', 'PyYAML')},
    }
    folder = ROOT / 'docker/tools'
    direct = [Requirement(line) for line in _logical_instructions(folder / 'requirements.in')]
    assert {req.name.lower(): str(req.specifier) for req in direct} == expected
    expected.update({name.lower(): pin for name, pin in pins['constraints'].items() if name != 'numpy'})
    for version in ('3.12', '3.14'):
        for machine in ('x86_64', 'aarch64'):
            env = {'python_version': version, 'python_full_version': f'{version}.0', 'platform_machine': machine}
            locked = {}
            for line in _logical_instructions(folder / 'requirements.txt'):
                requirement, *hashes = line.split(' --hash=')
                req = Requirement(requirement)
                assert hashes and all(re.fullmatch('sha256:[a-f0-9]{64}', digest) for digest in hashes)
                if req.marker is None or req.marker.evaluate(env):
                    assert req.name.lower() not in locked
                    locked[req.name.lower()] = str(req.specifier)
            assert locked == expected


def test_ci_binary_pins_cover_both_linux_architectures():
    pins = json.loads((ROOT / 'docker/tools/binaries.json').read_text())
    assert set(pins) == {'actionlint', 'shellcheck'}
    assert pins['actionlint']['version'] == '1.7.12'
    assert pins['shellcheck']['version'] == '0.11.0'
    assert pins['actionlint']['archives']['amd64']['sha256'] == (
        '8aca8db96f1b94770f1b0d72b6dddcb1ebb8123cb3712530b08cc387b349a3d8'
    )
    for machine, arch in [('x86_64', 'amd64'), ('aarch64', 'arm64')]:
        assert install_ci_binaries.ARCHITECTURES[machine] == arch
        for name, expected in [
            ('actionlint', f'actionlint_1.7.12_linux_{arch}.tar.gz'),
            ('shellcheck', f'shellcheck-v0.11.0.linux.{machine}.tar.xz'),
        ]:
            release = pins[name]['archives'][arch]
            assert release['filename'] == expected
            assert re.fullmatch('[0-9a-f]{64}', release['sha256'])


def test_installer_verifies_before_extraction_and_ignores_unexpected_paths(tmp_path, monkeypatch):
    pin = json.loads((ROOT / 'docker/tools/binaries.json').read_text())['shellcheck']
    buf = io.BytesIO()
    with tarfile.open(mode='w:xz', fileobj=buf) as archive:
        for path in ('../escape', 'shellcheck-v0.11.0/shellcheck', 'shellcheck-v0.11.0/LICENSE.txt'):
            info = tarfile.TarInfo(path)
            info.size = 4
            archive.addfile(info, io.BytesIO(b'test'))
    monkeypatch.setattr(install_ci_binaries, 'urlopen', lambda url, timeout: io.BytesIO(buf.getvalue()))
    dest = tmp_path / 'bin'
    dest.mkdir()
    with pytest.raises(ValueError, match='SHA-256'):
        install_ci_binaries.install('shellcheck', pin, 'amd64', dest, tmp_path)
    assert not list(dest.iterdir())
    pin['archives']['amd64']['sha256'] = hashlib.sha256(buf.getvalue()).hexdigest()
    install_ci_binaries.install('shellcheck', pin, 'amd64', dest, tmp_path)
    assert (dest / 'shellcheck').stat().st_mode & 0o777 == 0o755
    assert (tmp_path / 'LICENSE.txt').read_bytes() == b'test'
    assert 'https://github.com/koalaman/shellcheck/tree/v0.11.0' in (tmp_path / 'NOTICE.txt').read_text()
    assert not (tmp_path / 'escape').exists()
