import os
import re
import signal
import subprocess

import pytest

import ci_changes
import ci_gate
import edra_pytest
import yamlio

pytestmark = pytest.mark.repo


ROOT = edra_pytest.repo_root()


def _workflow(name):
    return yamlio.load_unique((ROOT / '.github/workflows' / f'{name}.yaml').read_text(encoding='utf-8'))


def _runs(job):
    return '\n'.join(step.get('run', '') for step in job.get('steps', ()))


def _build_steps(job):
    return [step for step in job['steps'] if step.get('uses', '').startswith('docker/build-push-action@')]


def _action_steps(job, action):
    return [step for step in job['steps'] if step.get('uses', '').startswith(f'{action}@')]


def _needs(job):
    needs = job.get('needs', [])
    return {needs} if isinstance(needs, str) else set(needs)


def test_reusable_static_checks_run_without_docker():
    for name in ('ci', 'matrix', 'release'):
        caller = _workflow(name)['jobs']['static-checks']
        assert caller['uses'] == './.github/workflows/static-checks.yaml'
    workflow = _workflow('static-checks')
    call = workflow[True]['workflow_call']  # PyYAML reads unquoted "on" as True.
    assert set(call['inputs']) == {'event_name', 'base_sha', 'head_sha', 'mode'}
    assert call['inputs']['mode']['default'] == 'all'
    for name in ('matrix', 'release'):
        assert 'with' not in _workflow(name)['jobs']['static-checks']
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
    for step in checks['steps'][2:]:
        skip = 'checks' if 'pytest' in step['run'] else 'repo'
        assert step['if'] == f"inputs.mode != '{skip}'"
    assert '--no-deps' not in runs
    assert checks['outputs']['run_docker'] == '${{ steps.changes.outputs.run_docker }}'
    (changes,) = [step for step in checks['steps'] if step.get('id') == 'changes']
    assert changes['env'] == {key.upper(): '${{ inputs.' + key + ' }}' for key in call['inputs'] if key != 'mode'}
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
    assert jobs['host-repo'] == {'uses': './.github/workflows/static-checks.yaml', 'with': {'mode': 'repo'}}
    assert jobs['static-checks']['with'] == {
        'mode': 'checks',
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
        == set(jobs) - {'gate', 'docs-deploy'}
        == {'static-checks', 'host-repo', 'docs-site', *ci_gate.HEAVY}
    )
    (step,) = [step for step in gate['steps'] if step.get('run') == 'python3 tools/ci_gate.py']
    assert step['env'] == {
        'NEEDS': '${{ toJSON(needs) }}',
        'EVENT': '${{ github.event_name }}',
        'DRAFT': "${{ github.event.pull_request.draft || 'false' }}",
        'RUN_DOCKER': '${{ needs.static-checks.outputs.run_docker }}',
    }


def test_documentation_website_builds_always_and_publishes_only_main():
    jobs = _workflow('ci')['jobs']
    build, deploy = jobs['docs-site'], jobs['docs-deploy']
    assert not {'needs', 'if'} & build.keys()
    assert build['permissions'] == {'contents': 'read'}
    (site,) = [step for step in build['steps'] if step.get('run') == 'python3 tools/docs_site.py']
    assert not {'if', 'continue-on-error'} & site.keys()
    assert 'continue-on-error' not in build
    main_only = "github.event_name != 'pull_request' && github.ref == 'refs/heads/main'"
    (upload,) = _action_steps(build, 'actions/upload-pages-artifact')
    assert upload['if'] == deploy['if'] == main_only
    assert deploy['permissions'] == {'pages': 'write', 'id-token': 'write'}
    (publish,) = _action_steps(deploy, 'actions/deploy-pages')
    assert publish['if'] == "steps.pages.outputs.on == 'true'"


def test_release_ancestry_and_matrix_gates():
    assert _needs(_workflow('matrix')['jobs']['matrix']) == {'static-checks'}
    jobs = _workflow('release')['jobs']
    assert jobs['arm-flight']['uses'] == './.github/workflows/arm-flight.yaml'
    assert jobs['arm-flight']['with'] == {'camera': True}
    assert 'arm-flight' in _needs(jobs['publish'])
    for name in ('test-amd64', 'test-arm64'):
        assert _needs(jobs[name]) == {'static-checks', 'verify-release-ref'}
    assert jobs['test-arm64']['steps'][0]['name'] == 'Require a native ARM64 runner'
    verify = jobs['verify-release-ref']
    assert verify['permissions'] == {'contents': 'read', 'checks': 'read'}
    for name in ('ci', 'matrix'):
        assert _workflow(name)['permissions'] == {'contents': 'read'}
    assert verify['steps'][0]['with']['fetch-depth'] == 0
    runs = _runs(verify)
    assert runs.index('git fetch --no-tags origin main:refs/remotes/origin/main') < runs.index(
        'git merge-base --is-ancestor "$GITHUB_SHA" refs/remotes/origin/main'
    )


def _release_gate(tmp_path, name, **env):
    (step,) = [step for step in _workflow('release')['jobs']['verify-release-ref']['steps'] if step.get('name') == name]
    return subprocess.run(
        ['/bin/bash', '-e', '-c', step['run']],
        cwd=tmp_path,
        env={'PATH': f'{tmp_path}:{os.environ["PATH"]}', 'GITHUB_REPOSITORY': 'o/p', 'GITHUB_SHA': 'a' * 40} | env,
        capture_output=True,
        text=True,
        check=False,
    )


@pytest.mark.parametrize(
    'tag, published, repairs, passes',
    [
        ('v1.2.3', 'v1.2.3', 'v1.2.3', True),
        ('v1.2.3-rc1', 'v1.2.3', 'v1.2.3', True),
        ('v1.2.3', 'v1.2.2', 'v1.2.3', False),
        ('v1.2.3', 'v1.2.3', 'v1.2.2', False),
    ],
)
def test_release_requires_the_guides_to_name_the_tag(tmp_path, tag, published, repairs, passes):
    (tmp_path / 'docs').mkdir()
    (tmp_path / 'docs/published.md').write_text(f'version={published}\n')
    (tmp_path / 'docs/repairs.md').write_text(f'git switch -c fix/<name> {repairs}\n')
    result = _release_gate(tmp_path, 'Require the guides to name this version', GITHUB_REF_NAME=tag)
    assert (result.returncode == 0) is passes
    assert passes or 'must name v1.2.3' in result.stdout


def test_release_guides_name_one_version():
    version = re.search(r'^version=(v\d+\.\d+\.\d+)$', (ROOT / 'docs/published.md').read_text(), re.M)[1]
    assert f'git switch -c fix/<name> {version}\n' in (ROOT / 'docs/repairs.md').read_text()


@pytest.mark.parametrize(
    'gate, build, passes',
    [
        ('success', 'success', True),
        ('success', 'skipped', False),  # only documentation changed
        ('failure', 'success', False),
        ('cancelled', 'success', False),
        ('', '', False),
    ],
)
def test_release_requires_a_successful_gate(tmp_path, gate, build, passes):
    gh = tmp_path / 'gh'
    gh.write_text(f'#!/bin/sh\ncase "$2" in *check_name=build-core*) echo "{build}" ;; *) echo "{gate}" ;; esac\n')
    gh.chmod(0o755)
    result = _release_gate(tmp_path, 'Require a successful ci-gate on this commit', GITHUB_REF_NAME='v1.2.3')
    assert (result.returncode == 0) is passes
    assert passes or 'gh workflow run ci.yaml --ref v1.2.3' in result.stdout


def _path_filter_matches(filters, path):
    # GitHub's rule for `paths`: the last matching pattern decides; `*` stays within one directory.
    matched = False
    for pattern in filters:
        glob = re.escape(pattern.removeprefix('!'))
        glob = glob.replace(r'\*\*/', '(?:.*/)?').replace(r'\*\*', '.*').replace(r'\*', '[^/]*')
        if re.fullmatch(glob, path):
            matched = not pattern.startswith('!')
    return matched


def test_arm_flight_skips_what_ci_calls_docs_only():
    filters = _workflow('arm-flight')[True]['push']['paths']
    paths = (
        'README.md',
        'LICENSE',
        'nested/LICENSE',
        '.git-blame-ignore-revs',
        '.vscode/settings.json',
        'docs/dependencies.md',
        'docs/new/page.md',
        'docs/images/x.png',
        'docker/Dockerfile',
        'docker/notes.md',
        'tools/demo',
        'compose.yaml',
        'scenarios/x500.yaml',
        'src/package/README.md',
        'src/package/node.py',
        '.github/WORKFLOW.md',
        '.github/pull_request_template.md',
        '.github/ISSUE_TEMPLATE/bug.yml',
        '.github/workflows/ci.yaml',
        '.github/workflows/notes.md',
        '.github/actions/notes.md',
    )
    for path in paths:
        assert _path_filter_matches(filters, path) != ci_changes.docs_only(path), path


def test_arm_flight_triggers_and_keeps_the_shared_cache_free():
    workflow = _workflow('arm-flight')
    events = workflow[True]
    assert events['push']['branches'] == ['main']
    for event in ('workflow_call', 'workflow_dispatch'):
        assert events[event]['inputs']['camera'] == events['workflow_call']['inputs']['camera']
    assert 'pull_request' not in events
    (job,) = workflow['jobs'].values()
    builds = _build_steps(job)
    assert [step['with']['target'] for step in builds] == ['core', 'sim']
    assert not any('cache-to' in step['with'] for step in builds)
    assert job['steps'][0]['name'] == 'Require a native ARM64 runner'
    # A release can only be finished by repeating this job if its logs get a new name.
    assert 'github.run_attempt' in job['steps'][-1]['with']['name']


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
        ('ci', 'arm64'),
        ('ci', 'workspace'),
        ('ci', 'flight-tests'),
        ('ci', 'desktop-core'),
        ('ci', 'desktop-missions'),
        ('ci', 'desktop-aruco'),
        ('release', 'test-amd64'),
        ('release', 'test-arm64'),
    ):
        steps = _workflow(workflow)['jobs'][job_name]['steps']
        for step in steps:
            script = re.sub(r'\$\{\{.*?\}\}', 'expression', step.get('run', ''))
            for query in ('image inspect', 'local reference-core', 'local reference-sim', 'local reference-tools'):
                if query not in script:
                    continue
                result = subprocess.run(
                    ['/bin/bash', '-e', '-c', script],
                    cwd=tmp_path,
                    text=True,
                    capture_output=True,
                    env={
                        'PATH': f'{tmp_path}:/usr/bin:/bin',
                        'FAIL_ON': query,
                        'GITHUB_ENV': outputs,
                        'GITHUB_OUTPUT': outputs,
                    },
                )
                assert result.returncode == 42, (job_name, query, result.stderr)


def test_workflows_use_guarded_cleanup_even_on_failure():
    assert _workflow('matrix')['concurrency']['group']
    for workflow in ('ci', 'matrix', 'release', 'arm-flight'):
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
            assert runs.count('pytest -q -m core /opt/reference/tests') == (1 if workflow == 'release' else 0)


def test_ros_tests_run_with_the_network_settings_of_the_compose_files():
    # Without them most full-size camera images are lost, and a camera test may see none.
    for workflow in ('ci', 'release'):
        text = (ROOT / f'.github/workflows/{workflow}.yaml').read_text()
        commands = [line for line in text.splitlines() if '/opt/reference/tests' in line and 'docker run' in line]
        assert len(commands) == (3 if workflow == 'release' else 2), workflow
        assert all('-e FASTDDS_BUILTIN_TRANSPORTS=UDPv4 ' in line for line in commands), workflow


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
    (save,) = [step for step in steps if 'docker save' in step.get('run', '')]
    assert steps.index(host) < steps.index(build) < steps.index(image) < steps.index(save)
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


def test_core_matrix_requires_both_groups_on_both_native_architectures():
    job = _workflow('ci')['jobs']['core-tests']
    assert _needs(job) == {'build-core', 'arm64'}
    assert job['strategy'] == {
        'fail-fast': False,
        'matrix': {'arch': ['amd64', 'arm64'], 'group': ['missions', 'other']},
    }
    assert (
        job['runs-on']
        == "${{ matrix.arch == 'arm64' && (vars.CI_ARM64_RUNNER || 'ubuntu-24.04-arm') || vars.CI_DESKTOP_RUNNER || 'ubuntu-24.04' }}"
    )
    assert not _build_steps(job)
    (download,) = _action_steps(job, 'actions/download-artifact')
    assert download['with']['name'] == "${{ matrix.arch == 'arm64' && 'arm64-core' || 'image-core' }}"
    load, collection, tests = job['steps'][-3:]
    assert job['steps'].index(download) < job['steps'].index(load)
    assert load['env'] == {
        'ARCH': '${{ matrix.arch }}',
        'AMD64_FP': '${{ needs.build-core.outputs.core_fingerprint }}',
        'ARM64_FP': '${{ needs.arm64.outputs.core_fingerprint }}',
    }
    assert load['run'].index('docker load') < load['run'].index('verify-local reference-core:ci "$expected"')
    assert collection['if'] == "matrix.group == 'missions'"
    assert 'pytest -q -m core /workspace/tests/repo/test_collection.py' in collection['run']
    assert '--core-group' not in collection['run']
    assert tests['env'] == {'GROUP': '${{ matrix.group }}'}
    assert 'pytest -q -m core /opt/reference/tests --core-group "$GROUP"' in tests['run']
    for step in (job, download, load, tests):
        assert 'if' not in step and 'continue-on-error' not in step
    assert 'continue-on-error' not in collection


def test_core_consumer_checks_native_host_platform_and_fingerprint(tmp_path):
    load = _workflow('ci')['jobs']['core-tests']['steps'][-3]['run']
    for name, script in {
        'uname': 'echo "$HOST"',
        'docker': 'if [[ "$1" == image ]]; then echo "$PLATFORM"; fi',
        'python3': '[[ "$*" == "tools/image_fingerprint.py verify-local reference-core:ci $WANTED" ]]',
    }.items():
        stub = tmp_path / name
        stub.write_text('#!/bin/bash\n' + script + '\n')
        stub.chmod(0o755)
    for arch, host, wrong in [('amd64', 'x86_64', 'arm64'), ('arm64', 'aarch64', 'amd64')]:
        env = {
            'PATH': str(tmp_path),
            'ARCH': arch,
            'HOST': host,
            'PLATFORM': 'linux/' + arch,
            'WANTED': arch,
            'AMD64_FP': 'amd64',
            'ARM64_FP': 'arm64',
        }
        for change in ({}, {'HOST': 'wrong'}, {'PLATFORM': 'linux/' + wrong}, {'WANTED': wrong}):
            result = subprocess.run(['/bin/bash', '-e', '-c', load], env=env | change, cwd=tmp_path)
            assert (result.returncode == 0) == (not change)


def test_every_flight_selection_and_the_repository_tests_inside_core_have_a_job():
    jobs = _workflow('ci')['jobs']
    flights = jobs['flight-tests']
    assert flights['strategy']['fail-fast'] is False
    groups = [entry['group'] for entry in flights['strategy']['matrix']['include']]
    assert len(groups) == len(set(groups))  # Each group uploads its logs under its own name.
    (tests,) = [step for step in flights['steps'] if 'tools/demo test' in step.get('run', '')]
    # test_collection.py checks that the selections cover each flight test once.
    assert tests['env'] == {'SELECT': '${{ matrix.select }}'}
    assert 'tools/demo test --flight -k "$SELECT"' in tests['run']
    repo = jobs['repo-in-core']
    assert _needs(repo) == {'build-core'}
    (download,) = _action_steps(repo, 'actions/download-artifact')
    assert download['with']['name'] == 'image-core'
    load, run, upload = repo['steps'][-3:]
    assert load['run'].index('docker load') < load['run'].index('verify-local reference-core:ci')
    assert '${{ needs.build-core.outputs.core_fingerprint }}' in load['run']
    assert 'pytest -q -m repo /workspace/tests' in run['run']
    assert run['shell'] == 'bash'  # Turns on pipefail, so failed tests are not hidden by tee.
    assert upload['if'] == 'always()' and upload['with']['name'] == 'repo-in-core-logs'
    for step in (repo, tests, load, run):
        assert not {'if', 'continue-on-error'} & step.keys()
    assert 'continue-on-error' not in flights and 'if' not in flights


def test_ci_workflow_parallel_desktop_jobs_and_cache_contract():
    ci = _workflow('ci')
    assert (
        ci['concurrency']['group']
        == "${{ github.workflow }}-${{ github.ref }}-${{ github.event.pull_request.draft && 'draft' || 'ready' }}"
    )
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
        image_upload, log_upload = _action_steps(job, 'actions/upload-artifact')
        assert log_upload.get('if') == 'always()'
        assert log_upload['with']['name'] == artifact_name

        # The tested image itself goes to the test jobs; the shared cache only speeds up the build.
        archive = f'{target}.tar.zst'
        (save,) = [step for step in job['steps'] if 'docker save' in step.get('run', '')]
        assert save['run'] == f'docker save {tag} | zstd -T0 -3 -o "$RUNNER_TEMP/{archive}"'
        assert save['shell'] == 'bash'  # Turns on pipefail, so a failed save stops the job.
        for step in (save, image_upload):
            assert not {'if', 'continue-on-error'} & step.keys()
        assert image_upload['with'] == {
            'name': f'image-{target}',
            'path': '${{ runner.temp }}/' + archive,
            'if-no-files-found': 'error',
            'compression-level': 0,
            'retention-days': 1,
        }
        tests = [step for step in job['steps'] if 'pytest' in step.get('run', '')]
        order = [job['steps'].index(step) for step in (save, image_upload, *tests)]
        assert bool(tests) == (target == 'sim') and order == sorted(order)

    bc_runs = _runs(jobs['build-core'])
    assert 'docker rmi reference-core:ci' not in bc_runs
    assert 'pytest' not in bc_runs
    ws = _runs(jobs['workspace'])
    assert ws.index('verify-local') < ws.index('tools/demo dev-build --platform-dev')
    assert 'tools/demo up pad_visit --check --software' in ws
    assert 'dev-build' not in _runs(jobs['desktop-core'])
    bs_runs = _runs(jobs['build-sim'])
    assert 'pytest -q -m sim /opt/reference/tests' in bs_runs
    assert 'pytest -q -m sim /workspace/tests/repo/test_collection.py' in bs_runs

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
    assert 'pytest' not in arm_runs
    assert 'docker save reference-core:ci' in arm_runs
    archive, logs = _action_steps(jobs['arm64'], 'actions/upload-artifact')
    assert archive['with']['name'] == 'arm64-core'
    assert archive['with']['path'] == '${{ runner.temp }}/core.tar.zst'
    assert archive['with']['if-no-files-found'] == 'error'
    assert archive['with']['retention-days'] == 1
    assert logs['if'] == 'always()'
    assert jobs['arm64']['outputs'] == jobs['build-core']['outputs']

    expected_artifacts = {
        'workspace': 'workspace-logs',
        'desktop-core': 'desktop-core-logs',
        'desktop-missions': 'desktop-missions-logs',
        'desktop-aruco': 'desktop-aruco-logs',
        'flight-tests': 'flight-tests-${{ matrix.group }}-logs',
    }
    for job_name, artifact_name in expected_artifacts.items():
        job = jobs[job_name]
        assert _needs(job) == {'build-core', 'build-sim'}
        uses_list = [str(step.get('uses', '')) for step in job['steps']]
        assert './.github/actions/prepare-runner' in uses_list
        # Only images of this run: no build, no shared cache and no registry in a test job.
        assert not _build_steps(job)
        assert 'cache-from' not in str(job) and 'docker pull' not in _runs(job)
        (download,) = _action_steps(job, 'actions/download-artifact')
        assert download['with'] == {
            'pattern': 'image-*',
            'path': '${{ runner.temp }}/images',
            'merge-multiple': True,
        }
        (load,) = [step for step in job['steps'] if 'docker load' in step.get('run', '')]
        (check,) = [step for step in job['steps'] if 'verify-local' in step.get('run', '')]
        first_run = next(step for step in job['steps'] if re.search(r'tools/demo (up|test)', step.get('run', '')))
        for step in (download, load, check):
            assert not {'if', 'continue-on-error'} & step.keys()
        order = [job['steps'].index(step) for step in (download, load, check, first_run)]
        assert order == sorted(order)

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
    assert 'for scenario in downstream_example mission_route flight_report; do' in missions_runs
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
    assert aruco_runs.count('tools/demo mission') == 3  # two evaluations and the several-pads flight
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
    assert release['concurrency'] == {'group': 'release-${{ github.ref }}', 'cancel-in-progress': False}
    assert {'test-amd64', 'test-arm64', 'publish'} <= release['jobs'].keys()
    for rel_job in ('test-amd64', 'test-arm64'):
        for bstep in _build_steps(release['jobs'][rel_job]):
            assert 'cache-to' not in bstep['with']
            assert 'platforms' in bstep['with']
            build_args = bstep['with'].get('build-args', '')
            for arg_name in ('EDRA_VERSION=', 'EDRA_REVISION='):
                assert arg_name in build_args, (rel_job, arg_name)
    amd64_runs = _runs(release['jobs']['test-amd64'])
    arm64_runs = _runs(release['jobs']['test-arm64'])
    for rel_job_name, runs in (('test-amd64', amd64_runs), ('test-arm64', arm64_runs)):
        assert 'TESTED_CORE_FP=' in runs
        assert 'TESTED_TOOLS_FP=' in runs
        assert 'tools/image_fingerprint.py local reference-core:local' in runs
        assert 'tools/image_fingerprint.py local reference-tools:local' in runs
        assert 'tools/image_fingerprint.py verify-registry' in runs
        assert '--require-label' in runs
        assert 'docker run --rm --network none --read-only' in runs
        assert 'reference-tools:local' in runs
        assert 'platform-meta.json' in runs
        assert 'core_abi_packages=' in runs
        assert 'pytest -q -m core /workspace/tests/repo/test_collection.py' in runs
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
    assert 'sim_abi_packages=' in amd64_runs
    assert 'px4_binary_sha256=' in amd64_runs
    assert 'pytest -q -m sim /workspace/tests/repo/test_collection.py' in amd64_runs

    assert {
        'core_amd64_digest',
        'sim_amd64_digest',
        'tools_amd64_digest',
        'core_amd64_abi_packages',
        'sim_amd64_abi_packages',
        'px4_binary_sha256',
    } <= set(release['jobs']['test-amd64']['outputs'])
    assert {
        'core_arm64_digest',
        'tools_arm64_digest',
        'core_arm64_abi_packages',
    } <= set(release['jobs']['test-arm64']['outputs'])

    pub_job = release['jobs']['publish']
    pub_runs = _runs(pub_job)
    assert '--prefer-index=false' in pub_runs
    assert 'docker pull' not in pub_runs
    assert 'fetch_registry_manifest' not in pub_runs
    assert 'parse_index_platforms' in pub_runs
    assert 'missing_markers' not in pub_runs
    assert 'check_cross_arch_abi_parity' in pub_runs
    assert "'tools/demo'" in pub_runs
    assert "'imagetools', 'inspect', '--raw'" in pub_runs
    assert 'tools/stage_platform_bundle.py' in pub_runs
    assert 'mktemp -d' in pub_runs
    assert 'SOURCE_DATE_EPOCH' in pub_runs
    assert '--require-label' in pub_runs
    assert 'platform_ref=' in pub_runs
    assert 'artifacts/platform.json' in pub_runs
    assert 'artifacts/image-digests.txt' in pub_runs
    assert '$GITHUB_STEP_SUMMARY' in pub_runs
    idx_tag_core_sim_tools = _find_step_index(pub_job['steps'], 'Stage core, sim and tools')
    idx_push_platform = _find_step_index(pub_job['steps'], 'Build and push multi-arch platform image')
    idx_tag_platform = _find_step_index(pub_job['steps'], 'Stage platform and verify')
    assert idx_tag_core_sim_tools < idx_push_platform < idx_tag_platform
    (plat_build,) = _build_steps(pub_job)
    assert plat_build['with']['file'] == 'docker/platform/Dockerfile'
    assert plat_build['with']['platforms'] == 'linux/amd64,linux/arm64'
    assert 'SOURCE_DATE_EPOCH=' in plat_build['with']['build-args']
    (upload_step,) = [
        step for step in pub_job['steps'] if str(step.get('uses', '')).startswith('actions/upload-artifact@')
    ]
    assert 'artifacts/image-digests.txt' in upload_step['with']['path']
    assert 'artifacts/platform.json' in upload_step['with']['path']
    assert 'platform_index=' in pub_runs


@pytest.mark.parametrize(
    ('job', 'scenario', 'check'),
    [('desktop-aruco', 'target_map', 'verify'), ('desktop-core', 'x500', 'failsafe')],
)
def test_desktop_flight_failure_stops_the_step(tmp_path, job, scenario, check):
    steps = _workflow('ci')['jobs'][job]['steps']
    (flight,) = [step for step in steps if re.match(rf'tools/demo up {scenario}\b', step.get('run', ''))]
    assert not {'if', 'continue-on-error'} & flight.keys()
    (tmp_path / 'artifacts').mkdir()
    demo = tmp_path / 'tools/demo'
    demo.parent.mkdir()
    demo.write_text(f'#!/bin/bash\nif [[ "$1" == {check} ]]; then exit 42; fi\n')
    demo.chmod(0o755)
    result = subprocess.run(['/bin/bash', '-e', '-c', flight['run']], cwd=tmp_path)
    assert result.returncode == 42


@pytest.mark.parametrize('broken', [None, 'record-round-trip', 'mission', 'judge'])
@pytest.mark.parametrize(
    ('job', 'scenario', 'folder', 'expected'),
    [
        ('workspace', 'pad_visit', 'example_workspace/', 'pad_hidden'),
        ('desktop-aruco', 'several_pads', '', 'pad_east pad_north pad_south_west'),
    ],
)
def test_a_landing_is_recorded_and_judged(tmp_path, broken, job, scenario, folder, expected):
    steps = _workflow('ci')['jobs'][job]['steps']
    (flight,) = [step for step in steps if scenario in step.get('run', '')]
    for name in ('tools', 'artifacts', f'{folder}artifacts'):
        (tmp_path / name).mkdir(parents=True, exist_ok=True)
    demo, docker, sleep = tmp_path / 'tools/demo', tmp_path / 'docker', tmp_path / 'sleep'
    demo.write_text("""#!/bin/bash
if [[ "$1" == record-round-trip ]]; then
  echo $$ > recorder
  if [[ "$BROKEN" == "$1" ]]; then exit 42; fi
  echo 'Ready. Run'
  read -r
  echo {} > "${EDRA_PROJECT_ROOT:-.}/artifacts/flight-round-trip.json"
elif [[ "$1" == mission && "$BROKEN" == mission ]]; then
  exit 42
fi
""")
    docker.write_text("""#!/bin/bash
[[ "$*" == *"--many --expect $EXPECTED" && -s artifacts/flight-round-trip.json ]] || exit 2
if [[ "$BROKEN" == judge ]]; then exit 1; fi
touch judged
""")
    sleep.write_text('#!/bin/bash\n')
    for program in (demo, docker, sleep):
        program.chmod(0o755)
    env = {
        'PATH': f'{tmp_path}:/usr/bin:/bin',
        'RUNNER_TEMP': str(tmp_path),
        'BROKEN': broken or '',
        'EXPECTED': expected,
    }
    result = subprocess.run(['/bin/bash', '-e', '-c', flight['run']], cwd=tmp_path, env=env, timeout=30)
    recorder = int((tmp_path / 'recorder').read_text())
    try:
        os.kill(recorder, signal.SIGKILL)
    except ProcessLookupError:
        pass
    else:
        pytest.fail('the recorder was still running')
    assert (result.returncode == 0) == (tmp_path / 'judged').exists() == (broken is None)
    assert (tmp_path / 'artifacts/flight-round-trip.json').exists() == (broken != 'record-round-trip')
    if broken == 'mission':
        assert result.returncode == 42
    arena = 'hidden_pad' if job == 'workspace' else 'three_pads'
    pads = (ROOT / f'scenarios/arenas/{arena}.yaml').read_text()
    assert all(f'- name: {name}\n' in pads for name in expected.split())


def test_test_jobs_load_both_images_and_stop_on_a_bad_archive(tmp_path):
    images = tmp_path / 'images'
    images.mkdir()
    docker = tmp_path / 'docker'
    docker.write_text('#!/bin/bash\necho "$*" >> "$CALLS"\ngrep -q good "$3"\n')
    docker.chmod(0o755)
    calls = tmp_path / 'calls'
    env = {'PATH': f'{tmp_path}:/usr/bin:/bin', 'RUNNER_TEMP': str(tmp_path), 'CALLS': str(calls)}
    jobs = _workflow('ci')['jobs']
    for name in ('desktop-core', 'desktop-missions', 'desktop-aruco', 'workspace'):
        (load,) = [step['run'] for step in jobs[name]['steps'] if 'docker load' in step.get('run', '')]
        for bad in (None, 'core', 'sim'):
            for image in ('core', 'sim'):
                (images / f'{image}.tar.zst').write_text('broken' if image == bad else 'good')
            calls.write_text('')
            result = subprocess.run(['/bin/bash', '-e', '-c', load], cwd=tmp_path, env=env)
            assert (result.returncode == 0) == (bad is None), (name, bad)
            if bad is None:
                assert sorted(calls.read_text().splitlines()) == [
                    f'load --input {images}/{image}.tar.zst' for image in ('core', 'sim')
                ]


def _find_step_index(steps, name_fragment):
    for idx, step in enumerate(steps):
        if name_fragment in step.get('name', ''):
            return idx
    raise AssertionError(f'Missing step containing {name_fragment!r}')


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


def test_workflows_use_fork_safe_runner_variables():
    desktop_expr = "${{ vars.CI_DESKTOP_RUNNER || 'ubuntu-24.04' }}"
    arm64_expr = "${{ vars.CI_ARM64_RUNNER || 'ubuntu-24.04-arm' }}"

    ci = _workflow('ci')
    for job_name in ('build-core', 'build-sim', 'desktop-core', 'desktop-missions', 'desktop-aruco', 'workspace'):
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


def test_a_teams_copy_of_the_example_gets_its_own_checks():
    text = (ROOT / 'example_workspace/.github/workflows/checks.yaml').read_text(encoding='utf-8')
    workflow = yamlio.load_unique(text)
    assert workflow['permissions'] == {'contents': 'read'}
    assert workflow[True] == {'pull_request': None, 'push': {'branches': ['main']}}
    assert workflow['concurrency']['group'] == '${{ github.workflow }}-${{ github.ref }}'
    (job,) = workflow['jobs'].values()
    assert job['timeout-minutes']
    # The same actions at the same commits as ours, so that one update covers both.
    ours = (ROOT / '.github/workflows/ci.yaml').read_text(encoding='utf-8')
    for line in text.splitlines():
        if 'uses:' in line:
            assert line.split('uses:')[1].strip() in ours, 'update example_workspace/.github/workflows/checks.yaml too'
    # A team has the published platform only: no file of this repository.
    runs = _runs(job)
    assert 'tools/demo' not in runs
    commands = re.findall(r'launcher/edra ([a-z-]+)', runs)
    assert commands == ['check', 'deps', 'dev-build', 'test', 'up', 'camera', 'mission', 'logs', 'down']
    stop = next(step for step in job['steps'] if step.get('name') == 'Stop the simulator')
    assert stop['if'] == 'always()'
