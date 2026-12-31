"""Validate the final check against the actual GitHub Actions string environment."""

import json
import os
import subprocess
import sys

import pytest

import edra_pytest

pytestmark = pytest.mark.repo
SCRIPT = edra_pytest.repo_root() / 'tools/ci_gate.py'
HEAVY = (
    'build-core',
    'build-sim',
    'desktop-core',
    'desktop-missions',
    'desktop-aruco',
    'arm64',
    'core-tests',
    'workspace',
    'flight-tests',
    'repo-in-core',
)


def gate(heavy='success', *, event='pull_request', draft='false', docker='true', overrides=None):
    results = {
        'static-checks': 'success',
        'host-repo': 'success',
        'docs-site': 'success',
        **dict.fromkeys(HEAVY, heavy),
    }
    results.update(overrides or {})
    needs = {job: {'result': result} for job, result in results.items() if result is not None}
    env = os.environ | {'NEEDS': json.dumps(needs), 'EVENT': event, 'DRAFT': draft, 'RUN_DOCKER': docker}
    return subprocess.run([sys.executable, SCRIPT], env=env, text=True, capture_output=True).returncode


@pytest.mark.parametrize(('draft', 'docker'), [('true', 'true'), ('true', 'false'), ('false', 'false')])
def test_only_static_success_and_all_heavy_skipped_pass_for_draft_or_docs(draft, docker):
    assert gate('skipped', draft=draft, docker=docker) == 0
    for job, result in [
        ('static-checks', 'failure'),
        ('host-repo', 'failure'),
        ('arm64', 'success'),
        ('desktop-missions', 'cancelled'),
    ]:
        assert gate('skipped', draft=draft, docker=docker, overrides={job: result}) != 0


def test_ready_code_pr_requires_success_even_with_string_false_draft():
    assert gate(draft='false') == 0
    assert gate('skipped', draft='false') != 0


@pytest.mark.parametrize('job', ['static-checks', 'host-repo', 'docs-site', *HEAVY])
@pytest.mark.parametrize('result', ['skipped', 'failure', 'cancelled', 'neutral', None])
def test_ready_code_rejects_missing_or_unsuccessful_jobs(job, result):
    assert gate(overrides={job: result}) != 0


@pytest.mark.parametrize('event', ['push', 'workflow_dispatch', 'unknown'])
def test_other_events_always_require_docker(event):
    assert gate(event=event) == 0
    assert gate(event=event, docker='false', draft='true') == 0
    assert gate('skipped', event=event, docker='false', draft='true') != 0


@pytest.mark.parametrize('bad', ['', 'False', '1', 'yes'])
def test_boolean_inputs_are_strict(bad):
    assert gate(draft=bad) != 0
    assert gate(docker=bad) != 0
