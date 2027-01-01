"""A stopped release can finish from the same verified digests."""

import hashlib
import json
import os
import re
import runpy
import subprocess
import sys
from pathlib import Path

import pytest

import edra_pytest
import promote_release as release
import yamlio

pytestmark = pytest.mark.repo
ROOT = edra_pytest.repo_root()
JOBS = yamlio.load_unique((ROOT / '.github/workflows/release.yaml').read_text())['jobs']
SERVICES = ('core', 'sim', 'tools', 'platform')
VARIABLES = ('CORE_INDEX', 'SIM_AMD64', 'TOOLS_INDEX', 'PLATFORM_REF')
VERSION = 'v1.2.3'
RUN = subprocess.run  # The registry fixture replaces it for the script under test.


def sha(body):
    return 'sha256:' + hashlib.sha256(body).hexdigest()


def index(name):
    children = [
        {'digest': sha(f'{name}-{arch}'.encode()), 'platform': {'os': 'linux', 'architecture': arch}}
        for arch in ('amd64', 'arm64')
    ]
    return json.dumps({'manifests': children}).encode()


BLOBS = {'core': index('core'), 'sim': b'{}', 'tools': index('tools'), 'platform': index('platform')}
REFS = [f'ghcr.io/org/{name}@{sha(BLOBS[name])}' for name in SERVICES]
TAGS = [f'ghcr.io/org/{name}:{VERSION}' for name in SERVICES]


def run_script(monkeypatch):
    monkeypatch.setenv('GITHUB_REF_NAME', VERSION)
    runpy.run_path(str(ROOT / 'tools/promote_release.py'), run_name='__main__')


def run_verify_step(folder):
    """Run the step that records the references, with a fake registry and child programs that print."""
    (step,) = [step for step in JOBS['publish']['steps'] if step.get('id') == 'verify']
    (folder / 'tools').mkdir()
    (folder / 'artifacts').mkdir()
    (folder / 'tools/image_fingerprint.py').write_text(
        'import json\n'
        'def parse_index_platforms(raw, context):\n'
        "    return {(m['platform']['os'], m['platform']['architecture']): m['digest']\n"
        "            for m in json.loads(raw)['manifests']}\n"
        "if __name__ == '__main__':\n"
        "    print('child output')\n"
    )
    docker = folder / 'docker'
    docker.write_text(
        '#!/bin/sh\nif [ "$3" = inspect ]; then name=${5##*/}; cat "${name%:*}.json"; else echo child output; fi\n'
    )
    docker.chmod(0o755)
    for name, body in BLOBS.items():
        (folder / f'{name}.json').write_bytes(body)
    env = {name: sha('-'.join(name.lower().split('_')[:2]).encode()) for name in step['env']}
    env |= {'SIM_AMD64_DIGEST': sha(BLOBS['sim']), 'PLATFORM_DIGEST': sha(BLOBS['platform'])}
    env |= dict.fromkeys(('STAGING_TAG', 'EDRA_VERSION', 'EDRA_REVISION', 'EDRA_RELEASE_ID'), 'x')
    env |= {'GHCR_REPO': 'ghcr.io/org', 'GITHUB_OUTPUT': 'output', 'GITHUB_STEP_SUMMARY': 'summary'}
    env['PATH'] = os.pathsep.join([str(folder), str(Path(sys.executable).parent), '/usr/bin', '/bin'])
    RUN(['/bin/bash', '-e', '-c', step['run']], cwd=folder, env=env, check=True)
    lines = (folder / 'artifacts/image-digests.txt').read_text().splitlines()
    assert all(re.fullmatch(r'\w+=ghcr\.io/org/\w+@sha256:[0-9a-f]{64}', line) for line in lines), lines
    return dict(line.split('=', 1) for line in (folder / 'output').read_text().splitlines())


def follow(expressions, source, values):
    """Replace each `${{ <source>.<name> }}` with its value."""
    pattern = r'\$\{\{ ' + re.escape(source) + r'\.(\w+) \}\}'
    return {key: values[re.fullmatch(pattern, expression)[1]] for key, expression in expressions.items()}


def test_publish_only_stages_and_promote_runs_only_after_success():
    stage, promote = JOBS['publish'], JOBS['promote']
    assert stage['env']['STAGING_TAG'] == 'staging-${{ github.run_id }}-${{ github.run_attempt }}'
    runs = '\n'.join(step.get('run', '') for step in stage['steps'])
    assert runs.count("tag = os.environ['STAGING_TAG']") == 2
    assert "('org.opencontainers.image.version', os.environ['EDRA_VERSION'])" in runs
    assert 'promote_release.py' not in runs
    assert stage['timeout-minutes'] == promote['timeout-minutes'] == 30
    assert promote['needs'] == 'publish'
    assert promote['permissions'] == {'contents': 'read', 'packages': 'write'}
    for part in (promote, *promote['steps']):
        assert not {'if', 'continue-on-error'} & part.keys()
    assert [step.get('uses', step.get('run')).split('@')[0] for step in promote['steps']] == [
        'actions/checkout',
        './.github/actions/prepare-runner',
        'docker/setup-buildx-action',
        'docker/login-action',
        'python3 tools/promote_release.py',
    ]
    assert promote['steps'][3]['with'] == {
        'registry': 'ghcr.io',
        'username': '${{ github.actor }}',
        'password': '${{ secrets.GITHUB_TOKEN }}',
    }


@pytest.fixture
def registry(monkeypatch):
    tags = {}
    calls = []
    faults = {}

    def docker(args, *, check):
        if args[1] == '--config':
            assert not list(Path(args[2]).iterdir())
            assert args[3] == 'pull'
            calls.append(('pull', args[-1]))
            return subprocess.CompletedProcess(args, int(args[-1] == faults.get('private')))
        assert args[1:6] == ['buildx', 'imagetools', 'create', '--prefer-index=false', '-t']
        tag, ref = args[-2:]
        calls.append(('tag', tag))
        if tag == faults.get('fail'):
            raise subprocess.CalledProcessError(1, args)
        assert tag not in tags and ref in REFS
        tags[tag] = b'other content' if tag == faults.get('alter') else BLOBS[ref.split('@')[0].split('/')[-1]]

    monkeypatch.setattr(release.fp, 'fetch_registry_manifest', tags.get)
    monkeypatch.setattr(release.subprocess, 'run', docker)
    return tags, calls, faults


def test_publish_hands_its_references_to_the_promote_script(tmp_path, monkeypatch, registry):
    tags, calls, _ = registry
    outputs = follow(JOBS['publish']['outputs'], 'steps.verify.outputs', run_verify_step(tmp_path))
    for name, value in follow(JOBS['promote']['steps'][-1]['env'], 'needs.publish.outputs', outputs).items():
        monkeypatch.setenv(name, value)
    run_script(monkeypatch)
    assert calls[:4] == [('pull', ref) for ref in REFS]
    assert [name for action, name in calls if action == 'tag'] == TAGS
    assert tags == dict(zip(TAGS, (BLOBS[name] for name in SERVICES), strict=True))


@pytest.mark.parametrize('variable', VARIABLES)
@pytest.mark.parametrize(
    'damage',
    [
        lambda ref: None,
        lambda ref: '',
        lambda ref: ref.replace('@sha256:', ':'),
        lambda ref: ref[:-1],
        lambda ref: ref.replace('@', '-other@'),
    ],
    ids=['unset', 'empty', 'tag', 'short', 'other-image'],
)
def test_bad_reference_stops_before_anything(monkeypatch, registry, variable, damage):
    _, calls, _ = registry
    for name, ref in zip(VARIABLES, REFS, strict=True):
        value = damage(ref) if name == variable else ref
        if value is None:
            monkeypatch.delenv(name, raising=False)
        else:
            monkeypatch.setenv(name, value)
    with pytest.raises(SystemExit, match=f'{variable} must be'):
        run_script(monkeypatch)
    assert not calls


def test_private_package_stops_all_tags_and_says_where_to_fix_it(registry):
    tags, calls, faults = registry
    faults['private'] = REFS[1]
    with pytest.raises(SystemExit, match=r'Package settings.*Change visibility.*Public.*Re-run failed jobs'):
        release.promote(VERSION, REFS)
    assert calls == [('pull', ref) for ref in REFS]
    assert not tags


def test_last_tag_conflict_prevents_even_the_first_write(registry):
    tags, calls, _ = registry
    tags[TAGS[-1]] = b'another release'
    with pytest.raises(SystemExit, match='overwrite'):
        release.promote(VERSION, REFS)
    assert not any(action == 'tag' for action, _ in calls)


def test_a_tag_that_reads_back_different_stops_the_release(registry):
    tags, _, faults = registry
    faults['alter'] = TAGS[0]
    with pytest.raises(SystemExit, match='does not match'):
        release.promote(VERSION, REFS)
    assert list(tags) == TAGS[:1]


@pytest.mark.parametrize('late', [1, 3, 4])
def test_a_new_tag_may_show_up_late_but_not_never(registry, monkeypatch, late):
    tags, _, _ = registry
    reads, waited = [], []

    def fetch(tag):
        if tag in tags:
            reads.append(tag)
        return tags.get(tag) if reads.count(tag) > late else None

    monkeypatch.setattr(release.fp, 'fetch_registry_manifest', fetch)
    monkeypatch.setattr(release.time, 'sleep', waited.append)
    if late < 4:
        release.promote(VERSION, REFS)
        assert list(tags) == TAGS
    else:
        with pytest.raises(SystemExit, match='does not match'):
            release.promote(VERSION, REFS)
        assert sum(waited) == 17


def test_partial_promotion_retries_only_missing_tags(registry):
    tags, calls, faults = registry
    faults['fail'] = TAGS[2]
    with pytest.raises(subprocess.CalledProcessError):
        release.promote(VERSION, REFS)
    assert calls[:4] == [('pull', ref) for ref in REFS]
    assert list(tags) == TAGS[:2]
    calls.clear()
    faults.clear()
    release.promote(VERSION, REFS)
    assert [name for action, name in calls if action == 'tag'] == TAGS[2:]
    assert list(tags) == TAGS
    assert calls[-4:] == [('pull', tag) for tag in TAGS]
    calls.clear()
    release.promote(VERSION, REFS)
    assert not any(action == 'tag' for action, _ in calls)
