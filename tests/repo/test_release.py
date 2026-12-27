"""A stopped release can finish from the same verified digests."""

import hashlib
import subprocess
from pathlib import Path

import pytest

import edra_pytest
import promote_release as release
import yamlio

pytestmark = pytest.mark.repo
ROOT = edra_pytest.repo_root()
SERVICES = ('core', 'sim', 'tools', 'platform')
VERSION = 'v1.2.3'


def test_only_staging_tags_before_promote_and_handoff_by_artifact():
    jobs = yamlio.load_unique((ROOT / '.github/workflows/release.yaml').read_text())['jobs']
    stage = jobs['publish']
    assert stage['env']['STAGING_TAG'] == 'staging-${{ github.run_id }}-${{ github.run_attempt }}'
    runs = '\n'.join(step.get('run', '') for step in stage['steps'])
    assert runs.count("tag = os.environ['STAGING_TAG']") == 2
    assert "('org.opencontainers.image.version', os.environ['EDRA_VERSION'])" in runs
    assert 'promote_release.py' not in runs
    assert stage['steps'][-1]['id'] == 'evidence'
    assert stage['outputs']['evidence'] == '${{ steps.evidence.outputs.artifact-id }}'
    promote = jobs['promote']
    assert promote['needs'] == 'publish'
    assert any(
        step.get('uses', '').startswith('actions/download-artifact@')
        and step['with']['artifact-ids'] == '${{ needs.publish.outputs.evidence }}'
        for step in promote['steps']
    )
    assert promote['steps'][-1]['run'] == 'python3 tools/promote_release.py'
    assert all('docker/build-push-action' not in step.get('uses', '') for step in promote['steps'])


@pytest.fixture
def registry(monkeypatch):
    blobs = {name: name.encode() for name in SERVICES}
    images = [f'ghcr.io/org/{name}@sha256:{hashlib.sha256(body).hexdigest()}' for name, body in blobs.items()]
    tags = {}
    calls = []

    def docker(args, *, check):
        if args[1] == '--config':
            assert not list(Path(args[2]).iterdir())
            assert args[3] == 'pull'
            calls.append(('pull', args[-1]))
            return subprocess.CompletedProcess(args, int(args[-1] == denied[0]))
        assert args[1:6] == ['buildx', 'imagetools', 'create', '--prefer-index=false', '-t']
        tag, ref = args[-2:]
        calls.append(('tag', tag))
        if tag == denied[0]:
            raise subprocess.CalledProcessError(1, args)
        assert tag not in tags and ref in images
        tags[tag] = blobs[ref.split('@')[0].split('/')[-1]]

    denied = [None]
    monkeypatch.setattr(release.fp, 'fetch_registry_manifest', tags.get)
    monkeypatch.setattr(release.subprocess, 'run', docker)
    return images, tags, calls, denied


def test_private_package_stops_all_tags_and_says_where_to_fix_it(registry):
    images, tags, calls, denied = registry
    denied[0] = images[1]
    with pytest.raises(SystemExit, match=r'Package settings.*Change visibility.*Public.*Re-run failed jobs'):
        release.promote(VERSION, images)
    assert calls == [('pull', ref) for ref in images]
    assert not tags


def test_last_tag_conflict_prevents_even_the_first_write(registry):
    images, tags, calls, _ = registry
    tags[f'ghcr.io/org/platform:{VERSION}'] = b'another release'
    with pytest.raises(SystemExit, match='overwrite'):
        release.promote(VERSION, images)
    assert not any(action == 'tag' for action, _ in calls)


def test_partial_promotion_retries_only_missing_tags(registry):
    images, tags, calls, denied = registry
    expected = [f'ghcr.io/org/{name}:{VERSION}' for name in SERVICES]
    denied[0] = expected[2]
    with pytest.raises(subprocess.CalledProcessError):
        release.promote(VERSION, images)
    assert calls[:4] == [('pull', ref) for ref in images]
    assert list(tags) == expected[:2]
    calls.clear()
    denied[0] = None
    release.promote(VERSION, images)
    assert [name for action, name in calls if action == 'tag'] == expected[2:]
    assert list(tags) == expected
    assert calls[-4:] == [('pull', tag) for tag in expected]
    calls.clear()
    release.promote(VERSION, images)
    assert not any(action == 'tag' for action, _ in calls)
