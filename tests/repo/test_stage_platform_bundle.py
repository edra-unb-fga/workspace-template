"""Unit tests for staging the minimal /platform bundle."""

import json
import os
import re
import stat
import subprocess
import sys
from pathlib import Path

import pytest

import edra_pytest
import platform_meta
import stage_platform_bundle as stager

pytestmark = pytest.mark.repo
ROOT = edra_pytest.repo_root()

COMMIT = 'a1' * 20
DIGEST = 'sha256:' + 'd' * 64


def _valid_manifest() -> dict:
    def image(service: str, *platforms: str) -> dict:
        return {
            'ref': f'ghcr.io/acme/{service}@{DIGEST}',
            'platforms': dict.fromkeys(platforms, DIGEST),
        }

    return {
        'schema': 1,
        'version': 'v1.0.0',
        'release_id': f'v1.0.0+{COMMIT}',
        'source': {'repo': 'acme/project', 'commit': COMMIT},
        'images': {
            'core': image('core', 'linux/amd64', 'linux/arm64'),
            'sim': image('sim', 'linux/amd64'),
            'tools': image('tools', 'linux/amd64', 'linux/arm64'),
        },
        'contract': {
            'ros_distro': 'lyrical',
            'python': '3.14',
            'scenario_schema': [2, 3],
        },
        'px4_binary_sha256': 'e' * 64,
        'abi_packages': {
            'core': dict.fromkeys(platform_meta.CORE_ABI_APT_PACKAGES, '1.0'),
            'sim': dict.fromkeys(platform_meta.SIM_ABI_APT_PACKAGES, '1.0'),
        },
        'launcher': {'dir': 'launcher', 'entry': 'tools/demo'},
    }


def _write_manifest(path: Path, data: dict | None = None) -> Path:
    path.write_text(json.dumps(_valid_manifest() if data is None else data, indent=2), encoding='utf-8')
    return path


def _make_synthetic_repo(repo: Path) -> Path:
    tools = repo / 'tools'
    tools.mkdir(parents=True)
    for name in stager.LAUNCHER_TOOL_FILES:
        file_path = tools / name
        file_path.write_text(f'# {name}\n', encoding='utf-8')
        if name == 'demo':
            file_path.chmod(0o755)
    shim = tools / 'edra'
    shim.write_text('#!/usr/bin/env bash\n', encoding='utf-8')
    shim.chmod(0o755)
    for compose in ('compose.yaml', 'compose.build.yaml', 'compose.platform-dev.yaml', 'compose.models.yaml'):
        (repo / compose).write_text('services: {}\n', encoding='utf-8')
    (repo / 'README.md').write_text('# Repo\n', encoding='utf-8')
    (repo / 'docs').mkdir()
    (repo / 'docs/published.md').write_text('# Published images\n')
    (repo / 'LICENSE').write_text('license')
    for folder in ('.github', 'scenarios', 'src', 'tests', 'vehicles'):
        (repo / 'example_workspace' / folder).mkdir(parents=True)
    for name in ('.gitignore', 'AGENTS.md', 'README.md', 'LICENSE'):
        (repo / 'example_workspace' / name).write_text(name)
    (repo / 'docs/guide.md').write_text('# Guide\n', encoding='utf-8')
    (repo / 'docs/image.png').write_bytes(b'png')
    for excluded_dir in ('.git', '.runtime', 'artifacts', 'models'):
        (repo / excluded_dir).mkdir()
        (repo / excluded_dir / 'ignored.txt').write_text('no', encoding='utf-8')
    return repo


def test_stage_real_checkout_matches_contract(tmp_path):
    manifest_path = _write_manifest(tmp_path / 'platform.json')
    out_dir = tmp_path / 'staged'
    platform_dir = stager.stage_platform_bundle(ROOT, manifest_path, out_dir, source_date_epoch=1700000000)
    assert platform_dir == out_dir / 'platform'

    loaded = json.loads((platform_dir / 'platform.json').read_text(encoding='utf-8'))
    assert platform_meta.validate_platform_json(loaded) == _valid_manifest()

    launcher = platform_dir / 'launcher'
    launcher_tools = launcher / 'tools'
    assert {p.name for p in launcher_tools.iterdir()} == set(stager.LAUNCHER_TOOL_FILES)
    assert not (launcher_tools / 'measure.sh').exists()
    expected_top = set(platform_meta.select_shipped_compose_files(ROOT)) | {'tools', 'edra'}
    assert {p.name for p in launcher.iterdir()} == expected_top
    assert (launcher_tools / 'demo').stat().st_mode & stat.S_IXUSR

    assert (launcher / 'edra').stat().st_mode & stat.S_IXUSR
    assert (platform_dir / 'LICENSE').read_bytes() == (ROOT / 'LICENSE').read_bytes()
    example = platform_dir / 'example_workspace'
    for rel in (
        'LICENSE',
        'AGENTS.md',
        '.github/workflows/checks.yaml',
        'scenarios/pad_visit.yaml',
        'src/pad_sim/gz/models/x500_survey/model.sdf',
        'tests/test_front_camera.py',
    ):
        assert (example / rel).read_bytes() == (ROOT / 'example_workspace' / rel).read_bytes()
    docs = platform_dir / 'docs'
    for guide in (platform_dir / 'README.md', docs / 'README.md'):
        text = guide.read_text()
        assert 'tools/demo build' not in text
        assert 'docker pull' in text and 'docker cp' in text and 'up pad_visit --check' in text
    # Every relative link leads to a file in the bundle. The rest goes to GitHub at the release.
    for page in platform_dir.rglob('*.md'):
        for match in stager.CODE_OR_LINK.finditer(page.read_text()):
            target = (match['target'] or '').partition('#')[0]
            if target and ':' not in target:
                assert (page.parent / target).exists(), f'{page.relative_to(platform_dir)}: {target}'
    web = 'https://github.com/acme/project/blob/v1.0.0/'
    assert f'({web}scenarios/arenas/hidden_pad.yaml)' in (docs / 'scenarios.md').read_text()
    assert f'({web}docs/images/down-camera-at-1m.png?raw=true)' in (docs / 'camera.md').read_text()
    staged_docs = {p.relative_to(docs).as_posix() for p in docs.rglob('*') if p.is_file()}
    expected_docs = {'README.md'} | {p.relative_to(ROOT / 'docs').as_posix() for p in (ROOT / 'docs').rglob('*.md')}
    assert staged_docs == expected_docs

    for entry in out_dir.rglob('*'):
        assert not entry.is_symlink()
        if not entry.is_relative_to(example / 'src/pad_sim/gz/models'):
            assert not stager.FORBIDDEN_OUTPUT_NAMES.intersection(entry.relative_to(out_dir).parts)
        assert int(entry.stat().st_mtime) == 1700000000

    # Smoke-test extracted bundle directly (no checkout path on PYTHONPATH) after mtime/content audit.
    for option in ('help', '-h', '--help'):
        help_out = subprocess.check_output([launcher / 'edra', option], text=True, cwd=tmp_path)
        assert 'dev-build' in help_out and 'land' in help_out and 'up' in help_out
        assert not any(word in help_out for word in ('tools/demo', 'measure', '-m repo', '--platform-dev'))


def test_links_to_the_rest_of_the_repository_go_to_github(tmp_path):
    (tmp_path / 'repo/docs').mkdir(parents=True)
    (tmp_path / 'repo/other.md').touch()
    page = tmp_path / 'platform/docs/page.md'
    page.parent.mkdir(parents=True)
    page.write_text(
        '[a](../other.md#x) [b](<../other.md>)\n[c]: ../other.md\n`[d](../other.md)`\n'
        '~~~\n[e](../other.md)\n~~~\n```\n[f](../other.md)\n~~~\n[g](../other.md)\n```\n'
    )
    stager._point_links_at_github(tmp_path / 'repo', tmp_path / 'platform', _valid_manifest())
    web = 'https://github.com/acme/project/blob/v1.0.0/other.md'
    assert page.read_text() == (
        f'[a]({web}#x) [b](<{web}>)\n[c]: {web}\n`[d](../other.md)`\n'
        '~~~\n[e](../other.md)\n~~~\n```\n[f](../other.md)\n~~~\n[g](../other.md)\n```\n'
    )


def test_stage_synthetic_checkout_excludes_upstream_only_files(tmp_path):
    repo = _make_synthetic_repo(tmp_path / 'repo')
    manifest_path = _write_manifest(tmp_path / 'platform.json')
    out_dir = tmp_path / 'out'
    subprocess.run(
        [
            sys.executable,
            '-S',
            str(ROOT / 'tools/stage_platform_bundle.py'),
            '--repo-root',
            str(repo),
            '--platform-json',
            str(manifest_path),
            '--output',
            str(out_dir),
        ],
        check=True,
        env=os.environ | {'SOURCE_DATE_EPOCH': '1712345678'},
    )
    launcher_names = {p.name for p in (out_dir / 'platform/launcher').iterdir()}
    assert launcher_names == {'tools', 'edra', 'compose.yaml', 'compose.models.yaml'}
    assert {p.name for p in (out_dir / 'platform/launcher/tools').iterdir()} == set(stager.LAUNCHER_TOOL_FILES)
    assert 'compose.build.yaml' not in launcher_names
    assert 'compose.platform-dev.yaml' not in launcher_names

    doc_names = {
        p.relative_to(out_dir / 'platform/docs').as_posix()
        for p in (out_dir / 'platform/docs').rglob('*')
        if p.is_file()
    }
    assert doc_names == {'README.md', 'guide.md', 'published.md'}
    assert int((out_dir / 'platform/platform.json').stat().st_mtime) == 1712345678


def test_stage_platform_bundle_fails_closed(tmp_path):
    repo = _make_synthetic_repo(tmp_path / 'repo')
    manifest_path = _write_manifest(tmp_path / 'platform.json')

    # Invalid platform.json.
    bad_manifest = _write_manifest(tmp_path / 'bad.json', {'schema': 2})
    with pytest.raises(ValueError, match='schema'):
        stager.stage_platform_bundle(repo, bad_manifest, tmp_path / 'out-bad-manifest')

    # Non-empty output directory.
    non_empty = tmp_path / 'non-empty'
    non_empty.mkdir()
    (non_empty / 'stale').write_text('x', encoding='utf-8')
    with pytest.raises(ValueError, match='must be empty'):
        stager.stage_platform_bundle(repo, manifest_path, non_empty)

    # Unknown compose file.
    (repo / 'compose.rogue.yaml').write_text('services: {}\n', encoding='utf-8')
    with pytest.raises(ValueError, match=r'compose\.rogue\.yaml'):
        stager.stage_platform_bundle(repo, manifest_path, tmp_path / 'out-rogue')
    (repo / 'compose.rogue.yaml').unlink()

    # Symlinked doc file.
    (repo / 'docs/link.md').symlink_to(repo / 'README.md')
    with pytest.raises(ValueError, match='symlink'):
        stager.stage_platform_bundle(repo, manifest_path, tmp_path / 'out-symdoc')
    (repo / 'docs/link.md').unlink()

    (repo / 'example_workspace/src/link').symlink_to(repo / 'README.md')
    with pytest.raises(ValueError, match='symlink'):
        stager.stage_platform_bundle(repo, manifest_path, tmp_path / 'out-symexample')
    (repo / 'example_workspace/src/link').unlink()

    # Missing required tool.
    (repo / 'tools/edra_pytest.py').unlink()
    with pytest.raises(ValueError, match=r'edra_pytest\.py'):
        stager.stage_platform_bundle(repo, manifest_path, tmp_path / 'out-missing')

    # Symlinked tools/ parent directory must be rejected even if leaf files are regular.
    external_tools = tmp_path / 'external-tools'
    external_tools.mkdir()
    for name in stager.LAUNCHER_TOOL_FILES:
        (external_tools / name).write_text(f'# {name}\n', encoding='utf-8')
    sym_repo = _make_synthetic_repo(tmp_path / 'sym-repo')
    for child in (sym_repo / 'tools').iterdir():
        child.unlink()
    (sym_repo / 'tools').rmdir()
    (sym_repo / 'tools').symlink_to(external_tools)
    with pytest.raises(ValueError, match='symlink'):
        stager.stage_platform_bundle(sym_repo, manifest_path, tmp_path / 'out-symtools')


def test_the_guide_stops_instead_of_mixing_two_versions(tmp_path):
    blocks = re.findall(r'```bash\n(.*?)```', (ROOT / 'docs/published.md').read_text(), re.DOTALL)
    docker = tmp_path / 'docker'
    docker.write_text('#!/bin/sh\necho "$*" >> calls\n')
    docker.chmod(0o755)
    env = os.environ | {'PATH': f'{tmp_path}:{os.environ["PATH"]}'}

    def paste(block, folder):
        return subprocess.run(['bash', '-c', block], cwd=folder, env=env, capture_output=True, text=True)

    old = tmp_path / 'platform'
    old.mkdir()
    result = paste(blocks[0], tmp_path)
    assert result.returncode != 0 and 'exists already' in result.stderr
    assert not (tmp_path / 'calls').exists() and not list(old.iterdir())

    (old / 'example_workspace').mkdir()
    (old / '.image-ref').write_text('new')
    workspace = tmp_path / 'pad-workspace'
    workspace.mkdir()
    result = paste(blocks[1], tmp_path)
    assert result.returncode != 0 and 'exists already' in result.stderr
    assert not list(workspace.iterdir())
    workspace.rmdir()
    result = paste(blocks[1] + 'pwd', tmp_path)
    assert result.stdout.strip() == str(workspace) and (workspace / '.edra-platform').read_text() == 'new'


def test_the_guide_removes_its_container_when_the_copy_fails(tmp_path):
    block = re.search(r'```bash\n(.*?)```', (ROOT / 'docs/published.md').read_text(), re.DOTALL).group(1)
    docker = tmp_path / 'docker'
    docker.write_text(
        '#!/bin/sh\necho "$*" >> calls\n'
        'case "$1" in pull) echo "Digest: sha256:1";; create) echo box;; cp) exit 7;; esac\n'
    )
    docker.chmod(0o755)
    env = os.environ | {'PATH': f'{tmp_path}:{os.environ["PATH"]}'}
    result = subprocess.run(['bash', '-c', block], cwd=tmp_path, env=env, capture_output=True, text=True)
    assert result.returncode == 7
    assert (tmp_path / 'calls').read_text().splitlines()[-1] == 'rm box'
