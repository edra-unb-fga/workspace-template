#!/usr/bin/env python3
"""Stage the minimal ROS-free /platform bundle for the platform scratch image."""

from __future__ import annotations

import argparse
import json
import os
import re
import shutil
import sys
from pathlib import Path
from urllib.parse import unquote

import platform_meta

LAUNCHER_TOOL_FILES = (
    'demo',
    'edra_pytest.py',
    'packages.py',
    'platform_meta.py',
    'yamlio.py',
    'workspace_images.py',
    'image_fingerprint.py',
)
FORBIDDEN_OUTPUT_NAMES = (
    frozenset({'compose.build.yaml', 'compose.platform-dev.yaml', '.git', '.runtime', 'artifacts', 'models'})
    | platform_meta.UPSTREAM_ONLY_COMPOSE_FILES
)


# Code blocks and spans are matched first, so that nothing in them counts as a link.
CODE_OR_LINK = re.compile(
    r'(?P<code>^[ \t]*(?P<fence>```|~~~).*?^[ \t]*(?P=fence)|`[^`\n]*`)'
    r'|(?P<open>\]\([ \t]*<?|^ {0,3}\[[^\]\n]+\]:[ \t]*<?)(?P<target>[^\s()<>]+)',
    re.M | re.S,
)


def _ensure_contained_regular_file(repo: Path, rel: Path) -> Path:
    if rel.is_absolute() or '..' in rel.parts:
        raise ValueError(f'Refusing non-relative path: {rel}')
    current = repo
    for part in rel.parts:
        current = current / part
        if current.is_symlink():
            raise ValueError(f'Refusing to stage symlink: {current}')
    resolved = current.resolve()
    if not resolved.is_relative_to(repo):
        raise ValueError(f'Path escapes repository root: {current}')
    if not current.is_file():
        raise ValueError(f'Missing required regular file: {current}')
    return current


def _copy_regular_file(repo: Path, rel: Path, dst: Path) -> None:
    src = _ensure_contained_regular_file(repo, rel)
    dst.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(src, dst)


def _stage_docs(repo_root: Path, docs_dir: Path) -> None:
    docs_dir.mkdir(parents=True, exist_ok=True)
    _copy_regular_file(repo_root, Path('docs/published.md'), docs_dir / 'README.md')
    source_docs = repo_root / 'docs'
    if source_docs.is_symlink():
        raise ValueError(f'Refusing to stage symlinked docs directory: {source_docs}')
    if not source_docs.is_dir():
        raise ValueError(f'Missing docs directory: {source_docs}')
    for current, dirs, files in os.walk(source_docs, followlinks=False):
        current_path = Path(current)
        pruned: list[str] = []
        for dirname in sorted(dirs):
            child = current_path / dirname
            if child.is_symlink():
                raise ValueError(f'Refusing to traverse symlinked docs subdirectory: {child}')
            pruned.append(dirname)
        dirs[:] = pruned
        for filename in sorted(files):
            if not filename.endswith('.md'):
                continue
            src = current_path / filename
            rel_file = src.relative_to(source_docs)
            if rel_file == Path('README.md'):
                raise ValueError('docs/README.md conflicts with the published guide in staged docs/')
            _copy_regular_file(repo_root, Path('docs') / rel_file, docs_dir / rel_file)


def _stage_example(repo: Path, platform_dir: Path) -> None:
    example = Path('example_workspace')
    for name in ('.gitignore', 'AGENTS.md', 'LICENSE', 'README.md'):
        _copy_regular_file(repo, example / name, platform_dir / example / name)
    for name in ('.github', 'scenarios', 'src', 'tests', 'vehicles'):
        source = repo / example / name
        if not source.is_dir() or source.is_symlink():
            raise ValueError(f'Missing or symlinked example directory: {source}')
        for path in source.rglob('*'):
            if path.is_symlink():
                raise ValueError(f'Refusing to stage symlink: {path}')
            if path.is_dir() or '__pycache__' in path.parts or path.suffix == '.pyc':
                continue
            rel = path.relative_to(repo)
            _copy_regular_file(repo, rel, platform_dir / rel)


def _point_links_at_github(repo: Path, platform_dir: Path, manifest: dict) -> None:
    """The bundle has only part of the repository. A link to the rest goes to GitHub at this release."""
    web = f'https://github.com/{manifest["source"]["repo"]}/blob/{manifest["version"]}/'
    for page in platform_dir.rglob('*.md'):
        rel = page.relative_to(platform_dir)
        # The two copies of the guide are the only files that move.
        source = Path('docs/published.md') if rel.as_posix() in ('README.md', 'docs/README.md') else rel

        def fix(match, page=page, source=source):
            target = match['target']
            if match['code'] or re.match(r'[a-z][a-z0-9+.-]*:|[#/]', target, re.I):
                return match[0]
            name, mark, anchor = target.partition('#')
            wanted = Path(os.path.normpath(source.parent / unquote(name)))
            there = Path(os.path.normpath(page.parent / unquote(name)))
            # platform/README.md is not the repository's README.md, although a link would find it.
            if there.exists() and there.is_relative_to(platform_dir) and there != platform_dir / 'README.md':
                return match[0]
            if not (repo / wanted).exists():
                raise ValueError(f'{source}: broken link {target}')
            picture = '?raw=true' if wanted.suffix == '.png' else ''
            return f'{match["open"]}{web}{wanted.as_posix()}{picture}{mark}{anchor}'

        page.write_text(CODE_OR_LINK.sub(fix, page.read_text(encoding='utf-8')), encoding='utf-8')


def _audit_staged_output(output_dir: Path) -> None:
    platform_dir = output_dir / 'platform'
    for entry in sorted(output_dir.rglob('*'), key=lambda p: p.as_posix()):
        rel = entry.relative_to(output_dir)
        if entry.is_symlink():
            raise ValueError(f'Staged bundle must not contain symlinks: {rel.as_posix()}')
        bad_parts = FORBIDDEN_OUTPUT_NAMES.intersection(rel.parts)
        # The example ships a Gazebo vehicle description. Trained models stay outside the bundle.
        if rel.is_relative_to('platform/example_workspace/src/pad_sim/gz/models'):
            bad_parts = bad_parts - {'models'}
        if bad_parts:
            raise ValueError(f'Forbidden upstream-only path in staged bundle: {rel.as_posix()}')
    manifest = json.loads((platform_dir / 'platform.json').read_text(encoding='utf-8'))
    platform_meta.validate_platform_json(manifest)
    entry_path = platform_dir / manifest['launcher']['dir'] / manifest['launcher']['entry']
    if not entry_path.is_file():
        raise ValueError(f'Missing launcher entry in staged bundle: {entry_path.relative_to(output_dir).as_posix()}')


def _clamp_mtimes(root: Path, epoch: int) -> None:
    for current, dirs, files in os.walk(root, topdown=False):
        base = Path(current)
        for name in files:
            os.utime(base / name, (epoch, epoch))
        for name in dirs:
            os.utime(base / name, (epoch, epoch))
    os.utime(root, (epoch, epoch))


def stage_platform_bundle(
    repo_root: Path | str,
    platform_json_path: Path | str,
    output_dir: Path | str,
    *,
    source_date_epoch: int | None = None,
) -> Path:
    repo = Path(repo_root).resolve()
    if not repo.is_dir():
        raise ValueError(f'Repository root is not a directory: {repo}')

    manifest_path = Path(platform_json_path)
    if manifest_path.is_symlink():
        raise ValueError(f'platform.json input must not be a symlink: {manifest_path}')
    if not manifest_path.is_file():
        raise ValueError(f'Missing platform.json input: {manifest_path}')
    manifest = platform_meta.validate_platform_json(json.loads(manifest_path.read_text(encoding='utf-8')))

    out = Path(output_dir)
    if out.is_symlink():
        raise ValueError(f'Output directory must not be a symlink: {out}')
    if out.exists():
        if not out.is_dir():
            raise ValueError(f'Output path must be a directory: {out}')
        if any(out.iterdir()):
            raise ValueError(f'Output directory must be empty: {out}')
    else:
        out.mkdir(parents=True)

    platform_dir = out / 'platform'
    launcher_dir = platform_dir / 'launcher'
    docs_dir = platform_dir / 'docs'
    launcher_dir.mkdir(parents=True, exist_ok=True)

    (platform_dir / 'platform.json').write_text(
        json.dumps(manifest, sort_keys=True, indent=2) + '\n',
        encoding='utf-8',
    )

    tools_dir = repo / 'tools'
    if tools_dir.is_symlink():
        raise ValueError(f'Refusing to stage symlinked tools directory: {tools_dir}')
    launcher_tools_dir = launcher_dir / 'tools'
    for tool_name in LAUNCHER_TOOL_FILES:
        _copy_regular_file(repo, Path('tools') / tool_name, launcher_tools_dir / tool_name)

    _copy_regular_file(repo, Path('tools/edra'), launcher_dir / 'edra')
    _copy_regular_file(repo, Path('LICENSE'), platform_dir / 'LICENSE')
    _copy_regular_file(repo, Path('docs/published.md'), platform_dir / 'README.md')
    _stage_example(repo, platform_dir)

    for compose_name in platform_meta.select_shipped_compose_files(repo):
        _copy_regular_file(repo, Path(compose_name), launcher_dir / compose_name)

    _stage_docs(repo, docs_dir)
    _point_links_at_github(repo, platform_dir, manifest)
    _audit_staged_output(out)

    if source_date_epoch is not None:
        if type(source_date_epoch) is not int or source_date_epoch < 0:
            raise ValueError(f'source_date_epoch must be a non-negative integer, got {source_date_epoch!r}')
        _clamp_mtimes(out, source_date_epoch)

    return platform_dir


def _parse_epoch(raw: str | None) -> int | None:
    if raw is None or raw == '':
        return None
    if not raw.isdigit():
        raise ValueError(f'Invalid SOURCE_DATE_EPOCH: {raw!r}')
    return int(raw)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--repo-root', '--root', dest='repo_root', type=Path, default=Path('.'))
    parser.add_argument('--platform-json', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--source-date-epoch', default=None)
    args = parser.parse_args(argv)
    try:
        epoch_raw = (
            args.source_date_epoch if args.source_date_epoch is not None else os.environ.get('SOURCE_DATE_EPOCH')
        )
        stage_platform_bundle(
            args.repo_root,
            args.platform_json,
            args.output,
            source_date_epoch=_parse_epoch(epoch_raw),
        )
    except (OSError, ValueError, json.JSONDecodeError) as exc:
        print(f'stage_platform_bundle error: {exc}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
