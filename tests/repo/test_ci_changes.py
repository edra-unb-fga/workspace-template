"""Exercise the Docker decision with real Git diffs, including renames."""

import subprocess
import sys
from pathlib import Path

import pytest

import ci_changes

pytestmark = pytest.mark.repo
SCRIPT = Path(ci_changes.__file__).resolve()


def classify(base, head, event='pull_request'):
    output = subprocess.check_output(
        [sys.executable, SCRIPT, '--event', event, '--base', base, '--head', head], text=True
    )
    flag, reason = output.splitlines()
    assert reason.startswith('reason=') and reason.removeprefix('reason=')
    assert flag in ('run_docker=true', 'run_docker=false')
    return flag == 'run_docker=true'


def commit(git, *paths):
    for name in paths:
        path = Path(name)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text('content')
    git('add', '-A')
    git('commit', '-qm', 'change')
    return git('rev-parse', 'HEAD')


def test_docs_only_allowlist_and_non_pr_events(git_repo):
    base = git_repo('rev-parse', 'HEAD')
    head = commit(
        git_repo,
        'docs/figures/image.png',
        'README.md',
        'tools/notes\nnew.md',
        '.github/ISSUE_TEMPLATE/bug.yaml',
        '.github/pull_request_template.md',
        '.github/WORKFLOW.md',
        '.vscode/settings.json',
        '.git-blame-ignore-revs',
        'zensical.toml',
    )
    assert not classify(base, head)
    for event in ('push', 'workflow_dispatch', 'unknown'):
        assert classify(base, head, event)


@pytest.mark.parametrize(
    'path',
    [
        'docs/dependencies.md',
        'src/sample/README.md',
        '.github/workflows/README.md',
        '.github/actions/a/action.yaml',
        'tools/demo',
        'LICENSE',  # The images contain it.
    ],
)
def test_protected_paths_force_docker_even_with_docs(git_repo, path):
    base = git_repo('rev-parse', 'HEAD')
    head = commit(git_repo, 'docs/readme.md', path)
    assert classify(base, head)


def test_code_moved_into_docs_still_runs_docker(git_repo):
    base = commit(git_repo, 'code.py')
    Path('code.py').rename('notes.md')
    head = commit(git_repo)
    assert git_repo('diff', '--name-only', '--find-renames', f'{base}...{head}') == 'notes.md'
    assert classify(base, head)


def test_missing_shas_empty_diff_and_git_errors_run_docker(git_repo):
    base = git_repo('rev-parse', 'HEAD')
    for left, right in [('', base), (base, ''), (base, base), (base, 'a' * 40)]:
        assert classify(left, right)
    assert ci_changes.decision('pull_request', '--stat', base)[0]
