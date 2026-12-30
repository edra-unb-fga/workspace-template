"""Skip Docker only for pull requests with a known, nonempty docs-only diff."""

import argparse
import os
import re
import subprocess


def docs_only(path):
    if path == 'docs/dependencies.md' or path.startswith(('.github/workflows/', '.github/actions/', 'src/')):
        return False
    return (
        path.startswith(('docs/', '.github/ISSUE_TEMPLATE/', '.vscode/'))
        or path.endswith('.md')
        or path in {'LICENSE', '.git-blame-ignore-revs', 'zensical.toml'}
    )


def decision(event, base, head):
    if event != 'pull_request':
        return True, 'not a pull request'
    if not all(re.fullmatch('[0-9a-f]{40}', sha) for sha in (base, head)):
        return True, 'missing or invalid pull request SHA'
    try:
        diff = subprocess.check_output(['git', 'diff', '--name-only', '-z', '--no-renames', f'{base}...{head}'])
    except (OSError, subprocess.CalledProcessError):
        return True, 'git diff failed'
    if not diff:
        return True, 'empty diff'
    # With rename detection disabled, moving code into docs also reports the deleted code path.
    if not all(docs_only(os.fsdecode(path)) for path in diff.removesuffix(b'\0').split(b'\0')):
        return True, 'change outside the docs-only allowlist'
    return False, 'docs-only pull request'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--event', default='')
    parser.add_argument('--base', default='')
    parser.add_argument('--head', default='')
    args = parser.parse_args()
    run_docker, reason = decision(args.event, args.base, args.head)
    print(f'run_docker={str(run_docker).lower()}')
    print(f'reason={reason}')


if __name__ == '__main__':
    main()
