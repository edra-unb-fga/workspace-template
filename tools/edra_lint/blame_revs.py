"""Check ignored revision syntax, optionally against a full checkout."""

import argparse
import re
import subprocess
from pathlib import Path


def inherited_from_template(path, revision):
    # A template starts a new Git history. Revisions already in the initial
    # tree predate that history and cannot be checked against its parents.
    roots = subprocess.check_output(['git', 'rev-list', '--max-parents=0', 'HEAD'], text=True)
    for root in roots.splitlines():
        original = subprocess.run(['git', 'show', f'{root}:{path}'], capture_output=True, text=True, check=False)
        if original.returncode == 0 and revision in original.stdout.splitlines():
            return True
    return False


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check-ancestry', action='store_true')
    parser.add_argument('file', type=Path)
    args = parser.parse_args(argv)
    if args.check_ancestry:
        shallow = subprocess.check_output(['git', 'rev-parse', '--is-shallow-repository'], text=True)
        if shallow.strip() == 'true':
            # The oldest commit here would pass as the start of a repository made from the template.
            parser.error('cannot check ancestry in a shallow clone; run "git fetch --unshallow" first')
    for number, line in enumerate(args.file.read_text(encoding='utf-8').splitlines(), 1):
        if not line.strip() or line.startswith('#'):
            continue
        if not re.fullmatch('[0-9a-f]{40}', line):
            parser.error(f'{args.file}:{number}: expected a full lowercase commit SHA')
        if args.check_ancestry:
            result = subprocess.run(
                ['git', 'merge-base', '--is-ancestor', line, 'HEAD'], capture_output=True, check=False
            )
            if result.returncode == 128 and inherited_from_template(args.file, line):
                continue
            if result.returncode:
                parser.error(f'{args.file}:{number}: {line} is not a known ancestor of HEAD')


if __name__ == '__main__':
    main()
