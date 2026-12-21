"""Check ignored revision syntax, optionally against a full checkout."""

import argparse
import re
import subprocess
from pathlib import Path


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check-ancestry', action='store_true')
    parser.add_argument('file', type=Path)
    args = parser.parse_args(argv)
    for number, line in enumerate(args.file.read_text(encoding='utf-8').splitlines(), 1):
        if not line.strip() or line.startswith('#'):
            continue
        if not re.fullmatch('[0-9a-f]{40}', line):
            parser.error(f'{args.file}:{number}: expected a full lowercase commit SHA')
        if args.check_ancestry:
            result = subprocess.run(['git', 'merge-base', '--is-ancestor', line, 'HEAD'], check=False)
            if result.returncode:
                parser.error(f'{args.file}:{number}: {line} is not a known ancestor of HEAD')


if __name__ == '__main__':
    main()
