#!/usr/bin/env python3
"""Build the documentation website into build/site, or serve it: tools/docs_site.py [serve]

Links that leave docs/ are relative in Git. In the copy that is built they point to GitHub at the built commit.
"""

import os
import re
import shutil
import subprocess
import sys
from pathlib import Path
from urllib.parse import unquote, urlsplit

ROOT = Path(__file__).resolve().parents[1]
# Code is matched first and kept, so that only real links are rewritten.
CODE_OR_LINK = re.compile(r'(^ *(```|~~~).*?^ *\2|`[^`\n]*`)|(\]\()([^()\s]+)(?=\))', re.M | re.S)


def has_heading(page, anchor):
    headings = re.findall(r'^#+ +(.+?) *$', page.read_text(encoding='utf-8'), re.M)
    return anchor in {re.sub(r'[^\w\- ]', '', heading.lower()).replace(' ', '-') for heading in headings}


def rewrite(text, page, root, repository, ref):
    """Return `text` of `page` with each link to a file outside docs/ turned into its address on GitHub at `ref`."""

    def replace(match):
        if match[1]:
            return match[1]
        link = urlsplit(match[4])
        target = Path(os.path.normpath(page.parent / unquote(link.path)))
        # A missing file stays as it is, so that the strict build reports it.
        if link.scheme or link.netloc or not link.path or target.is_relative_to(root / 'docs') or not target.exists():
            return match[0]
        # So does a missing heading: the build cannot look into pages on GitHub.
        if link.fragment and target.suffix == '.md' and not has_heading(target, link.fragment):
            return match[0]
        kind = 'tree' if target.is_dir() else 'blob'
        fragment = f'#{link.fragment}' if link.fragment else ''
        return f'{match[3]}https://github.com/{repository}/{kind}/{ref}/{target.relative_to(root).as_posix()}{fragment}'

    return CODE_OR_LINK.sub(replace, text)


def main(args):
    copy, venv = ROOT / 'build/site-docs', ROOT / 'build/site-venv'
    zensical = venv / 'bin/zensical'
    if not zensical.exists():
        subprocess.run([sys.executable, '-m', 'venv', '--without-pip', venv], check=True)
        install = ['install', '--require-hashes', '-r', ROOT / 'tools/docs-site-requirements.txt']
        subprocess.run([sys.executable, '-m', 'pip', '--python', venv, *install], check=True)
    ref = subprocess.check_output(['git', '-C', ROOT, 'rev-parse', 'HEAD'], text=True).strip()
    repository = os.environ.get('GITHUB_REPOSITORY', 'edra-unb-fga/workspace-template')
    shutil.rmtree(copy, ignore_errors=True)
    shutil.copytree(ROOT / 'docs', copy)
    for page in (ROOT / 'docs').rglob('*.md'):
        text = rewrite(page.read_text(encoding='utf-8'), page, ROOT, repository, ref)
        (copy / page.relative_to(ROOT / 'docs')).write_text(text, encoding='utf-8')
    command = ['serve'] if args == ['serve'] else ['build', '--clean', '--strict']
    return subprocess.run([zensical, *command], cwd=ROOT, check=False).returncode


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
