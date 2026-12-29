"""The website build turns links that leave docs/ into GitHub addresses and keeps all others."""

import pytest

import docs_site

pytestmark = pytest.mark.repo


def test_only_links_that_leave_docs_are_rewritten(tmp_path):
    for name in ('docs/a.md', 'docs/sub/b.md', 'src/node.py', 'README.md'):
        path = tmp_path / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text('')
    kept = (
        '[a](../a.md#x) [web](https://example.org/../x) [here](#x) [gone](../../missing.md) '
        '`[code](../../README.md)`\n```\n[fenced](../../README.md)\n```\n'
    )
    text = kept + '[file](../../src/node.py#L1) [folder](../../src)'
    page = tmp_path / 'docs/sub/b.md'
    base = 'https://github.com/owner/name'
    assert docs_site.rewrite(text, page, tmp_path, 'owner/name', 'abc') == (
        kept + f'[file]({base}/blob/abc/src/node.py#L1) [folder]({base}/tree/abc/src)'
    )
