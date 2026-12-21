"""The same safe loader handles repository files and runtime inputs."""

import tomllib
from pathlib import Path

import pytest
from yaml.constructor import ConstructorError

import yamlio

pytestmark = pytest.mark.repo


def test_loader_ban_includes_test_code_and_all_loaders():
    config = tomllib.loads((Path(__file__).resolve().parents[1] / 'pyproject.toml').read_text())
    lint = config['tool']['ruff']['lint']
    assert 'TID' in lint['select']
    assert [path for path, ignores in lint['per-file-ignores'].items() if 'TID251' in ignores] == ['tools/yamlio.py']
    banned = lint['flake8-tidy-imports']['banned-api']
    assert 'os.system' in banned
    for prefix in ('', 'safe_', 'full_', 'unsafe_'):
        assert f'yaml.{prefix}load' in banned
        assert f'yaml.{prefix}load_all' in banned


@pytest.mark.parametrize(
    'text',
    [
        'x: 1\nx: 2',
        'a: {x: 1, x: 2}',
        'items: [{x: 1, x: 2}]',
        'a: {<<: {x: 1, x: 2}}',
        'a: {<<: [{ok: 1}, {nested: {x: 1, x: 2}}]}',
        'a: {<<: {x: 1}, <<: {y: 2}}',
        'a: &base {x: 1, x: 2}\nb: {<<: *base}',
        'a: {<<: {x: 1}, x: 2, x: 3}',
    ],
)
def test_duplicate_keys_rejected_before_merging(text):
    with pytest.raises(ConstructorError, match='duplicate key') as error:
        yamlio.load_unique(text)
    assert error.value.problem_mark is not None


@pytest.mark.parametrize('key', ['[one, two]', '{a: 1}'])
def test_unhashable_key_has_yaml_location(key):
    with pytest.raises(ConstructorError, match='unhashable key') as error:
        yamlio.load_unique(f'{key}: value')
    assert error.value.problem_mark.line == 0


def test_merge_precedence_overrides_and_quoted_keys():
    data = yamlio.load_unique("""
base: &base {x: 1, y: 2}
item: {<<: [*base, {x: 3}], y: 4, '<<': literal}
typed: {1: integer, '1': string}
""")
    assert data['item'] == {'x': 1, 'y': 4, '<<': 'literal'}
    assert data['typed'] == {1: 'integer', '1': 'string'}


def test_each_document_is_checked_and_unsafe_tags_stay_disabled():
    with pytest.raises(ConstructorError, match='duplicate key'):
        list(yamlio.load_unique_all('x: 1\n---\nx: 2\nx: 3'))
    with pytest.raises(ConstructorError, match='could not determine a constructor'):
        yamlio.load_unique('!!python/object:builtins.object {}')
