"""Compare each suite's real collection with the same ROS-free source inventory."""

import ast
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
SUITES = {'repo', 'core', 'sim'}


def _suite_marks(expressions):
    return {
        node.attr
        for expr in expressions
        for node in ast.walk(expr)
        if isinstance(node, ast.Attribute)
        and node.attr in SUITES
        and isinstance(node.value, ast.Attribute)
        and node.value.attr == 'mark'
    }


def _inventory():
    # Count each definition once, independently of pytest's import filtering and parametrization.
    expected = {suite: set() for suite in SUITES}

    def add_tests(body, prefix, marks):
        for node in body:
            if isinstance(node, ast.ClassDef) and node.name.startswith('Test'):
                add_tests(node.body, f'{prefix}::{node.name}', marks | _suite_marks(node.decorator_list))
            elif isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)) and node.name.startswith('test_'):
                suites = marks | _suite_marks(node.decorator_list) or {'core'}
                nodeid = f'{prefix}::{node.name}'
                assert len(suites) == 1, f'{nodeid} belongs to multiple suites: {suites}'
                suite = next(iter(suites))
                assert nodeid not in expected[suite], f'duplicate test name: {nodeid}'
                expected[suite].add(nodeid)

    for path in sorted((ROOT / 'tests').glob('test_*.py')):
        body = ast.parse(path.read_text(encoding='utf-8')).body
        marks = set()
        for stmt in body:
            if isinstance(stmt, ast.Assign):
                targets = stmt.targets
            elif isinstance(stmt, ast.AnnAssign) and stmt.value:
                targets = [stmt.target]
            else:
                continue
            if any(isinstance(target, ast.Name) and target.id == 'pytestmark' for target in targets):
                marks.update(_suite_marks([stmt.value]))
        add_tests(body, path.relative_to(ROOT).as_posix(), marks)
    repo_modules = {nodeid.split('::')[0] for nodeid in expected['repo']}
    assert {'tests/test_ci_changes.py', 'tests/test_ci_gate.py'} <= repo_modules
    assert all(expected.values()), 'Every suite must have tests'
    return expected


def _check_collection(suite):
    # Only import the suite supported by the current host or image.
    out = subprocess.check_output(
        [sys.executable, '-m', 'pytest', '--collect-only', '-q', '-p', 'no:cacheprovider', '-m', suite, 'tests'],
        cwd=ROOT,
        text=True,
    )
    collected = {line.split('[', 1)[0] for line in out.splitlines() if line.startswith('tests/') and '::' in line}
    assert collected == _inventory()[suite]


@pytest.mark.repo
def test_repo_collection_matches_inventory():
    _check_collection('repo')


def test_core_collection_matches_inventory():
    _check_collection('core')


@pytest.mark.sim
def test_sim_collection_matches_inventory():
    _check_collection('sim')


def test_no_duplicate_module_test_names():
    for path in Path(__file__).parent.rglob('test_*.py'):
        if 'fixtures' in path.parts:
            continue
        names = {}
        for node in ast.parse(path.read_text()).body:
            if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)) and node.name.startswith('test_'):
                assert node.name not in names, f'{path}:{node.lineno} shadows {node.name} on line {names[node.name]}'
                names[node.name] = node.lineno
