"""New tests must work without simulator assets unless explicitly marked sim."""

import ast
import os
import subprocess

import pytest

SUITE_MARKERS = {'core', 'sim', 'repo'}


def _marker_names(expr):
    names = set()
    if isinstance(expr, ast.List | ast.Tuple | ast.Set):
        for elt in expr.elts:
            names.update(_marker_names(elt))
        return names
    node = expr.func if isinstance(expr, ast.Call) else expr
    if isinstance(node, ast.Attribute):
        names.add(node.attr)
    elif isinstance(node, ast.Name):
        names.add(node.id)
    return names


def _file_suite_markers(path):
    tree = ast.parse(path.read_text(encoding='utf-8'))
    module_marks = set()
    item_marks = set()
    for stmt in tree.body:
        if isinstance(stmt, ast.Assign):
            if any(isinstance(t, ast.Name) and t.id == 'pytestmark' for t in stmt.targets):
                module_marks.update(_marker_names(stmt.value))
        elif (
            isinstance(stmt, ast.AnnAssign)
            and isinstance(stmt.target, ast.Name)
            and stmt.target.id == 'pytestmark'
            and stmt.value is not None
        ):
            module_marks.update(_marker_names(stmt.value))
    for node in ast.walk(tree):
        if isinstance(node, ast.FunctionDef | ast.AsyncFunctionDef | ast.ClassDef):
            for dec in node.decorator_list:
                item_marks.update(_marker_names(dec))
    module_suites = module_marks & SUITE_MARKERS
    if module_suites:
        return module_suites
    suites = item_marks & SUITE_MARKERS
    suites.add('core')
    return suites


def pytest_sessionstart(session):
    # Tests publish mock telemetry and flight commands on dedicated DDS domains.
    if 171 <= int(os.environ.get('ROS_DOMAIN_ID', '0') or 0) <= 180:
        raise pytest.UsageError('Domains 171-180 are reserved for mock ROS tests. Use a separate domain for SITL.')


def _satisfiable_suites(markexpr):
    expr = markexpr.strip()
    if not expr:
        return None
    try:
        tree = ast.parse(expr, mode='eval')
    except SyntaxError:
        return None

    def _eval(node, env):
        if isinstance(node, ast.Expression):
            return _eval(node.body, env)
        if isinstance(node, ast.BoolOp):
            if isinstance(node.op, ast.And):
                return all(_eval(v, env) for v in node.values)
            if isinstance(node.op, ast.Or):
                return any(_eval(v, env) for v in node.values)
            raise ValueError('unsupported boolean operator')
        if isinstance(node, ast.UnaryOp) and isinstance(node.op, ast.Not):
            return not _eval(node.operand, env)
        if isinstance(node, ast.Name):
            return env.get(node.id, False)
        raise ValueError('unsupported marker syntax')

    suites = ('core', 'sim', 'repo')
    try:
        return {s for s in suites if _eval(tree, {k: (k == s) for k in suites})}
    except ValueError:
        return None


@pytest.hookimpl(tryfirst=True)
def pytest_ignore_collect(collection_path, config):
    # Marker deselection normally runs after importing every test module. Skip
    # non-matching modules before import so core/sim/repo suites stay decoupled.
    markexpr = (config.getoption('markexpr', default='') or '').strip()
    if not markexpr or not collection_path.match('test_*.py'):
        return None
    suites = _satisfiable_suites(markexpr)
    if not suites or len(suites) != 1:
        return None
    suite = next(iter(suites))
    if suite not in _file_suite_markers(collection_path):
        return True
    return None


@pytest.hookimpl(tryfirst=True)
def pytest_collection_modifyitems(items):
    for item in items:
        if item.get_closest_marker('sim') is None and item.get_closest_marker('repo') is None:
            item.add_marker(pytest.mark.core)


@pytest.fixture
def git_repo(tmp_path, monkeypatch):
    """Build real histories without relying on the working checkout or a configured identity."""
    monkeypatch.chdir(tmp_path)

    def git(*args):
        return subprocess.check_output(
            ['git', '-c', 'user.name=Test', '-c', 'user.email=test@example.org', '-c', 'commit.gpgSign=false', *args],
            text=True,
        ).strip()

    git('init', '-q')
    git('commit', '--allow-empty', '-qm', 'initial')
    return git
