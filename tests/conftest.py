"""New tests must work without simulator assets unless explicitly marked sim."""
import ast
import os
import re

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
        raise pytest.UsageError('Domains 171–180 are reserved for mock ROS tests. Use a separate domain for SITL.')


@pytest.hookimpl(tryfirst=True)
def pytest_ignore_collect(collection_path, config):
    # Marker deselection normally runs after importing every test module. Skip
    # non-matching modules before import so core/sim/repo suites stay decoupled.
    markexpr = (config.getoption('markexpr', default='') or '').strip()
    if not markexpr or not collection_path.match('test_*.py'):
        return None
    tokens = set(re.findall(r'\b(core|sim|repo)\b', markexpr))
    if len(tokens) != 1:
        return None
    suite = next(iter(tokens))
    if re.search(rf'\bnot\s+{suite}\b', markexpr):
        return None
    if suite not in _file_suite_markers(collection_path):
        return True
    return None


@pytest.hookimpl(tryfirst=True)
def pytest_collection_modifyitems(items):
    for item in items:
        if item.get_closest_marker('sim') is None and item.get_closest_marker('repo') is None:
            item.add_marker(pytest.mark.core)
