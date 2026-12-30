"""Shared EDRA pytest plugin, suite filtering, ownership marks, and repo root helper."""

import ast
import inspect
import itertools
import os
import subprocess
import sys
from pathlib import Path

if __name__ != '__main__':
    import pytest

SUITE_MARKERS = {'core', 'sim', 'repo'}
OWNERSHIP_MARKERS = {'platform', 'reference'}
MISSION_FILES = {'tests/platform/test_mission_flight.py', 'tests/platform/test_flight_core_random.py'}


def pytest_addoption(parser):
    parser.addoption('--edra-platform-root', help='Restrict collection to this platform test directory')
    parser.addoption('--core-group', choices=('missions', 'other'), help='Run one part of the complete core suite')


def repo_root(start: str | os.PathLike[str] | None = None) -> Path:
    """Walk upward from start (or the caller's module) to find the checkout root containing pytest.ini."""
    if start is None:
        frame = inspect.currentframe()
        caller = frame.f_back if frame is not None else None
        try:
            origin = caller.f_globals.get('__file__') if caller is not None else None
        finally:
            del caller
            del frame
        start = origin or __file__
    path = Path(start).resolve()
    base = path if path.is_dir() else path.parent
    for candidate in (base, *base.parents):
        if (candidate / 'pytest.ini').is_file():
            return candidate
    raise FileNotFoundError(f'Could not locate pytest.ini above {path}')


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


def pytest_configure(config):
    # A team's workspace has no pytest.ini, so the plugin it loads names the markers.
    for name in sorted(SUITE_MARKERS | OWNERSHIP_MARKERS | {'flight'}):
        config.addinivalue_line('markers', f'{name}: EDRA suite or ownership mark')


def pytest_sessionstart(session):
    platform = session.config.getoption('--edra-platform-root')
    if platform:
        for arg in session.config.args:
            if not Path(arg.partition('::')[0]).resolve().is_relative_to(Path(platform).resolve()):
                raise pytest.UsageError('--platform-only requires paths inside tests/platform')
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
            return env[node.id]
        raise ValueError('unsupported marker syntax')

    suites = ('core', 'sim', 'repo')
    owners = (None, 'platform', 'reference')
    known = set(suites) | {'platform', 'reference'}
    unknown = sorted({node.id for node in ast.walk(tree) if isinstance(node, ast.Name)} - known)
    if len(unknown) > 8:
        return None
    try:
        return {
            s
            for s in suites
            if any(
                _eval(
                    tree,
                    {k: (k == s) for k in suites}
                    | {o: (o == owner) for o in ('platform', 'reference')}
                    | dict(zip(unknown, vals, strict=True)),
                )
                for owner in owners
                for vals in itertools.product((False, True), repeat=len(unknown))
            )
        }
    except ValueError:
        return None


# Their value can look like a test path, but it does not select tests to run.
_PATH_OPTIONS = {
    *('-c', '-k', '--basetemp', '--confcutdir', '--config-file', '--deselect', '--ignore', '--ignore-glob'),
    *('--junit-xml', '--junitxml', '--junit-prefix', '--junitprefix', '--log-file', '--rootdir'),
    *('--cov', '--cov-config', '--doctest-glob', '--html'),
}


def _suite_args(suite, root, platform_only, *args):
    """Translate test paths, leaving pytest in charge of its own options."""
    default = 'tests/platform' if platform_only == '1' else 'tests'
    result = []
    named = included = False
    previous = None
    for arg in args:
        if platform_only == '1' and arg.startswith(('@', '--pyargs')):
            sys.exit('--platform-only does not support @files or --pyargs')
        value_of, previous = previous, arg if arg in _PATH_OPTIONS else None
        if value_of:
            result.append(arg)
            continue
        path, sep, node = arg.partition('::')
        for prefix in (str(Path.cwd()), '/opt/reference', '/workspace', '/project', '.'):
            path = 'tests' if path.rstrip('/') == prefix else path.removeprefix(prefix + '/')
        if path != 'tests' and not path.startswith('tests/'):
            result.append(arg)
            continue
        path = os.path.normpath(path)
        if platform_only == '1' and not Path(path).is_relative_to(default):
            sys.exit('--platform-only cannot be combined with selectors outside tests/platform')
        named = True
        file = Path(path)
        if file.is_file() and file.suffix == '.py' and suite not in _file_suite_markers(file):
            continue
        if path == 'tests/repo' and suite != 'repo':
            continue
        included = True
        result.append(f'{root}/{path}{sep}{node}')
    if not named:
        result.insert(0, f'{root}/{default}')
    elif not included:
        return ['skip']
    if platform_only == '1':
        result.insert(result.index('--') if '--' in result else len(result), f'--edra-platform-root={root}/{default}')
    return ['run', *result]


if __name__ == '__main__':
    # The host needs only Python. Pytest itself runs in the selected images.
    if sys.argv[1] == 'marker':
        targets = _satisfiable_suites(sys.argv[2])
        if not targets or len(targets) != 1:
            sys.exit('Scope -m to core, sim, or repo (or omit -m).')
        print(targets.pop())
    else:
        for value in _suite_args(*sys.argv[1:]):
            print(value, end='\0')
    sys.exit(0)


def _in_other_suite(path, config):
    markexpr = (config.getoption('markexpr', default='') or '').strip()
    if markexpr == 'flight':
        markexpr = 'core'  # Both run in the core image.
    if not markexpr or not path.match('test_*.py'):
        return False
    suites = _satisfiable_suites(markexpr)
    return bool(suites) and not (_file_suite_markers(path) & suites)


@pytest.hookimpl(wrapper=True)
def pytest_ignore_collect(collection_path, config):
    # Marker deselection normally runs after importing every test module. Skip
    # non-matching modules before import so core/sim/repo suites stay decoupled.
    # A wrapper, because launch_testing may answer first and end the question.
    ignored = yield
    return True if _in_other_suite(collection_path, config) else ignored


@pytest.hookimpl(tryfirst=True)
def pytest_collection_modifyitems(config, items):
    for item in items:
        if not any(item.get_closest_marker(name) for name in ('sim', 'repo', 'flight')):
            item.add_marker(pytest.mark.core)
        try:
            rel_parts = Path(item.path).resolve().relative_to(repo_root(item.path) / 'tests').parts
        except (FileNotFoundError, ValueError):
            rel_parts = ()
        if rel_parts[:1] == ('platform',):
            item.add_marker(pytest.mark.platform)
        elif rel_parts[:1] == ('reference',):
            item.add_marker(pytest.mark.reference)

    group = config.getoption('--core-group')
    if group is None:
        return
    if config.getoption('markexpr') != 'core':
        raise pytest.UsageError('--core-group requires -m core')
    missing = MISSION_FILES - {item.nodeid.partition('::')[0] for item in items}
    if missing:
        raise pytest.UsageError(f'Core group files missing from collection: {sorted(missing)}')
    selected, excluded = [], []
    for item in items:
        mission = item.nodeid.partition('::')[0] in MISSION_FILES
        (selected if mission == (group == 'missions') else excluded).append(item)
    config.hook.pytest_deselected(items=excluded)
    items[:] = selected


@pytest.fixture(name='repo_root')
def _repo_root_fixture(request):
    return repo_root(request.path)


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
