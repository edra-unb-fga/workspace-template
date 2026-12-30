"""Compare each suite's real collection with the same ROS-free source inventory."""

import ast
import os
import subprocess
import sys
from pathlib import Path

import pytest

import edra_pytest
import yamlio

ROOT = edra_pytest.repo_root()
SUITES = {'repo', 'core', 'sim', 'flight'}
OWNERSHIP_DIRS = {'platform', 'reference', 'repo'}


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
    seen_basenames: dict[str, str] = {}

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

    test_files = [
        path for path in sorted((ROOT / 'tests').rglob('test_*.py'), key=Path.as_posix) if 'fixtures' not in path.parts
    ]
    for path in test_files:
        rel = path.relative_to(ROOT / 'tests')
        assert len(rel.parts) == 2 and rel.parts[0] in OWNERSHIP_DIRS, (
            f'Test module must live directly under tests/{{platform,reference,repo}}/: {rel}'
        )
        assert path.name not in seen_basenames, (
            f'Duplicate test module basename {path.name}: {seen_basenames[path.name]} and {rel.as_posix()}'
        )
        seen_basenames[path.name] = rel.as_posix()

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
    core_modules = {nodeid.split('::')[0] for nodeid in expected['core']}
    sim_modules = {nodeid.split('::')[0] for nodeid in expected['sim']}
    assert {'tests/repo/test_ci_changes.py', 'tests/repo/test_ci_gate.py'} <= repo_modules
    # Only test_collection.py runs from the checkout for core and sim. Neither image copies tests/repo.
    assert {m for m in core_modules | sim_modules if m.startswith('tests/repo/')} == {'tests/repo/test_collection.py'}
    assert 'tests/reference/test_reference_scenarios.py' in core_modules
    assert 'tests/reference/test_reference_assets.py' in sim_modules
    assert all(expected.values()), 'Every suite must have tests'
    return expected


def _cases(markexpr, *args):
    command = [sys.executable, '-m', 'pytest', '--collect-only', '-q', '-p', 'no:cacheprovider', '-m', markexpr]
    out = subprocess.check_output([*command, *args, 'tests'], cwd=ROOT, text=True)
    return [line for line in out.splitlines() if line.startswith('tests/') and '::' in line]


def _collect(markexpr):
    return {case.split('[', 1)[0] for case in _cases(markexpr)}


def _check_collection(suite):
    # Only import the suite supported by the current host or image.
    expected = _inventory()[suite]
    assert _collect(suite) == expected
    for owner in ('platform', 'reference'):
        owner_expected = {nodeid for nodeid in expected if nodeid.startswith(f'tests/{owner}/')}
        if owner_expected:
            assert _collect(f'{suite} and {owner}') == owner_expected


@pytest.mark.repo
def test_repo_collection_matches_inventory():
    _check_collection('repo')


@pytest.mark.repo
def test_satisfiable_suites_handles_unknown_markers():
    assert edra_pytest._satisfiable_suites('core or (sim and parametrize)') == {'core', 'sim'}
    assert edra_pytest._satisfiable_suites('repo and parametrize') == {'repo'}
    assert edra_pytest._satisfiable_suites('slow') == {'core', 'sim', 'repo'}
    assert edra_pytest._satisfiable_suites('not sim') == {'core', 'repo'}
    assert _collect('repo and parametrize') <= _inventory()['repo']


def test_core_collection_matches_inventory():
    _check_collection('core')
    assert _collect('flight') == _inventory()['flight']


def test_ci_flight_selections_take_every_flight_test_exactly_once():
    workflow = yamlio.load_unique((ROOT / '.github/workflows/ci.yaml').read_text(encoding='utf-8'))
    groups = workflow['jobs']['flight-tests']['strategy']['matrix']['include']
    selected = [case for group in groups for case in _cases('flight', '-k', group['select'])]
    assert sorted(selected) == sorted(_cases('flight'))


@pytest.mark.sim
def test_sim_collection_matches_inventory():
    _check_collection('sim')


def test_no_duplicate_module_test_names():
    for path in sorted((ROOT / 'tests').rglob('test_*.py'), key=Path.as_posix):
        if 'fixtures' in path.parts:
            continue
        names = {}
        for node in ast.parse(path.read_text()).body:
            if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)) and node.name.startswith('test_'):
                assert node.name not in names, f'{path}:{node.lineno} shadows {node.name} on line {names[node.name]}'
                names[node.name] = node.lineno


@pytest.mark.repo
def test_a_suite_skips_the_others_when_another_plugin_answers_first(tmp_path):
    # launch_testing answers first when edra_pytest is loaded with -p, as for a separate workspace.
    (tmp_path / 'eager.py').write_text(
        'import pytest\n\n\n@pytest.hookimpl(tryfirst=True)\ndef pytest_ignore_collect():\n    return False\n'
    )
    (tmp_path / 'test_in_core.py').write_text('import only_in_core\n')
    (tmp_path / 'test_in_sim.py').write_text(
        'import pytest\n\npytestmark = pytest.mark.sim\n\n\ndef test_it():\n    pass\n'
    )
    tools = edra_pytest.repo_root() / 'tools'
    result = subprocess.run(
        [sys.executable, '-m', 'pytest', '-q', '-p', 'edra_pytest', '-p', 'eager', '-m', 'sim', str(tmp_path)],
        cwd=tmp_path,
        env=os.environ | {'PYTHONPATH': f'{tools}:{tmp_path}'},
        capture_output=True,
        text=True,
        check=False,
    )
    assert result.returncode == 0 and '1 passed' in result.stdout, result.stdout + result.stderr


@pytest.mark.repo
def test_suite_markers_are_known_without_a_pytest_ini(tmp_path):
    # A team's workspace has no settings file of its own. Only the plugin is loaded.
    (tmp_path / 'test_marks.py').write_text(
        'import pytest\n\n\n'
        + ''.join(
            f'@pytest.mark.{name}\ndef test_{name}():\n    pass\n\n\n'
            for name in ('core', 'sim', 'flight', 'platform', 'reference', 'repo')
        )
    )
    result = subprocess.run(
        [sys.executable, '-m', 'pytest', '-p', 'edra_pytest', '-W', 'error::pytest.PytestUnknownMarkWarning', '.'],
        cwd=tmp_path,
        env=os.environ | {'PYTHONPATH': str(ROOT / 'tools')},
        capture_output=True,
        text=True,
        check=False,
    )
    assert result.returncode == 0 and 'warning' not in result.stdout, result.stdout + result.stderr


@pytest.mark.repo
def test_core_groups_partition_all_cases_and_reject_bad_inputs(tmp_path):
    (tmp_path / 'pytest.ini').write_text((ROOT / 'pytest.ini').read_text())
    platform = tmp_path / 'tests/platform'
    platform.mkdir(parents=True)
    for name in ('test_mission_flight.py', 'test_flight_core_random.py', 'test_new.py'):
        (platform / name).write_text('import pytest\n@pytest.mark.parametrize("x", [1, 2])\ndef test_case(x): pass\n')

    def collect(group):
        return subprocess.run(
            [
                sys.executable,
                '-m',
                'pytest',
                '-q',
                '-p',
                'edra_pytest',
                '-m',
                'core',
                '--collect-only',
                'tests',
                '--core-group',
                group,
            ],
            cwd=tmp_path,
            env=os.environ | {'PYTHONPATH': str(ROOT / 'tools')},
            capture_output=True,
            text=True,
            check=False,
        )

    for group, names in [('missions', ['test_flight_core_random', 'test_mission_flight']), ('other', ['test_new'])]:
        result = collect(group)
        assert result.returncode == 0, result.stdout + result.stderr
        assert sorted(line for line in result.stdout.splitlines() if line.startswith('tests/')) == [
            f'tests/platform/{name}.py::test_case[{x}]' for name in names for x in (1, 2)
        ]
    assert collect('unknown').returncode == pytest.ExitCode.USAGE_ERROR
    (platform / 'test_mission_flight.py').unlink()
    result = collect('other')
    assert result.returncode == pytest.ExitCode.USAGE_ERROR
    assert 'test_mission_flight.py' in result.stderr


@pytest.mark.repo
def test_platform_only_rejects_an_extra_directory_after_pytest_parses_options(tmp_path):
    (tmp_path / 'tests/platform').mkdir(parents=True)
    (tmp_path / 'other_target').mkdir()
    (tmp_path / 'other_target/test_extra.py').write_text('def test_extra(): pass')
    args = edra_pytest._suite_args('core', str(tmp_path), '1', '--capture', 'sys', 'other_target')
    result = subprocess.run(
        [sys.executable, '-m', 'pytest', '-p', 'edra_pytest', *args[1:]],
        cwd=tmp_path,
        env=os.environ | {'PYTHONPATH': str(ROOT / 'tools')},
        capture_output=True,
        text=True,
    )
    assert result.returncode != 0 and '--platform-only' in result.stderr


@pytest.mark.repo
@pytest.mark.parametrize(
    'args',
    [
        ['--ignore', 'tests/repo'],
        ['--deselect', 'tests/platform/test_sim_assets.py::test_x'],
        ['-k', 'tests/x'],
        ['--junit-xml', 'tests/out.xml'],
        ['--doctest-glob', 'tests/*.rst'],
    ],
)
def test_the_value_of_an_option_selects_no_tests(args):
    for suite in ('core', 'sim', 'repo'):
        assert edra_pytest._suite_args(suite, '/r', '0', *args) == ['run', '/r/tests', *args]
    scenario = 'tests/platform/test_scenario.py'
    assert edra_pytest._suite_args('core', '/r', '0', *args, scenario) == ['run', *args, f'/r/{scenario}']
    assert edra_pytest._suite_args('sim', '/r', '0', '.') == ['run', '/r/tests']
