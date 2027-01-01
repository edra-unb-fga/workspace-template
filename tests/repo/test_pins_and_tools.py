import hashlib
import io
import json
import os
import re
import subprocess
import tarfile
import tomllib
from pathlib import Path

import pytest
from packaging.requirements import Requirement

import edra_pytest
import install_ci_binaries

pytestmark = pytest.mark.repo


ROOT = edra_pytest.repo_root()


def _pins():
    return json.loads((ROOT / 'docker/pins.json').read_text())


def _logical_instructions(path: Path) -> list[str]:
    """Return Dockerfile logical instructions with backslash continuations joined."""
    instructions: list[str] = []
    buf: list[str] = []
    for raw in path.read_text(encoding='utf-8').splitlines():
        line = raw.strip()
        if not line or line.startswith('#'):
            continue
        if line.endswith('\\'):
            buf.append(line[:-1].rstrip())
        else:
            buf.append(line)
            instructions.append(' '.join(buf))
            buf = []
    if buf:
        instructions.append(' '.join(buf))
    return instructions


def _stages(path: Path) -> list[tuple[str, list[str]]]:
    stages: list[tuple[str, list[str]]] = []
    current_name = None
    current_instrs: list[str] = []
    for instr in _logical_instructions(path):
        match = re.match(r'^FROM\s+\S+\s+AS\s+(\S+)$', instr)
        if match:
            if current_name is not None:
                stages.append((current_name, current_instrs))
            current_name = match.group(1)
            current_instrs = [instr]
        else:
            current_instrs.append(instr)
    if current_name is not None:
        stages.append((current_name, current_instrs))
    return stages


def test_blame_ignore_revs_contains_full_commit_ids():
    lines = (ROOT / '.git-blame-ignore-revs').read_text().splitlines()
    revisions = [line for line in lines if line.strip() and not line.startswith('#')]
    assert revisions
    for revision in revisions:
        assert re.fullmatch(r'[0-9a-f]{40}', revision)


def test_suite_marker_parsing(tmp_path):
    assert (ROOT / 'tests/conftest.py').read_text(encoding='utf-8').strip().endswith("pytest_plugins = ['edra_pytest']")
    assert edra_pytest.repo_root() == ROOT
    nested = tmp_path / 'sub' / 'dir'
    nested.mkdir(parents=True)
    (tmp_path / 'pytest.ini').write_text('[pytest]\n', encoding='utf-8')
    assert edra_pytest.repo_root(nested) == tmp_path.resolve()

    # Verify annotated pytestmark, list pytestmark, and parenthesized marker expressions.
    ann = tmp_path / 'test_ann.py'
    ann.write_text('pytestmark: object = pytest.mark.sim\n', encoding='utf-8')
    assert edra_pytest._file_suite_markers(ann) == {'sim'}

    lst = tmp_path / 'test_lst.py'
    lst.write_text('pytestmark = [pytest.mark.repo]\n', encoding='utf-8')
    assert edra_pytest._file_suite_markers(lst) == {'repo'}

    assert edra_pytest._satisfiable_suites('not (sim)') == {'core', 'repo'}
    assert edra_pytest._satisfiable_suites('not(core)') == {'sim', 'repo'}
    assert edra_pytest._satisfiable_suites('core and not sim') == {'core'}
    assert edra_pytest._satisfiable_suites('core and platform') == {'core'}
    assert edra_pytest._satisfiable_suites('sim and reference') == {'sim'}
    assert edra_pytest._satisfiable_suites('platform') == {'core', 'sim', 'repo'}
    assert edra_pytest._satisfiable_suites('core') == {'core'}
    assert edra_pytest._satisfiable_suites('slow') == {'core', 'sim', 'repo'}


def test_pin_manifest_matches_dockerfiles_scripts_requirements_and_docs():
    pins = _pins()
    assert pins['schema'] == 1
    docker = ROOT / 'docker'
    docs = (ROOT / 'docs/dependencies.md').read_text()
    stage_map = dict(_stages(docker / 'Dockerfile'))
    bt = pins['behaviortree_cpp']

    assert stage_map['core-base'][0] == f'FROM {pins["base_image"]} AS core-base'
    assert stage_map['sim-base'][0] == f'FROM {pins["base_image"]} AS sim-base'
    assert any(bt['apt_package'] in line.split() for line in stage_map['core-base'] if 'apt-get install' in line)

    for stage_name, pin_name in [('core-base', 'px4_msgs'), ('sim-px4', 'px4'), ('sim-agent', 'micro_xrce_dds_agent')]:
        pin = pins[pin_name]
        (clone,) = [line for line in stage_map[stage_name] if pin['repo'] in line.split()]
        assert re.fullmatch('[0-9a-f]{40}', pin['sha'])
        assert f'git checkout {pin["sha"]}' in clone
        assert 'test "$(git rev-parse HEAD)" = ' + pin['sha'] in clone
        assert any(pin['version'] in line and pin['sha'] in line for line in docs.splitlines())

    assert pins['base_image'] in docs
    assert f'client still speaks the {pins["px4"]["xrce_protocol"]}' in docs
    assert pins['px4']['version'] == pins['px4_msgs']['version']
    agent = pins['micro_xrce_dds_agent']
    assert set(agent['superbuild']) == {'fastcdr_sha', 'fastdds_sha', 'foonathan_memory_sha'}
    for key, sha in agent['superbuild'].items():
        tag = f'set(_{key.removesuffix("_sha")}_tag {sha})'
        assert any(line.count(tag) == 2 for line in stage_map['sim-agent'])
        assert sha in docs

    wrappers = pins['behaviortree_ros2']
    script = (docker / 'bt-source.sh').read_text()
    assert f'git clone {wrappers["repo"]} ' in script
    assert f'checkout {wrappers["sha"]}\n' in script
    assert f'rev-parse HEAD)" = {wrappers["sha"]}\n' in script
    assert wrappers['sha'] in docs

    check = (docker / 'check-bt-version.sh').read_text()
    assert f' {bt["apt_package"]})' in check and bt['apt_package'] in docs
    assert f' =~ {bt["allowed_minor_regex"]} ]]' in check
    minors = re.findall(r'`(\d+\.\d+\.)\*`', docs)
    assert set(minors) == {f'4.{i}.' for i in range(100) if re.match(bt['allowed_minor_regex'], f'4.{i}.')}

    assert set(pins['python']) == {'requirements', 'constraints', 'requirements-core'}
    for filename, versions in pins['python'].items():
        equals = '==' if filename.startswith('requirements') else ''
        expected = [name + equals + version for name, version in versions.items()]
        lines = (docker / f'{filename}.txt').read_text().splitlines()
        assert sorted(line for line in lines if line and not line.startswith('#')) == sorted(expected)
        assert all(f'`{entry}`' in docs for entry in expected)


def test_tools_image_is_pinned_and_installs_both_locks():
    base = _pins()['tools_base_image']
    assert re.fullmatch(r'python:3\.14-slim-trixie@sha256:[0-9a-f]{64}', base)
    assert base in (ROOT / 'docs/dependencies.md').read_text()
    ((stage, instructions),) = _stages(ROOT / 'docker/tools/Dockerfile')
    assert stage == 'tools' and instructions[0] == f'FROM {base} AS tools'
    copies = [line for line in instructions if line.startswith('COPY ')]
    assert all('#' not in line and line.split()[-1].startswith('/opt/edra-tools/') for line in copies)
    assert {name for line in copies for name in line.split()[1:-1]} == {
        'LICENSE',
        'tools/edra_lint',
        'tools/check.sh',
        'tools/yamlio.py',
        'tools/packages.py',
        'tools/install_ci_binaries.py',
        'pyproject.toml',
        '.clang-format',
        '.shellcheckrc',
        'docker/tools/requirements.txt',
        'docker/tools/binaries.json',
    }
    runs = '\n'.join(instructions)
    assert '--no-deps' not in runs
    assert 'python -m pip install --only-binary=:all: --require-hashes -r /opt/edra-tools/requirements.txt' in runs
    assert 'python -m pip check' in runs
    assert 'install_ci_binaries.py --manifest /opt/edra-tools/binaries.json' in runs
    assert '--dest /opt/edra-tools/bin --licenses-dir /opt/edra-tools/LICENSES/' in runs
    assert instructions[-1] == 'ENTRYPOINT ["bash", "/opt/edra-tools/bin/check.sh"]'
    assert os.access(ROOT / 'tools/check.sh', os.X_OK)


@pytest.mark.parametrize(
    ('failing', 'verdict'),
    [
        ('', 'check: passed'),
        ('ruff format', 'check: failed (formatting)'),
        ('ruff check', 'check: failed (lint)'),
        ('python3 -m edra_lint --root', 'check: failed (rules)'),
        ('python3 -m edra_lint.files', 'check: failed (file discovery)'),
    ],
)
def test_check_ends_with_one_overall_verdict(tmp_path, failing, verdict):
    for name in ('ruff', 'python3', 'clang-format', 'shellcheck'):
        stub = tmp_path / name
        # Later steps go on and report success after an earlier one has failed.
        stub.write_text(
            f'#!/bin/sh\nif [ -n "$FAILING" ]; then case "{name} $*" in "$FAILING"*) exit 1;; esac; fi\n'
            f'case "{name} $*" in "python3 -m edra_lint.files"*) exit 0;; esac\necho "All checks passed!"\n'
        )
        stub.chmod(0o755)
    result = subprocess.run(
        ['bash', str(ROOT / 'tools/check.sh'), '--workspace'],
        cwd=tmp_path,
        env=os.environ | {'PATH': f'{tmp_path}:{os.environ["PATH"]}', 'FAILING': failing},
        capture_output=True,
        text=True,
        check=False,
    )
    assert result.returncode == bool(failing), result.stdout + result.stderr
    assert result.stdout.splitlines()[-1] == verdict


def test_tools_wheel_lock_matches_ruff_and_shared_python_pins():
    pins = _pins()['python']
    ruff = tomllib.loads((ROOT / 'pyproject.toml').read_text())['tool']['ruff']
    expected = {
        'ruff': ruff['required-version'],
        'clang-format': '==21.1.8',
        **{name.lower(): '==' + pins['requirements'][name] for name in ('pytest', 'PyYAML')},
    }
    folder = ROOT / 'docker/tools'
    direct = [Requirement(line) for line in _logical_instructions(folder / 'requirements.in')]
    assert {req.name.lower(): str(req.specifier) for req in direct} == expected
    expected.update(
        {name.lower(): pin for name, pin in pins['constraints'].items() if name not in {'numpy', 'setuptools'}}
    )
    for version in ('3.12', '3.14'):
        for machine in ('x86_64', 'aarch64'):
            env = {'python_version': version, 'python_full_version': f'{version}.0', 'platform_machine': machine}
            locked = {}
            for line in _logical_instructions(folder / 'requirements.txt'):
                requirement, *hashes = line.split(' --hash=')
                req = Requirement(requirement)
                assert hashes and all(re.fullmatch('sha256:[a-f0-9]{64}', digest) for digest in hashes)
                if req.marker is None or req.marker.evaluate(env):
                    assert req.name.lower() not in locked
                    locked[req.name.lower()] = str(req.specifier)
            assert locked == expected


def test_ci_binary_pins_cover_both_linux_architectures():
    pins = json.loads((ROOT / 'docker/tools/binaries.json').read_text())
    assert set(pins) == {'actionlint', 'shellcheck'}
    assert pins['actionlint']['version'] == '1.7.12'
    assert pins['shellcheck']['version'] == '0.11.0'
    assert pins['actionlint']['archives']['amd64']['sha256'] == (
        '8aca8db96f1b94770f1b0d72b6dddcb1ebb8123cb3712530b08cc387b349a3d8'
    )
    for machine, arch in [('x86_64', 'amd64'), ('aarch64', 'arm64')]:
        assert install_ci_binaries.ARCHITECTURES[machine] == arch
        for name, expected in [
            ('actionlint', f'actionlint_1.7.12_linux_{arch}.tar.gz'),
            ('shellcheck', f'shellcheck-v0.11.0.linux.{machine}.tar.xz'),
        ]:
            release = pins[name]['archives'][arch]
            assert release['filename'] == expected
            assert re.fullmatch('[0-9a-f]{64}', release['sha256'])


def test_installer_verifies_before_extraction_and_ignores_unexpected_paths(tmp_path, monkeypatch):
    pin = json.loads((ROOT / 'docker/tools/binaries.json').read_text())['shellcheck']
    buf = io.BytesIO()
    with tarfile.open(mode='w:xz', fileobj=buf) as archive:
        for path in ('../escape', 'shellcheck-v0.11.0/shellcheck', 'shellcheck-v0.11.0/LICENSE.txt'):
            info = tarfile.TarInfo(path)
            info.size = 4
            archive.addfile(info, io.BytesIO(b'test'))
    monkeypatch.setattr(install_ci_binaries, 'urlopen', lambda url, timeout: io.BytesIO(buf.getvalue()))
    dest = tmp_path / 'bin'
    dest.mkdir()
    with pytest.raises(ValueError, match='SHA-256'):
        install_ci_binaries.install('shellcheck', pin, 'amd64', dest, tmp_path)
    assert not list(dest.iterdir())
    pin['archives']['amd64']['sha256'] = hashlib.sha256(buf.getvalue()).hexdigest()
    install_ci_binaries.install('shellcheck', pin, 'amd64', dest, tmp_path)
    assert (dest / 'shellcheck').stat().st_mode & 0o777 == 0o755
    assert (tmp_path / 'LICENSE.txt').read_bytes() == b'test'
    assert 'https://github.com/koalaman/shellcheck/tree/v0.11.0' in (tmp_path / 'NOTICE.txt').read_text()
    assert not (tmp_path / 'escape').exists()


def test_messages_name_sections_that_the_guides_have():
    named = {
        link
        for path in (ROOT / 'tools').glob('*.py')
        for link in re.findall(r'(docs/(?:[\w-]+/)*[\w-]+\.md)#([\w-]+)', path.read_text(encoding='utf-8'))
    }
    assert named
    for guide, section in named:
        headings = re.findall(r'^#+ (.*)$', (ROOT / guide).read_text(encoding='utf-8'), re.M)
        assert section in [heading.lower().replace(' ', '-') for heading in headings], (guide, section)
