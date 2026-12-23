"""Local commands run the edited checkout, or say what is out of date.

The launcher runs against a temporary copy of the repository. Docker is a stand-in whose
"images" are a snapshot of that copy taken before any edit; it runs the real source
digest code and the real scenario resolver against them.
"""

import json
import os
import re
import shutil
import subprocess
from pathlib import Path

import pytest

import edra_pytest

pytestmark = pytest.mark.repo
ROOT = edra_pytest.repo_root()

ADAPTER = 'src/px4_flight_adapter/px4_flight_adapter/adapter.py'
FLIGHT_NODES = 'src/mission_executor/src/flight_nodes.cpp'
SCENARIO = 'scenarios/x500_down.yaml'

DOCKER_STUB = r"""#!/usr/bin/env python3
import json, os, subprocess, sys
from pathlib import Path

args = sys.argv[1:]
checkout, images = Path(os.environ['STUB_CHECKOUT']), Path(os.environ['STUB_IMAGES'])
if args[:2] == ['image', 'inspect']:
    print(os.environ['STUB_IMAGE'])
    sys.exit(0)
with (images / 'calls').open('a') as calls:
    calls.write(' '.join(args) + '\n')
if args[0] == 'run':  # the source digest container
    image = images / ('core' if 'core' in args[args.index('-I') - 1] else 'sim')
    paths = [str(image) + path for path in args[args.index('digests') + 1:]]
    out = subprocess.run([sys.executable, '-I', '-', 'digests', *paths], input=sys.stdin.buffer.read(),
                         capture_output=True, check=True).stdout
    print(json.dumps({key.removeprefix(str(image)): value for key, value in json.loads(out).items()}))
elif 'colcon' in args:
    service = args[args.index('--install-base') + 1].removeprefix('install-')
    if '--packages-select' in args:
        names = args[args.index('--packages-select') + 1:]
        (checkout / f'install-{service}/local_setup.bash').touch()
        for name in names:
            (checkout / f'build-{service}/{name}').mkdir(parents=True, exist_ok=True)
            (checkout / f'build-{service}/{name}/colcon_build.rc').write_text('0\n')
    sys.exit(int(os.environ.get('STUB_COLCON_RC', '0')))
elif any(arg.endswith('/tools/scenario.py') for arg in args):
    script = next(arg for arg in args if arg.endswith('/tools/scenario.py'))
    root = checkout if script.startswith('/workspace/') else images / 'core/opt/reference'
    sys.exit(subprocess.run([sys.executable, root / 'tools/scenario.py', *args[args.index(script) + 1:]],
                            env=os.environ | {'PYTHONPATH': f'{root}/tools:' + os.environ.get('PYTHONPATH', '')}
                            ).returncode)
"""


@pytest.fixture
def checkout(tmp_path, monkeypatch):
    work = tmp_path / 'checkout'
    ignore = shutil.ignore_patterns(
        '.git', '.runtime', 'artifacts', '__pycache__', '.*_cache', 'build*', 'install*', 'log*'
    )
    shutil.copytree(ROOT, work, ignore=ignore)
    images = tmp_path / 'images'
    for service in ('core', 'sim'):
        shutil.copytree(work, images / service / 'opt/reference')
    build_context = images / 'core/tmp/reference-build'
    shutil.copytree(work / 'docker/patches', build_context / 'patches')
    for name in ('application-dependencies.sh', 'bt-source.sh'):
        shutil.copy2(work / 'docker' / name, build_context)

    stubs = tmp_path / 'bin'
    stubs.mkdir()
    (stubs / 'docker').write_text(DOCKER_STUB)
    (stubs / 'docker').chmod(0o755)
    image = {
        'Id': 'sha256:' + 'a' * 64,
        'Architecture': 'amd64',
        'Os': 'linux',
        'RootFS': {'Type': 'layers', 'Layers': ['sha256:' + 'b' * 64]},
        'Config': {},
    }
    monkeypatch.setenv('PATH', f'{stubs}:{os.environ["PATH"]}')
    monkeypatch.setenv('STUB_CHECKOUT', str(work))
    monkeypatch.setenv('STUB_IMAGES', str(images))
    monkeypatch.setenv('STUB_IMAGE', json.dumps([image]))
    for variable in ('COMPOSE_PROJECT_NAME', 'REFERENCE_CORE_IMAGE', 'REFERENCE_SIM_IMAGE', 'EDRA_PLATFORM_JSON'):
        monkeypatch.delenv(variable, raising=False)

    def demo(*args, **env):
        (images / 'calls').write_text('')
        result = subprocess.run([work / 'tools/demo', *args], text=True, capture_output=True, env=os.environ | env)
        result.calls = (images / 'calls').read_text()
        return result

    demo.root = work
    return demo


def _edit(demo, name, old=None, new=None):
    path = demo.root / name
    text = path.read_text()
    comment = '//' if path.suffix in ('.cpp', '.hpp') else '#'
    assert old is None or old in text
    path.write_text(text.replace(old, new) if old else f'{text}\n{comment} edited\n')


def _passes(result):
    assert result.returncode == 0, result.stderr
    return result


def _refused(result, path, fix):
    assert result.returncode == 2, f'expected a refusal, got {result.returncode}\n{result.stderr}\n{result.calls}'
    assert path in result.stderr and fix in result.stderr, result.stderr
    assert '-m pytest' not in result.calls and ' up -d ' not in result.calls, result.calls


def _selected_world(demo):
    return json.loads((demo.root / '.runtime/scenario.json').read_text())['world']


def test_images_built_from_this_checkout_are_accepted(checkout):
    for suite in ('core', 'sim'):
        assert '-m pytest' in _passes(checkout('test', '-m', suite)).calls
    # Untracked caches and editor files are not source edits.
    (checkout.root / 'src/camera_tools/camera_tools/__pycache__').mkdir()
    (checkout.root / 'src/camera_tools/camera_tools/__pycache__/x.pyc').write_bytes(b'x')
    (checkout.root / 'scenarios/.x500_down.yaml.swp').write_bytes(b'x')
    _passes(checkout('test', '-m', 'core'))


@pytest.mark.parametrize('name', [ADAPTER, FLIGHT_NODES, SCENARIO, 'tools/verify.py', 'profiles/fast.yaml'])
def test_plain_test_refuses_an_image_older_than_the_edit(checkout, name):
    _edit(checkout, name)
    _refused(checkout('test', '-m', 'core'), name, 'tools/demo build --core')


def test_plain_test_reports_added_and_deleted_files(checkout):
    (checkout.root / 'scenarios/my_field.yaml').write_text((checkout.root / SCENARIO).read_text())
    (checkout.root / ADAPTER).unlink()
    result = checkout('test', '-m', 'core')
    _refused(result, 'scenarios/my_field.yaml', 'tools/demo build --core')
    assert ADAPTER in result.stderr


def test_plain_up_starts_the_image_and_warns_about_edits(checkout):
    assert 'Warning' not in _passes(checkout('up', 'x500_down', '--software')).stderr
    _edit(checkout, ADAPTER)
    edited = _passes(checkout('up', 'x500_down', '--software', '--restart'))
    assert ADAPTER in edited.stderr and 'Warning: starting the image as built' in edited.stderr
    assert ' up -d ' in edited.calls


def test_dev_mode_runs_edited_python_and_scenarios(checkout):
    _refused(checkout('up', 'x500_down', '--dev', '--software'), 'dev-build', 'tools/demo dev-build')
    _passes(checkout('dev-build'))
    _edit(checkout, ADAPTER)
    _edit(checkout, 'tools/verify.py')
    _edit(checkout, SCENARIO, 'world: marker', 'world: aruco')

    launched = _passes(checkout('up', 'x500_down', '--dev', '--software'))
    assert _selected_world(checkout) == 'aruco'
    assert '/workspace/tools/prepare_sim.py' in launched.calls
    assert '/opt/reference/tools/' not in launched.calls

    tested = _passes(checkout('test', '--dev', '-m', 'core'))
    assert '/workspace/tools/inside.sh' in tested.calls and '/workspace/tests' in tested.calls

    # A scenario that only exists in the checkout is found too.
    (checkout.root / 'scenarios/my_field.yaml').write_text(
        (checkout.root / SCENARIO).read_text().replace('name: x500_down', 'name: my_field')
    )
    _passes(checkout('up', 'my_field', '--dev', '--software', '--restart'))


@pytest.mark.parametrize('command', [('test', '--dev', '-m', 'core'), ('up', 'x500_down', '--dev', '--software')])
def test_dev_mode_refuses_a_stale_cpp_build(checkout, command):
    _passes(checkout('dev-build'))
    _passes(checkout(*command))
    original = (checkout.root / FLIGHT_NODES).read_text()
    _edit(checkout, FLIGHT_NODES)
    _refused(checkout(*command), FLIGHT_NODES, 'tools/demo dev-build --core')

    # Rebuilding another package does not make this one current; a failed build does not either.
    _passes(checkout('dev-build', '--core', '--packages-select', 'camera_tools'))
    _refused(checkout(*command), FLIGHT_NODES, 'tools/demo dev-build --core')
    assert checkout('dev-build', STUB_COLCON_RC='1').returncode == 1
    # It may have compiled the edit before failing, so undoing the edit is not enough either.
    (checkout.root / FLIGHT_NODES).write_text(original)
    _refused(checkout(*command), 'install-core', 'tools/demo dev-build --core')

    _passes(checkout('dev-build'))
    _passes(checkout(*command))


def test_interface_change_marks_dependent_packages_stale(checkout):
    _passes(checkout('dev-build'))
    message = next((checkout.root / 'src/flight_interfaces/msg').glob('*.msg')).relative_to(checkout.root)
    _edit(checkout, str(message))
    _passes(checkout('dev-build', '--core', '--packages-select', 'flight_interfaces'))
    result = checkout('test', '--dev', '-m', 'core')
    _refused(result, str(message), 'tools/demo dev-build --core')
    assert 'mission_executor' in result.stderr


def test_dev_mode_refuses_edits_the_overlay_does_not_replace(checkout):
    # dev-build does not build core-vision packages, so those keep running from the image.
    package = 'src/aruco_perception/package.xml'
    images = checkout.root.parent / 'images'
    for root in (checkout.root, images / 'core/opt/reference'):
        path = root / package
        path.write_text(path.read_text().replace('>core</edra_service>', '>core-vision</edra_service>'))
    _passes(checkout('dev-build'))
    _passes(checkout('test', '--dev', '-m', 'core'))
    for name in ('src/aruco_perception/aruco_perception/node.py', 'docker/requirements.txt'):
        _edit(checkout, name)
        _refused(checkout('up', 'x500_down', '--dev', '--software'), name, 'tools/demo build --core')


def test_documented_compose_build_commands_select_the_build_file():
    """compose.yaml has no build sections, so a bare `docker compose build` succeeds and does nothing."""
    pattern = re.compile(r'docker[ -]compose\b[^`\n]*?\sbuild\b[^`\n]*')
    documents = [ROOT / 'README.md', ROOT / 'AGENTS.md', *sorted((ROOT / 'docs').glob('*.md'))]
    bare = [
        f'{Path(path).relative_to(ROOT)}: {command}'
        for path in documents
        for command in pattern.findall(path.read_text())
        if 'compose.build.yaml' not in command
    ]
    assert not bare, bare
