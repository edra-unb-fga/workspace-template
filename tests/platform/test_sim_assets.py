"""Core prepare_sim contract tests independent of reference markers and scenarios."""

import importlib.util
import json
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from unittest.mock import Mock

import pytest

import edra_pytest

pytestmark = pytest.mark.sim

ROOT = edra_pytest.repo_root()


def module(name):
    spec = importlib.util.spec_from_file_location(name, ROOT / 'tools' / f'{name}.py')
    value = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(value)
    return value


def _synthetic_scenario(**overrides):
    data = {
        'schema': 2,
        'name': 'synthetic',
        'vehicle': 'gz_x500',
        'world': 'default',
        'world_package': None,
        'camera': {'kind': 'none'},
        'rviz_config': {'package': 'reference_bringup', 'name': 'camera'},
        'evaluation': {'ground_truth': False, 'expect_target': False, 'targets': []},
        'graphics': {},
    }
    data.update(overrides)
    return data


@pytest.fixture
def custom_scene(tmp_path, monkeypatch):
    sim = module('prepare_sim')
    share = tmp_path / 'training'
    model = share / 'gz/models/pad'
    model.mkdir(parents=True)
    (model / 'model.sdf').write_text('<sdf version="1.9"><model name="pad"><static>true</static></model></sdf>')
    (share / 'gz/worlds').mkdir()
    (share / 'gz/worlds/yard.sdf').write_text(
        '<sdf version="1.9"><world name="yard"><include><name>pad</name><uri>model://pad</uri></include></world></sdf>'
    )
    (share / 'config').mkdir()
    (share / 'config/pad.rviz').write_text('Visualization Manager: {}\n')
    lookup = sim.get_package_share_directory
    monkeypatch.setattr(
        sim, 'get_package_share_directory', lambda pkg: str(share) if pkg == 'training' else lookup(pkg)
    )
    data = _synthetic_scenario(
        world='yard',
        world_package='training',
        rviz_config={'package': 'training', 'name': 'pad'},
        evaluation={'ground_truth': True, 'expect_target': False, 'targets': []},
    )
    return sim, data, share


def test_custom_resources_and_explicit_targets(custom_scene, tmp_path):
    sim, data, share = custom_scene
    data['evaluation'].update(expect_target=False, targets=['pad', 'absent'])
    with pytest.raises(ValueError, match='absent'):
        sim.prepare(data, tmp_path / 'output')
    data['evaluation']['targets'] = ['pad']
    world = sim.prepare(data, tmp_path / 'output')
    resolved = json.loads((tmp_path / 'output/resolved.json').read_text())
    assert resolved['resource_paths'] == [str(share / 'gz/models'), str(share / 'gz/worlds')]
    assert ET.parse(world).findtext('world/include/name') == 'pad'


def test_world_cannot_shadow_stock_vehicle_dependencies(custom_scene, tmp_path):
    sim, data, share = custom_scene
    (share / 'gz/models/x500_base').mkdir()
    with pytest.raises(ValueError, match=r'shadows stock PX4 model: .*x500_base'):
        sim.resolve_world(data, Path('/opt/px4/Tools/simulation/gz'))


def test_missing_custom_target_model_rejected_before_teardown(custom_scene, tmp_path):
    sim, data, share = custom_scene
    data['evaluation']['targets'] = ['pad']
    (share / 'gz/models/pad/model.sdf').unlink()
    with pytest.raises(FileNotFoundError, match='evaluation model SDF not found for pad'):
        sim.prepare(data, tmp_path / 'output')


def test_custom_target_model_config_strips_sdf_whitespace(custom_scene, tmp_path):
    sim, data, share = custom_scene
    model = share / 'gz/models/pad'
    (model / 'model.sdf').rename(model / 'custom.sdf')
    (model / 'model.config').write_text('<model><sdf>\n  custom.sdf \n</sdf></model>\n')
    data['evaluation'].update(expect_target=False, targets=['pad'])
    world = sim.prepare(data, tmp_path / 'output')
    assert ET.parse(world).findtext('world/include/name') == 'pad'


def test_only_stock_packages_can_fall_back_to_px4(custom_scene, tmp_path):
    sim, data, _ = custom_scene
    data.update(world='default', evaluation={'ground_truth': False})
    with pytest.raises(FileNotFoundError, match=r'training/gz/worlds/default\.sdf'):
        sim.prepare(data, tmp_path / 'output')
    for package in (None, 'reference_sim'):
        data['world_package'] = package
        assert sim.prepare(data, tmp_path / 'output').is_file()


@pytest.mark.parametrize('package', [None, 'reference_sim'])
def test_missing_upstream_world_reports_resolved_path(tmp_path, package):
    sim = module('prepare_sim')
    data = {'world': 'default', 'world_package': package}
    with pytest.raises(FileNotFoundError) as error:
        sim.resolve_world(data, tmp_path)
    assert str(error.value) == f'world SDF not found: {tmp_path / "worlds/default.sdf"}'


@pytest.mark.parametrize('content', ['', 'null', 'a scalar', '[]'])
def test_rviz_requires_a_mapping(custom_scene, content):
    sim, data, share = custom_scene
    (share / 'config/pad.rviz').write_text(content)
    with pytest.raises(ValueError, match=r'pad\.rviz: expected a mapping'):
        sim.validate_rviz(data['rviz_config'])


def test_check_generates_in_disposable_directory_and_reports_bad_rviz(custom_scene, tmp_path, monkeypatch, capsys):
    sim, data, share = custom_scene
    data['evaluation']['targets'] = ['pad']
    scenario = tmp_path / 'scenario.json.tmp'
    scenario.write_text(json.dumps(data))
    outputs = []
    real_prepare = sim.prepare

    def check_output(config, output):
        assert Path(output) != Path('/tmp/reference-assets')
        world = real_prepare(config, output)
        assert world.is_file() and (Path(output) / 'resolved.json').is_file()
        outputs.append(Path(output))
        return world

    monkeypatch.setattr(sim, 'prepare', check_output)
    args = ['--check', str(scenario)]
    sim.main(args)
    assert len(outputs) == 1 and not outputs[0].exists()
    assert capsys.readouterr().out == ''
    rviz = share / 'config/pad.rviz'
    rviz.write_text('Displays: [')
    with pytest.raises(SystemExit) as failure:
        sim.main(args)
    assert failure.value.code != 0 and 'pad.rviz' in capsys.readouterr().err
    rviz.unlink()
    with pytest.raises(SystemExit) as failure:
        sim.main(args)
    assert failure.value.code != 0 and 'pad.rviz' in capsys.readouterr().err


def test_check_refuses_a_vehicle_mistake(custom_scene, tmp_path, monkeypatch, capsys):
    sim, data, _ = custom_scene
    scenario = tmp_path / 'scenario.json.tmp'
    scenario.write_text(json.dumps(data))
    text = (ROOT / 'vehicles/x500.yaml').read_text()
    vehicle = tmp_path / 'x500.yaml'
    vehicle.write_text(text.replace('supervisor: nobody', 'supervisor: radio'))
    load = sim.px4_settings.load_vehicle
    monkeypatch.setattr(sim.px4_settings, 'load_vehicle', lambda: load(vehicle))
    with pytest.raises(SystemExit) as failure:
        sim.main(['--check', str(scenario)])
    assert failure.value.code == 1 and 'supervisor: radio cannot take over yet' in capsys.readouterr().err


def test_check_cli_keeps_live_assets_untouched(tmp_path):
    def snapshot():
        assets = Path('/tmp/reference-assets')
        return {path: path.stat().st_mtime_ns for path in [assets, *assets.rglob('*')] if path.exists()}

    scenario = tmp_path / 'scenario.json.tmp'
    data = _synthetic_scenario()
    scenario.write_text(json.dumps(data))
    command = [sys.executable, ROOT / 'tools/prepare_sim.py', '--check', scenario]
    before = snapshot()
    result = subprocess.run(command, capture_output=True, text=True)
    assert result.returncode == 0, result.stderr
    data.update(world='missing_world', world_package=None)
    scenario.write_text(json.dumps(data))
    result = subprocess.run(command, capture_output=True, text=True)
    assert result.returncode != 0 and 'world SDF not found' in result.stderr
    assert snapshot() == before


def test_inspect_launch_uses_selected_rviz_config(custom_scene, tmp_path, monkeypatch):
    sim, data, share = custom_scene
    scenario = tmp_path / 'scenario.json'
    scenario.write_text(json.dumps(data))
    spec = importlib.util.spec_from_file_location(
        'inspect_launch', ROOT / 'src/reference_bringup/launch/inspect.launch.py'
    )
    app = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(app)
    monkeypatch.setattr(app, 'get_package_share_directory', sim.get_package_share_directory)
    monkeypatch.setattr(app, 'Path', lambda path: scenario if path == '/run/reference/scenario.json' else Path(path))
    monkeypatch.setattr(app, 'Node', Mock(wraps=app.Node))
    app.generate_launch_description()
    app.Node.assert_called_once_with(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', str(share / 'config/pad.rviz')],
        parameters=[{'use_sim_time': True}],
    )
