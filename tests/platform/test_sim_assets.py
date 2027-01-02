"""Core prepare_sim contract tests independent of reference markers and scenarios."""

import importlib.util
import json
import math
import os
import signal
import subprocess
import sys
import time
import uuid
import xml.etree.ElementTree as ET
from pathlib import Path
from unittest.mock import Mock

import numpy as np
import pytest
import yaml

import edra_pytest
import scenario as resolver
from launch import LaunchContext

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
        'vehicle': resolver.load_vehicle('x500'),
        'world': 'default',
        'world_package': None,
        'rviz_config': {'package': 'reference_bringup', 'name': 'mission'},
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
    label, _, record = capsys.readouterr().out.partition(' ')
    assert label == 'edra-record:' and json.loads(record) == data
    rviz = share / 'config/pad.rviz'
    rviz.write_text('Displays: [')
    with pytest.raises(SystemExit) as failure:
        sim.main(args)
    assert failure.value.code != 0 and 'pad.rviz' in capsys.readouterr().err
    rviz.unlink()
    with pytest.raises(SystemExit) as failure:
        sim.main(args)
    assert failure.value.code != 0 and 'pad.rviz' in capsys.readouterr().err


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


@pytest.mark.parametrize('given', [{}, {'use_sim_time': 'false', 'run_record': 'none'}])
def test_inspect_launch_shows_the_selected_view_and_works_without_a_run(custom_scene, tmp_path, monkeypatch, given):
    sim, data, share = custom_scene
    record = tmp_path / 'scenario.json'
    record.write_text(json.dumps(data))
    spec = importlib.util.spec_from_file_location(
        'inspect_launch', ROOT / 'src/reference_bringup/launch/inspect.launch.py'
    )
    app = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(app)
    monkeypatch.setattr(app, 'get_package_share_directory', sim.get_package_share_directory)
    monkeypatch.setattr(app, 'Path', lambda path: record if path == '/run/reference/scenario.json' else Path(path))
    monkeypatch.setattr(app, 'Node', Mock(wraps=app.Node))
    context = LaunchContext()
    context.launch_configurations.update(given)
    for item in app.generate_launch_description().entities[:2]:
        item.execute(context)
    app._rviz(context)
    default = Path(sim.get_package_share_directory('reference_bringup')) / 'config/mission.rviz'
    app.Node.assert_called_once_with(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', str(default if given else share / 'config/pad.rviz')],
        parameters=[{'use_sim_time': not given}],
    )


# Where each camera's optical frame sits on base_link, measured by hand for PX4 v1.18's models.
FORWARD = [-0.5, 0.5, -0.5, 0.5]
DOWNWARD = [-0.70710678037, 0.70710678037, -0.00003405673, 0.00003405673]
MOUNTS = {
    'x500_front': ([0.12, 0.03, 0.002], FORWARD),
    'x500_down': ([0, 0, -0.14], DOWNWARD),
    'x500_vision_down': ([0, 0, -0.14], DOWNWARD),
    'x500_depth': ([0.13233, 0, 0.02078], FORWARD),
    'x500_depth_down': ([0.01878, 0, -0.15233], DOWNWARD),
}


@pytest.mark.parametrize('name', MOUNTS)
def test_the_camera_position_is_read_from_the_model(tmp_path, name):
    data = _synthetic_scenario(vehicle=resolver.load_vehicle(name))
    module('prepare_sim').prepare(data, tmp_path)
    recorded = json.loads((tmp_path / 'resolved.json').read_text())['scenario']['vehicle']['cameras']['camera']
    translation, rotation = MOUNTS[name]
    assert recorded['extrinsics']['translation'] == pytest.approx(translation, abs=1e-5)
    assert recorded['extrinsics']['rotation_xyzw'] == pytest.approx(rotation, abs=1e-6)


def test_the_vehicle_without_gps_publishes_its_position():
    models = ROOT / 'src/reference_sim/gz/models'
    folders = [models, Path('/opt/px4/Tools/simulation/gz/models')]
    _root, model = module('prepare_sim').load_model(models / 'x500_vision_down', folders)
    assert 'gz::sim::systems::OdometryPublisher' in [plugin.name() for plugin in model.plugins()]


NOSE_MOUNT = '<joint name="nose_mount" type="fixed"><parent>base_link</parent><child>nose::camera_link</child></joint>'
TWO_EYES = f"""<sdf version="1.9"><model name="two_eyes">
  <include merge="true"><uri>x500</uri></include>
  <include><name>nose</name><uri>model://mono_cam</uri><pose>0.2 0.05 0.25 0 0.3 0</pose></include>
  <include><name>belly</name><uri>model://mono_cam</uri><pose>-0.1 0 0.1 0 1.5707963 0</pose></include>
  {NOSE_MOUNT}
  <joint name="belly_mount" type="fixed"><parent>base_link</parent><child>belly::camera_link</child></joint>
</model></sdf>"""


EYE_LINK = (
    '<link name="eye_link"><sensor name="eye" type="camera"><topic>eye/image</topic><camera/></sensor></link>'
    '<joint name="eye_mount" type="fixed"><parent>base_link</parent><child>eye_link</child></joint>'
)


@pytest.fixture
def two_eyes(tmp_path, monkeypatch):
    """A workspace's own vehicle: its file, and its model in a package of the workspace."""
    share, workspace = tmp_path / 'my_robots', tmp_path / 'workspace'
    (tmp_path / 'empty_robots').mkdir()
    (tmp_path / 'my_worlds/gz/worlds').mkdir(parents=True)
    (share / 'gz/models/two_eyes').mkdir(parents=True)
    model = share / 'gz/models/two_eyes/model.sdf'
    model.write_text(TWO_EYES)
    (model.parent / 'model.config').write_text(
        '<model><name>two_eyes</name><version>1</version><sdf version="1.9">model.sdf</sdf></model>'
    )
    for folder in ('scenarios', 'vehicles'):
        (workspace / folder).mkdir(parents=True)
    monkeypatch.setenv('REFERENCE_SCENARIO_PATH', str(workspace / 'scenarios'))
    sim = module('prepare_sim')
    lookup = sim.get_package_share_directory
    monkeypatch.setattr(
        sim,
        'get_package_share_directory',
        lambda pkg: str(tmp_path / pkg) if pkg in ('my_robots', 'my_worlds', 'empty_robots') else lookup(pkg),
    )
    vehicle = {
        'schema': 2,
        'name': 'two_eyes',
        'based_on': 'x500',
        'simulation': {
            'model': {'package': 'my_robots', 'name': 'two_eyes'},
            'cameras': {
                'camera': 'belly::camera_link::camera',
                'front': 'nose::camera_link::camera',
            },
        },
        'cameras': {'camera': {}, 'front': {}},
    }

    def load(**fields):
        merged = dict(vehicle)
        if 'simulation' in fields:
            merged['simulation'] = vehicle['simulation'] | fields.pop('simulation')
        merged |= fields
        (workspace / 'vehicles/two_eyes.yaml').write_text(yaml.safe_dump(merged))
        return _synthetic_scenario(vehicle=resolver.load_vehicle('two_eyes'))

    return sim, load, model


@pytest.mark.parametrize(
    ('fields', 'old', 'new', 'message'),
    [
        ({'simulation': {'model': 'two_eyes'}}, '', '', 'simulation.model: no Gazebo model two_eyes in '),
        ({'simulation': {'airframe': 9999}}, '', '', 'simulation.airframe: PX4 has no airframe 9999 for Gazebo'),
        (
            {'simulation': {'cameras': {'front': 'eye'}}, 'cameras': {'front': {}}},
            '',
            '',
            'simulation.cameras.front.image: two_eyes has no sensor eye of type camera; '
            'use one of: nose::camera_link::camera, belly::camera_link::camera',
        ),
        (
            {'simulation': {'cameras': {'front': 'camera'}}, 'cameras': {'front': {}}},
            '',
            '',
            'simulation.cameras.front.image: two_eyes has several sensors camera',
        ),
        (
            {
                'simulation': {'cameras': {'front': {'image': 'nose::camera_link::camera', 'depth': 'camera'}}},
                'cameras': {'front': {'depth': True}},
            },
            '',
            '',
            'simulation.cameras.front.depth: two_eyes has no sensor camera of type depth_camera (it is of type camera); '
            'use one of: none, the model has no such sensor',
        ),
        ({}, 'name="two_eyes"', 'name="other"', 'must be called two_eyes'),
        ({}, 'x500</uri>', 'x5000</uri>', 'simulation.model: Gazebo cannot load two_eyes: '),
        ({}, ' merge="true"><uri>x500<', '><uri>x500<', 'simulation.model: Gazebo cannot load two_eyes: '),
        ({}, '</model></sdf>', '</model>', 'two_eyes'),
        ({}, 'model name="two_eyes"', 'world name="two_eyes"', 'two_eyes'),
        ({}, TWO_EYES, '<sdf version="1.9"><world name="two_eyes"/></sdf>', 'model.sdf holds no <model>'),
        ({}, '<uri>x500</uri>', '<uri></uri>', 'simulation.model: Gazebo cannot load two_eyes: '),
        (
            {'simulation': {'model': {'package': 'nobody_built_this', 'name': 'two_eyes'}}},
            '',
            '',
            'simulation.model: there is no package nobody_built_this; is it built?',
        ),
        (
            {'simulation': {'model': {'package': 'empty_robots', 'name': 'two_eyes'}}},
            '',
            '',
            'simulation.model: package empty_robots does not install a folder gz/models',
        ),
        (
            {'simulation': {'model': {'package': 'my_worlds', 'name': 'two_eyes'}}},
            '',
            '',
            'simulation.model: package my_worlds does not install a folder gz/models',
        ),
        (
            {'simulation': {'cameras': {'a': 'eye', 'b': 'eye_link::eye'}}, 'cameras': {'a': {}, 'b': {}}},
            NOSE_MOUNT,
            f'{NOSE_MOUNT}{EYE_LINK}',
            'simulation.cameras.b.image: eye_link::eye is already used by simulation.cameras.a.image',
        ),
        (
            {'simulation': {'cameras': {'front': 'imu_sensor'}}, 'cameras': {'front': {}}},
            '',
            '',
            'two_eyes has no sensor imu_sensor of type camera (it is of type imu); use one of: nose::',
        ),
        ({}, NOSE_MOUNT, '', 'simulation.cameras.front.image: nose::camera_link is not fixed to base_link'),
        (
            {},
            NOSE_MOUNT,
            NOSE_MOUNT.replace('type="fixed"', 'type="revolute"').replace(
                '</joint>', '<axis><xyz>0 1 0</xyz></axis></joint>'
            ),
            'simulation.cameras.front.image: nose::camera_link is not fixed to base_link',
        ),
    ],
)
def test_a_vehicle_that_does_not_fit_its_model_is_refused_before_the_start(
    two_eyes, tmp_path, capsys, fields, old, new, message
):
    sim, load, model = two_eyes
    assert old in TWO_EYES
    text = TWO_EYES.replace(old, new) if old else TWO_EYES
    model.write_text(text.replace('</model></sdf>', '</world></sdf>') if 'world' in new else text)
    record = tmp_path / 'record.json'
    record.write_text(json.dumps(load(**fields)))
    with pytest.raises(SystemExit) as stop:
        sim.main(['--check', str(record)])
    error = capsys.readouterr().err
    assert stop.value.code == 1 and error.count('\n') == 1, error
    assert error.startswith('Cannot prepare simulation: vehicles/two_eyes.yaml: ') and message in error


DOWN = 1.5707963
DEPTH = """<link name="extra_{name}"><pose>{x} 0 0.1 0 {pitch} 0</pose>
  <sensor name="{name}" type="depth_camera"><topic>{topic}</topic><camera><horizontal_fov>1</horizontal_fov>
  <image><width>64</width><height>48</height></image><clip><near>0.1</near><far>9</far></clip></camera></sensor></link>
  <joint name="{name}_mount" type="fixed"><parent>base_link</parent><child>extra_{name}</child></joint>"""


@pytest.mark.parametrize(
    ('sensors', 'message'),
    [
        ([('deep', -0.1, DOWN, 'deep')], None),
        ([('deep', 0.3, DOWN, 'deep')], 'simulation.cameras.camera.depth: sits elsewhere than image'),
        ([('deep', -0.1, 1.5, 'deep')], 'simulation.cameras.camera.depth: sits elsewhere than image'),
        (
            [('deep', -0.1, DOWN, 'deep'), ('other', 0.3, DOWN, 'deep')],
            'simulation.cameras.camera.depth: extra_deep::deep and extra_other::other publish on the same Gazebo topic /deep',
        ),
        ([('deep', -0.1, DOWN, 'a/deep'), ('other', 0.3, DOWN, 'b/deep')], None),
        # Gazebo puts both calibrations on /camera_info.
        ([('deep', -0.1, DOWN, 'deep'), ('other', 0.3, DOWN, 'other')], 'give each a <topic> with a folder of its own'),
    ],
)
def test_depth_and_image_must_share_a_place_but_not_a_topic(two_eyes, tmp_path, sensors, message):
    sim, load, model = two_eyes
    extra = ''.join(DEPTH.format(name=name, x=x, pitch=pitch, topic=topic) for name, x, pitch, topic in sensors)
    model.write_text(TWO_EYES.replace('</model>', f'{extra}</model>'))
    data = load(
        simulation={'cameras': {'camera': {'image': 'belly::camera_link::camera', 'depth': 'deep'}}},
        cameras={'camera': {'depth': True}},
    )
    if message is None:
        sim.prepare(data, tmp_path / 'output')
        assert data['vehicle']['cameras']['camera']['gazebo']['depth_topic'] == f'/{sensors[0][3]}'
        return
    with pytest.raises(ValueError) as error:
        sim.prepare(data, tmp_path / 'output')
    assert message in str(error.value)


def test_a_calibration_topic_from_the_model_is_used(two_eyes, tmp_path):
    sim, load, model = two_eyes
    text = DEPTH.format(name='deep', x=-0.1, pitch=DOWN, topic='deep')
    text = text.replace('<camera>', '<camera><camera_info_topic>numbers</camera_info_topic>')
    model.write_text(TWO_EYES.replace('</model>', f'{text}</model>'))
    data = load(
        simulation={'cameras': {'camera': {'image': 'belly::camera_link::camera', 'depth': 'deep'}}},
        cameras={'camera': {'depth': True}},
    )
    sim.prepare(data, tmp_path / 'output')
    assert data['vehicle']['cameras']['camera']['gazebo']['depth_info_topic'] == '/numbers'


def test_gazebo_finds_the_parts_of_a_model_from_a_package(two_eyes, tmp_path):
    """In the package itself, in the platform's package and, as Gazebo does, in the world's package first."""
    sim, load, model = two_eyes
    folder = model.parents[1]
    mast = '<sdf version="1.9"><model name="mast"><link name="camera_link"><pose>0 0 {} 0 0 0</pose>{}</link></model></sdf>'
    sensor = '<sensor name="camera" type="camera"><camera><image><width>64</width><height>48</height></image></camera></sensor>'
    config = (model.parent / 'model.config').read_text().replace('two_eyes', 'mast')
    (folder / 'mast').mkdir()
    (folder / 'mast/model.config').write_text(config)
    (folder / 'mast/model.sdf').write_text(mast.format(0.5, sensor))
    text = TWO_EYES.replace('<uri>x500</uri>', '<uri>model://x500_depth_down</uri>')
    model.write_text(text.replace('<uri>model://mono_cam</uri><pose>0.2', '<uri>model://mast</uri><pose>0.2'))
    sim_cameras = {'camera': 'IMX214', 'front': 'nose::camera_link::camera'}
    data = load(simulation={'cameras': sim_cameras}, cameras={'camera': {}, 'front': {}})
    sim.prepare(data, tmp_path / 'one')
    first = data['vehicle']['cameras']['front']['extrinsics']['translation'][2]
    assert json.loads((tmp_path / 'one/resolved.json').read_text())['resource_paths'] == [str(folder)]

    worlds = tmp_path / 'my_worlds/gz'
    (worlds / 'models/mast').mkdir(parents=True)
    (worlds / 'models/mast/model.sdf').write_text(mast.format(1.5, sensor))
    (worlds / 'models/mast/model.config').write_text(config)
    (worlds / 'worlds/yard.sdf').write_text('<sdf version="1.9"><world name="yard"/></sdf>')
    data = load(simulation={'cameras': sim_cameras}, cameras={'camera': {}, 'front': {}}) | {
        'world': 'yard',
        'world_package': 'my_worlds',
    }
    sim.prepare(data, tmp_path / 'two')
    paths = json.loads((tmp_path / 'two/resolved.json').read_text())['resource_paths']
    assert paths == [str(worlds / 'models'), str(worlds / 'worlds'), str(folder)]
    assert data['vehicle']['cameras']['front']['extrinsics']['translation'][2] == pytest.approx(
        first + math.cos(0.3), abs=1e-6
    )


SENSOR = '<sensor name="camera" type="camera"><camera>{}</camera></sensor>'
SIZE = '<image><width>{}</width><height>48</height></image>'


def test_a_camera_in_an_unusual_place_gets_the_asked_image_size(two_eyes, tmp_path):
    """In a nested folder, with a file name of its own, beside unused sensors of the same name."""
    sim, load, model = two_eyes
    part = model.parents[1] / 'sensors/my_cam'
    part.mkdir(parents=True)
    (part / 'model.config').write_text(
        '<model><name>my_cam</name><version>1</version><sdf version="1.9"> cam.sdf </sdf></model>'
    )
    (part / 'cam.sdf').write_text(
        '<sdf version="1.9"><model name="my_cam">'
        f'<link name="camera_link">{SENSOR.format(SIZE.format(65))}</link>'
        f'<link name="spare_link">{SENSOR.format(SIZE.format(66))}</link><link name="bare_link">{SENSOR.format("")}</link>'
        '<joint name="a" type="fixed"><parent>camera_link</parent><child>spare_link</child></joint>'
        '<joint name="b" type="fixed"><parent>camera_link</parent><child>bare_link</child></joint></model></sdf>'
    )
    # SDFormat finds a file:// part itself, and ignores spaces and line breaks around a name.
    mast = tmp_path / 'mast'
    mast.mkdir()
    (mast / 'model.config').write_text('<model><name>mast</name><sdf version="1.9">model.sdf</sdf></model>')
    (mast / 'model.sdf').write_text('<sdf version="1.9"><model name="mast"><link name="mast_link"/></model></sdf>')
    model.write_text(
        TWO_EYES.replace('model://mono_cam<', 'model://sensors/my_cam<')
        .replace('<name>nose</name>', '<name>\n  nose\n</name>')
        .replace('</model>', f'<include><uri>file://{mast}</uri></include></model>')
    )
    small = {'graphics': {'camera_resolution': '360p'}}

    def widths(folder):
        tree = ET.parse(folder / 'models/sensors/my_cam/cam.sdf')
        return [link.findtext('.//image/width') for link in tree.iter('link')]

    data = load() | small
    sim.prepare(data, tmp_path / 'same')
    assert widths(tmp_path / 'same') == ['640', '66', None]
    # Both parts are the same file, so the second one must not undo the first.
    sim_cameras = {'camera': 'belly::camera_link::camera', 'front': 'nose::spare_link::camera'}
    sim.prepare(
        load(simulation={'cameras': sim_cameras}, cameras={'camera': {}, 'front': {}}) | small, tmp_path / 'other'
    )
    assert widths(tmp_path / 'other') == ['640', '640', None]


def test_a_camera_that_keeps_its_image_size_stops_the_start(two_eyes, tmp_path, monkeypatch):
    sim, load, _ = two_eyes
    monkeypatch.setattr(sim, 'edit_cameras', lambda *_: None)
    sim.prepare(load(), tmp_path / 'stock')
    with pytest.raises(ValueError, match=r'^vehicles/two_eyes.yaml: simulation.cameras.front.image: .* stays 1280x960'):
        sim.prepare(load() | {'graphics': {'camera_resolution': '360p'}}, tmp_path / 'output')


def test_only_the_cameras_of_the_file_get_another_image_size(two_eyes, tmp_path):
    sim, load, model = two_eyes
    extra = DEPTH.format(name='tail', x=-0.3, pitch=0, topic='tail/image').replace('depth_camera', 'camera')
    text = TWO_EYES.replace('</model>', f'{extra}</model>').replace('model://mono_cam<', 'model://mono_cam/model.sdf<')
    model.write_text(text)
    sim.prepare(load() | {'graphics': {'camera_resolution': '360p'}}, tmp_path / 'output')
    models = tmp_path / 'output/models'
    assert ET.parse(models / 'mono_cam/model.sdf').findtext('.//image/width') == '640'
    assert ET.parse(models / 'two_eyes/model.sdf').findtext('.//image/width') == '64'
    data = load(simulation={'cameras': {'camera': 'tail'}}, cameras={'camera': {}}) | {
        'graphics': {'camera_resolution': '360p'}
    }
    sim.prepare(data, tmp_path / 'other')
    assert ET.parse(tmp_path / 'other/models/two_eyes/model.sdf').findtext('.//image/width') == '640'
    model.write_text(text.replace('<image><width>64</width><height>48</height></image>', ''))
    with pytest.raises(ValueError, match=r'^vehicles/two_eyes.yaml: model: sensor tail has no <image> with a width'):
        sim.prepare(data, tmp_path / 'none')


def test_a_package_model_may_not_replace_a_part_of_px4(two_eyes, tmp_path):
    sim, load, model = two_eyes
    (model.parents[1] / 'mono_cam').mkdir()
    with pytest.raises(ValueError, match=r'package my_robots shadows stock PX4 model: .*mono_cam'):
        sim.prepare(load(), tmp_path / 'output')


@pytest.fixture
def look(tmp_path):
    """Hang a prepared vehicle in its world, start Gazebo and the real bridge, and return the first messages."""
    processes = []

    def run(data, pose, targets=''):
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CameraInfo, Image

        output = tmp_path / 'output'
        world = output / f'worlds/{data["world"]}.sdf'
        model = data['vehicle']['simulation']['model']
        tree = ET.parse(world)
        hung = f'<include><uri>model://{model}</uri><name>{model}_0</name><static>true</static><pose>{pose}</pose></include>'
        for element in ET.fromstring(f'<all>{hung}{targets}</all>'):
            tree.getroot().find('world').append(element)
        tree.write(world)
        stock = '/opt/px4/Tools/simulation/gz'
        paths = [
            output / 'models',
            *json.loads((output / 'resolved.json').read_text())['resource_paths'],
            f'{stock}/models',
        ]
        domain = 60 + os.getpid() % 40
        env = os.environ | {
            'GZ_PARTITION': uuid.uuid4().hex,
            'GZ_SIM_RESOURCE_PATH': ':'.join(map(str, paths)),
            'GZ_SIM_SERVER_CONFIG_PATH': f'{stock}/server.config',
            'HOME': str(tmp_path),
            'ROS_DOMAIN_ID': str(domain),
        }
        bridge = [
            sys.executable,
            ROOT / 'tools/bridge.py',
            output / 'resolved.json',
            '--output',
            tmp_path / 'bridge.yaml',
        ]
        gazebo = ['gz', 'sim', '--render-engine', 'ogre2', '-r', '-s', '--headless-rendering', world]
        with (tmp_path / 'log').open('w') as log:
            for command in (gazebo, bridge):
                processes.append(subprocess.Popen(command, env=env, stdout=log, stderr=log, start_new_session=True))
        context = rclpy.Context()
        rclpy.init(context=context, domain_id=domain)
        node = rclpy.create_node('look', context=context)
        executor = rclpy.executors.SingleThreadedExecutor(context=context)
        executor.add_node(node)
        wanted, seen = {}, {}
        for camera in data['vehicle']['cameras'].values():
            for field, topic in camera.items():
                if field.endswith('_topic'):
                    wanted[topic] = CameraInfo if field.endswith('info_topic') else Image
        for topic, kind in wanted.items():
            node.create_subscription(kind, topic, lambda m, t=topic: seen.setdefault(t, m), qos_profile_sensor_data)
        try:
            deadline = time.monotonic() + 40
            while set(seen) != set(wanted):
                assert time.monotonic() < deadline, f'only {sorted(seen)}\n{(tmp_path / "log").read_text()[-3000:]}'
                executor.spin_once(timeout_sec=0.2)
        finally:
            node.destroy_node()
            context.shutdown()
        return seen

    yield run
    for process in processes:
        os.killpg(process.pid, signal.SIGKILL)
        process.wait()


def _turn(x, y, z, w):
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def test_two_cameras_see_what_their_position_says(two_eyes, look, tmp_path):
    """A red and a green ball have to appear where the recorded positions of the cameras put them."""
    sim, load, _ = two_eyes
    data = load() | {'graphics': {'camera_resolution': '360p'}}
    sim.prepare(data, tmp_path / 'output')
    place, heading = np.array([1.0, 2.0, 3.0]), 0.5
    # Seen from the vehicle's model origin, which is 0.24 m below its base_link.
    balls = {'front': (0, np.array([3.2, 0.45, -0.5])), 'camera': (1, np.array([0.2, -0.25, -1.9]))}
    around = np.array(
        [[math.cos(heading), -math.sin(heading), 0], [math.sin(heading), math.cos(heading), 0], [0, 0, 1]]
    )
    shapes = ''
    for name, (channel, ball) in balls.items():
        color = ' '.join('1' if i == channel else '0' for i in range(3))
        material = f'<ambient>{color} 1</ambient><diffuse>{color} 1</diffuse><emissive>{color} 1</emissive>'
        shapes += (
            f'<model name="ball_{name}"><static>true</static><pose>{" ".join(map(str, place + around @ ball))} 0 0 0</pose>'
            f'<link name="l"><visual name="v"><cast_shadows>false</cast_shadows><geometry><sphere><radius>0.04</radius>'
            f'</sphere></geometry><material>{material}</material></visual></link></model>'
        )
    seen = look(data, f'{" ".join(map(str, place))} 0 0 {heading}', shapes)
    assert set(seen) == {'/camera/image_raw', '/camera/camera_info', '/front/image_raw', '/front/camera_info'}
    for name, (channel, ball) in balls.items():
        image, info = seen[f'/{name}/image_raw'], seen[f'/{name}/camera_info']
        assert image.header.frame_id == info.header.frame_id == f'{name}_optical_frame'
        assert (image.width, image.height) == (info.width, info.height) == (640, 360)
        mount = data['vehicle']['cameras'][name]['extrinsics']
        x, y, z = _turn(*mount['rotation_xyzw']).T @ (ball - [0, 0, 0.24] - mount['translation'])
        expected = (info.k[0] * x / z + info.k[2], info.k[4] * y / z + info.k[5])
        pixels = np.frombuffer(image.data, np.uint8).reshape(image.height, image.width, 3).astype(int)
        rest = np.delete(pixels, channel, axis=2).max(axis=2)
        rows, columns = np.nonzero(pixels[:, :, channel] > rest + 80)
        assert len(rows) > 5, f'{name} does not see its ball'
        assert (columns.mean(), rows.mean()) == pytest.approx(expected, abs=1.5), name


def test_the_downward_depth_camera_measures_the_height_above_ground_and_above_a_box(look, tmp_path):
    box = {'name': 'box', 'position_enu_m': [0, 0], 'height_m': 0.6, 'yaw_rad': 0, 'pad_size_m': 1.0}
    data = _synthetic_scenario(vehicle=resolver.load_vehicle('x500_depth_down'))
    data |= {'arena': {'name': 'field', 'objects': [box]}, 'spawn_pose_enu': [0, 0, 0, 0, 0, 0]}
    module('prepare_sim').prepare(data, tmp_path / 'output')
    seen = look(data, '0 0 3 0 0 0')
    image = seen['/camera/depth/image_raw']
    assert image.encoding == '32FC1' and image.header.frame_id == 'camera_optical_frame'
    depth = np.frombuffer(image.data, np.float32).reshape(image.height, image.width)
    camera = 3 + 0.24 + data['vehicle']['cameras']['camera']['extrinsics']['translation'][2]
    middle = image.height // 2, image.width // 2
    assert depth[middle] == pytest.approx(camera - 0.6, abs=0.01)
    assert depth[middle[0], 20] == pytest.approx(camera, abs=0.01)


@pytest.mark.parametrize('angles', [[0, 0, 0], [0, 90, 0], [-21, 17, 35]])
def test_mount_moves_only_one_of_two_instances_and_tf_follows_it(two_eyes, tmp_path, angles):
    sim, load, model = two_eyes
    data = load()
    data['vehicle']['cameras']['camera']['mount'] = {'position_m': [0.25, 0.03, -0.14], 'rpy_deg': angles}
    data['graphics']['camera_resolution'] = '360p'
    sim.prepare(data, tmp_path / 'output')
    # Read the actual generated model again, with no settings or recorded transforms.
    original = load()['vehicle']
    models = tmp_path / 'output/models'
    sim.locate_cameras(original, 'default', models / 'two_eyes', [models, Path('/opt/px4/Tools/simulation/gz/models')])
    for name, camera in original['cameras'].items():
        assert camera['extrinsics'] == data['vehicle']['cameras'][name]['extrinsics']
    assert original['cameras']['front']['extrinsics']['translation'] == pytest.approx([0.2, 0.05, 0.01])
    pose = original['cameras']['camera']['extrinsics']
    assert pose['translation'] == pytest.approx([0.25, 0.03, -0.14])
    expected = _turn(*sim.quaternion_from_rpy(*map(math.radians, angles))) @ _turn(*FORWARD)
    assert _turn(*pose['rotation_xyzw']) == pytest.approx(expected, abs=1e-8)
    # A drone has no model to read, and must come to the same place.
    on_drone = resolver.optical_frame_pose(data['vehicle']['cameras']['camera']['mount'])
    assert on_drone['translation'] == pytest.approx(pose['translation'])
    assert _turn(*on_drone['rotation_xyzw']) == pytest.approx(expected, abs=1e-8)
    assert model.read_text() == TWO_EYES


def test_mount_moves_both_sensors_of_the_depth_camera(tmp_path):
    sim = module('prepare_sim')
    data = _synthetic_scenario(vehicle=resolver.load_vehicle('x500_depth_down'))
    camera = data['vehicle']['cameras']['camera']
    camera['mount'] = {'position_m': [0.25, 0, -0.14], 'rpy_deg': [0, 0, 0]}
    sim.prepare(data, tmp_path)
    assert camera['extrinsics']['translation'] == pytest.approx([0.25, 0, -0.14])
    assert abs(np.dot(camera['extrinsics']['rotation_xyzw'], FORWARD)) == pytest.approx(1)


def test_a_mount_the_model_did_not_accept_stops_startup(two_eyes, tmp_path, monkeypatch):
    sim, load, _ = two_eyes
    data = load()
    data['vehicle']['cameras']['front']['mount'] = {'position_m': [0.2, 0.05, 0.01], 'rpy_deg': [0, 0, 0]}
    monkeypatch.setattr(sim, 'edit_cameras', lambda *_: None)
    with pytest.raises(ValueError, match=r'vehicles/two_eyes.yaml: cameras.front.mount: .* did not move'):
        sim.prepare(data, tmp_path / 'output')


def test_mounted_cameras_see_their_markers_at_the_projected_pixels(two_eyes, look, tmp_path):
    import cv2

    sim, load, _ = two_eyes
    data = load()
    cameras = data['vehicle']['cameras']
    cameras['camera']['mount'] = {'position_m': [0.25, 0, -0.14], 'rpy_deg': [0, 90, 0]}
    cameras['front']['mount'] = {'position_m': [0.2, 0, 0], 'rpy_deg': [0, 0, 0]}
    output = tmp_path / 'output'
    world = sim.prepare(data, output)
    tree = ET.parse(world)
    # Parallel to the image planes, so the centre is the mean of the four corners.
    markers = {'camera': (7, [0.55, 0.2, 0.001], 0), 'front': (8, [3, 0.5, 2.7], -math.pi / 2)}
    for name, (number, point, pitch) in markers.items():
        marker = {'dictionary': 'DICT_4X4_50', 'id': number, 'size_m': 0.5}
        sim.add_model(tree.find('world'), output / 'models', f'mark_{name}', marker, [*point, 0, pitch, 0])
    tree.write(world)
    seen = look(data, '0 0 2 0 0 0')
    detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50))
    for name, (number, point, _) in markers.items():
        image, info = seen[f'/{name}/image_raw'], seen[f'/{name}/camera_info']
        pixels = np.frombuffer(image.data, np.uint8).reshape(image.height, image.width, 3)
        corners, ids, _ = detector.detectMarkers(pixels)
        assert ids is not None and ids.flatten().tolist() == [number], name
        mount = cameras[name]['extrinsics']
        ray = np.array(point) - [0, 0, 2.24] - mount['translation']
        x, y, z = _turn(*mount['rotation_xyzw']).T @ ray
        expected = (info.k[0] * x / z + info.k[2], info.k[4] * y / z + info.k[5])
        assert corners[0].mean(axis=(0, 1)) == pytest.approx(expected, abs=1.5), name


def test_mount_replaces_a_sensor_pose_relative_to_another_frame(two_eyes, tmp_path):
    sim, load, model = two_eyes
    part = tmp_path / 'separate'
    part.mkdir()
    (part / 'lens.stl').touch()
    (part / 'model.config').touch()
    sensor = SENSOR.format(SIZE.format(64)).replace('<camera>', '<pose relative_to="origin">1 2 0 0 0 0</pose><camera>')
    (part / 'model.sdf').write_text(
        '<sdf version="1.9"><model name="separate"><frame name="origin"><pose>1 0 0 0 0 0</pose></frame>'
        f'<link name="camera_link"><pose>0 0 0.5 0 0 0</pose>{sensor}</link></model></sdf>'
    )
    model.write_text(TWO_EYES.replace('model://mono_cam', f'file://{part}/model.sdf', 1))
    data = load()
    camera = data['vehicle']['cameras']['front']
    camera['mount'] = {'position_m': [0.3, 0, -0.08], 'rpy_deg': [0, 0, 0]}
    sim.prepare(data, tmp_path / 'output')
    assert camera['extrinsics']['translation'] == pytest.approx([0.3, 0, -0.08])
    assert len(list((tmp_path / 'output/models').glob('camera_*/lens.stl'))) == 1, 'the files of the part stay behind'


def test_mount_takes_a_loose_file_without_the_folder_around_it(two_eyes, tmp_path):
    # Here that folder also holds the output: copying it would never end.
    sim, load, model = two_eyes
    (tmp_path / 'loose.sdf').write_text(
        '<sdf version="1.9"><model name="loose"><link name="camera_link">'
        f'{SENSOR.format(SIZE.format(64))}</link></model></sdf>'
    )
    (tmp_path / 'private.txt').touch()
    model.write_text(TWO_EYES.replace('model://mono_cam', f'file://{tmp_path}/loose.sdf', 1))
    data = load()
    data['vehicle']['cameras']['front']['mount'] = {'position_m': [0.3, 0, -0.08], 'rpy_deg': [0, 0, 0]}
    sim.prepare(data, tmp_path / 'output')
    assert data['vehicle']['cameras']['front']['extrinsics']['translation'] == pytest.approx([0.3, 0, -0.08])
    assert not list((tmp_path / 'output/models').glob('camera_*/private.txt'))


FISHEYE = EYE_LINK.replace('type="camera"', 'type="wideanglecamera"').replace(
    '<camera/>',
    '<camera><horizontal_fov>1.8</horizontal_fov><image><width>640</width><height>480</height></image>'
    '<lens><type>equidistant</type><scale_to_hfov>true</scale_to_hfov></lens></camera>',
)


def test_only_the_wide_angle_sensor_needs_corrected_calibration(two_eyes, tmp_path):
    sim, load, model = two_eyes
    model.write_text(TWO_EYES.replace('</model>', f'{FISHEYE}</model>'))
    data = load(
        simulation={'cameras': {'camera': 'belly::camera_link::camera', 'front': 'eye'}},
        cameras={'camera': {}, 'front': {}},
    )
    data['graphics']['camera_resolution'] = '720p'
    sim.prepare(data, tmp_path / 'output')
    cameras = data['vehicle']['cameras']
    assert 'equidistant_hfov_rad' not in cameras['camera']
    assert cameras['front']['equidistant_hfov_rad'] == pytest.approx(1.8)
    assert cameras['front']['gazebo'] == {'image_topic': '/eye/image', 'info_topic': '/eye/camera_info'}


@pytest.mark.parametrize(
    ('old', 'new', 'message'),
    [
        ('equidistant', 'stereographic', 'equidistant'),
        ('>true<', '>false<', 'scale_to_hfov'),
        ('1.8', '4', 'horizontal_fov'),
        ('</camera>', '<distortion><k1>0.1</k1></distortion></camera>', 'distortion'),
        ('</lens>', '<intrinsics><fx>500</fx></intrinsics></lens>', 'intrinsics'),
        ('</lens>', '<projection><p_fx>500</p_fx></projection></lens>', 'projection'),
    ],
)
def test_unknown_wide_angle_calibration_is_refused_before_start(two_eyes, tmp_path, old, new, message):
    sim, load, model = two_eyes
    sensor = FISHEYE.replace(old, new)
    model.write_text(TWO_EYES.replace('</model>', f'{sensor}</model>'))
    data = load(simulation={'cameras': {'front': 'eye'}}, cameras={'front': {}})
    with pytest.raises(ValueError, match=rf'simulation.cameras.front.image: wideanglecamera.*{message}'):
        sim.prepare(data, tmp_path / 'output')


def test_camera_rate_override_survives_a_mount_edit(two_eyes, tmp_path):
    sim, load, model = two_eyes
    text = TWO_EYES.replace('<sdf ', '<sdf xmlns:experimental="http://sdformat.org/schemas/experimental" ')
    override = (
        '<experimental:params><sensor element_id="camera_link::camera" action="modify">'
        '<update_rate>6.25</update_rate></sensor></experimental:params>'
    )
    model.write_text(text.replace('<name>nose</name>', f'<name>nose</name>{override}'))
    data = load()
    data['vehicle']['cameras']['front']['mount'] = {'position_m': [0.2, 0, 0], 'rpy_deg': [0, 0, 0]}
    sim.prepare(data, tmp_path / 'output')
    models = tmp_path / 'output/models'
    _root, prepared = sim.load_model(models / 'two_eyes', [models, Path('/opt/px4/Tools/simulation/gz/models')])
    sensors = {name: sensor for name, _, sensor, _ in sim.model_sensors(prepared)}
    assert sensors['nose::camera_link::camera'].update_rate() == 6.25
    assert sensors['belly::camera_link::camera'].update_rate() == 30
