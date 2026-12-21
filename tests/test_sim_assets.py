import importlib.util
import json
import xml.etree.ElementTree as ET
from pathlib import Path

import cv2
import numpy as np
import pytest

import yamlio

pytestmark = pytest.mark.sim

ROOT = Path(__file__).resolve().parents[1]


def module(name):
    spec = importlib.util.spec_from_file_location(name, ROOT / 'tools' / f'{name}.py')
    value = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(value)
    return value


def _sim_scenario(name, camera_resolution=None):
    data = yamlio.load_unique((ROOT / 'scenarios' / f'{name}.yaml').read_text())
    # The sim image has no core mission resources. Supply the resolved fields
    # used by these fixtures without loading the mission or camera packages.
    data['world_package'] = 'reference_sim'
    data['rviz_config'] = {'package': 'reference_bringup', 'name': 'camera'}
    data['evaluation'] = module('scenario').resolve_evaluation(data['evaluation'], aruco=True)
    if camera_resolution is not None:
        data.setdefault('graphics', {})['camera_resolution'] = camera_resolution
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
    data = _sim_scenario('aruco_inspection')
    data.update(world='yard', world_package='training', rviz_config={'package': 'training', 'name': 'pad'})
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


def test_named_aruco_target_must_load_generated_marker(custom_scene, tmp_path):
    sim, data, share = custom_scene
    path = share / 'gz/worlds/yard.sdf'
    path.write_text(path.read_text().replace('<name>pad</name>', '<name>reference_marker</name>'))
    with pytest.raises(ValueError, match='invalid evaluation model URI for reference_marker'):
        sim.prepare(data, tmp_path / 'output')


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


def test_missing_aruco_target_rejected_before_distractors(custom_scene, tmp_path):
    sim, data, _ = custom_scene
    with pytest.raises(ValueError, match='reference_marker'):
        sim.prepare(data, tmp_path / 'output')
    data['evaluation'].update(expect_target=False, targets=[])
    world = sim.prepare(data, tmp_path / 'output')
    included = [item.findtext('name') for item in ET.parse(world).findall('world/include')]
    assert included == ['pad', 'reference_distractor_0']


def test_negative_control_rejects_reference_marker_and_target_distractor_collision(custom_scene, tmp_path):
    sim, data, share = custom_scene
    # Marker world contains reference_marker -> must be rejected when expect_target is false.
    marker_neg = _sim_scenario('aruco_inspection')
    marker_neg['evaluation'] = {'ground_truth': True, 'expect_target': False, 'targets': []}
    with pytest.raises(ValueError, match='must not include reference_marker'):
        sim.prepare(marker_neg, tmp_path / 'bad_world')

    # Unnamed model://reference_marker include and inline <model name="reference_marker"> must also be rejected.
    for variant, snippet in (
        ('unnamed_uri', '<include><uri>model://reference_marker</uri></include>'),
        ('inline_model', '<model name="reference_marker"/>'),
    ):
        (share / 'gz/worlds/yard.sdf').write_text(f'<sdf version="1.9"><world name="yard">{snippet}</world></sdf>')
        bad = dict(data, evaluation={'ground_truth': True, 'expect_target': False, 'targets': []})
        with pytest.raises(ValueError, match='must not include reference_marker'):
            sim.prepare(bad, tmp_path / variant)

    # Absent scenario uses stock marker-free default world with only distractor ID 8.
    absent = yamlio.load_unique((ROOT / 'scenarios/aruco_absent.yaml').read_text())
    absent['world_package'] = None
    absent['rviz_config'] = {'package': 'reference_bringup', 'name': 'camera'}
    absent['evaluation'] = module('scenario').resolve_evaluation(absent['evaluation'], aruco=True)
    world = sim.prepare(absent, tmp_path / 'absent_ok')
    included = [item.findtext('name') for item in ET.parse(world).findall('world/include')]
    assert included == ['reference_distractor_0']
    assert 'reference_marker' not in included

    # Distractor colliding with perception (dictionary, target_id) must be rejected.
    colliding = yamlio.load_unique((ROOT / 'scenarios/aruco_absent.yaml').read_text())
    colliding['world_package'] = None
    colliding['rviz_config'] = {'package': 'reference_bringup', 'name': 'camera'}
    colliding['evaluation'] = module('scenario').resolve_evaluation(colliding['evaluation'], aruco=True)
    colliding['distractors'][0]['id'] = colliding['perception']['target_id']
    with pytest.raises(ValueError, match='must not match perception target identity'):
        sim.prepare(colliding, tmp_path / 'bad_distractor')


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


def test_asset_dictionary_id_and_coded_size():
    asset = ROOT / 'src/reference_sim/gz/models/reference_marker/materials/textures/marker.png'
    image = cv2.imread(str(asset), cv2.IMREAD_GRAYSCALE)
    detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50))
    corners, ids, _ = detector.detectMarkers(image)
    assert ids.flatten().tolist() == [7]
    assert image.shape == (1000, 1000)
    assert abs(np.linalg.norm(corners[0][0][1] - corners[0][0][0]) - 799) < 2


def test_generated_assets_preserve_stock_flight_and_distinguish_marker_identities(tmp_path):
    upstream = Path('/opt/px4/Tools/simulation/gz')
    assert upstream.is_dir(), 'desktop tests require pinned simulator assets (use -m core without PX4)'
    data = _sim_scenario('aruco_front_inspection', camera_resolution='360p')
    world = module('prepare_sim').prepare(data, tmp_path)
    tree = ET.parse(world)
    target = next(i for i in tree.findall('.//include') if i.findtext('name') == 'reference_marker')
    assert list(map(float, target.findtext('pose').split()))[:3] == [1.0, 2.0, 0.001]
    detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50))
    for name, expected in [('reference_marker', 7), ('reference_distractor_0', 8)]:
        uri = ET.parse(tmp_path / 'models' / name / 'model.sdf').findtext('.//albedo_map')
        texture = Path(uri).name
        assert texture == ('marker.png' if expected == 7 else 'reference_distractor_0.png')
        image = cv2.imread(str(tmp_path / 'models' / name / 'materials/textures' / texture), cv2.IMREAD_GRAYSCALE)
        assert detector.detectMarkers(image)[1].flatten().tolist() == [expected]
    # Evaluation can add a pose publisher; it must not alter active flight dynamics.
    original = ET.parse(upstream / 'models/x500_mono_cam/model.sdf')
    generated = ET.parse(tmp_path / 'models/x500_mono_cam/model.sdf')
    for tag in ('inertial', 'collision', 'joint', 'sensor'):
        assert [ET.tostring(e) for e in original.findall(f'.//{tag}')] == [
            ET.tostring(e) for e in generated.findall(f'.//{tag}')
        ]
    stock_camera = ET.parse(upstream / 'models/mono_cam/model.sdf').find('.//sensor')
    camera = ET.parse(tmp_path / 'models/mono_cam/model.sdf').find('.//sensor')
    assert camera.findtext('camera/image/width') == '640'
    assert camera.findtext('camera/image/height') == '360'
    assert camera.findtext('update_rate') == stock_camera.findtext('update_rate')
    assert camera.findtext('pose') == stock_camera.findtext('pose')


@pytest.mark.parametrize(
    'scenario,target,distractor',
    [
        ('aruco_front_inspection', (1.0, 2.0, 0.001, 0.0, 0.0, 0.0), (1.8, 2.0, 0.001, 0.0, 0.0, 0.0)),
        ('aruco_inspection', (0.0, 0.0, 0.001, 0.0, 0.0, 0.0), (0.7, 0.0, 0.001, 0.0, 0.0, 0.3)),
    ],
)
def test_gazebo_fixture_world_poses(tmp_path, scenario, target, distractor):
    import os
    import signal
    import subprocess
    import uuid

    data = _sim_scenario(scenario)
    world = module('prepare_sim').prepare(data, tmp_path)
    # A paused, isolated server avoids shared topics with tools/demo test.
    env = dict(
        os.environ, GZ_PARTITION=uuid.uuid4().hex, GZ_SIM_RESOURCE_PATH=str(tmp_path / 'models'), HOME=str(tmp_path)
    )
    server = subprocess.Popen(['gz', 'sim', '-s', str(world)], env=env, start_new_session=True)
    try:
        for name, expected in [('reference_marker', target), ('reference_distractor_0', distractor)]:
            out = subprocess.check_output(['gz', 'model', '-m', name, '-p'], env=env, text=True, timeout=15)
            assert f'Name: {name}' in out, out
            xyz, rpy = out.strip().splitlines()[-2:]
            pose = [float(n) for line in (xyz, rpy) for n in line.strip(' []').split()]
            assert pose == pytest.approx(expected, abs=1e-6)
    finally:
        if server.poll() is None:
            os.killpg(server.pid, signal.SIGINT)
            try:
                server.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(server.pid, signal.SIGKILL)
                server.wait()


def test_check_cli_keeps_live_assets_untouched(tmp_path):
    import subprocess
    import sys

    def snapshot():
        assets = Path('/tmp/reference-assets')
        return {path: path.stat().st_mtime_ns for path in [assets, *assets.rglob('*')] if path.exists()}

    scenario = tmp_path / 'scenario.json.tmp'
    data = _sim_scenario('aruco_inspection')
    scenario.write_text(json.dumps(data))
    command = [sys.executable, ROOT / 'tools/prepare_sim.py', '--check', scenario]
    before = snapshot()
    result = subprocess.run(command, capture_output=True, text=True)
    assert result.returncode == 0, result.stderr
    data.update(world='default', world_package=None)
    scenario.write_text(json.dumps(data))
    result = subprocess.run(command, capture_output=True, text=True)
    assert result.returncode != 0 and 'reference_marker' in result.stderr
    assert snapshot() == before


def test_inspect_launch_uses_selected_rviz_config(custom_scene, tmp_path, monkeypatch):
    from unittest.mock import Mock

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
