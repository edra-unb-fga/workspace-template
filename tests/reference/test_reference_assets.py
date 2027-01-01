"""Reference marker, distractor, and ArUco Gazebo asset tests."""

import importlib.util
import json
import os
import signal
import subprocess
import time
import uuid
import xml.etree.ElementTree as ET
from pathlib import Path

import cv2
import numpy as np
import pytest

import edra_pytest
import yamlio

pytestmark = pytest.mark.sim

ROOT = edra_pytest.repo_root()


def _module(name):
    spec = importlib.util.spec_from_file_location(name, ROOT / 'tools' / f'{name}.py')
    value = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(value)
    return value


def _sim_scenario(name, camera_resolution=None):
    data = yamlio.load_unique((ROOT / 'scenarios' / f'{name}.yaml').read_text())
    # The sim image has no core mission resources. Supply the resolved fields
    # used by these fixtures without loading the mission or camera packages.
    data['world_package'] = 'reference_sim'
    data['vehicle'] = _module('scenario').load_vehicle(data['vehicle'])
    data['rviz_config'] = {'package': 'reference_bringup', 'name': 'mission'}
    data['evaluation'] = _module('scenario').resolve_evaluation(data['evaluation'], aruco=True)
    if camera_resolution is not None:
        data.setdefault('graphics', {})['camera_resolution'] = camera_resolution
    return data


@pytest.fixture
def custom_aruco_scene(tmp_path, monkeypatch):
    sim = _module('prepare_sim')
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


def test_named_aruco_target_must_load_generated_marker(custom_aruco_scene, tmp_path):
    sim, data, share = custom_aruco_scene
    path = share / 'gz/worlds/yard.sdf'
    path.write_text(path.read_text().replace('<name>pad</name>', '<name>reference_marker</name>'))
    with pytest.raises(ValueError, match='invalid evaluation model URI for reference_marker'):
        sim.prepare(data, tmp_path / 'output')


def test_missing_aruco_target_rejected_before_distractors(custom_aruco_scene, tmp_path):
    sim, data, _ = custom_aruco_scene
    with pytest.raises(ValueError, match='reference_marker'):
        sim.prepare(data, tmp_path / 'output')
    data['evaluation'].update(expect_target=False, targets=[])
    world = sim.prepare(data, tmp_path / 'output')
    included = [item.findtext('name') for item in ET.parse(world).findall('world/include')]
    assert included == ['pad', 'reference_distractor_0']


def test_negative_control_rejects_reference_marker_and_target_distractor_collision(custom_aruco_scene, tmp_path):
    sim, data, share = custom_aruco_scene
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
    absent['vehicle'] = _module('scenario').load_vehicle(absent['vehicle'])
    absent['rviz_config'] = {'package': 'reference_bringup', 'name': 'mission'}
    absent['evaluation'] = _module('scenario').resolve_evaluation(absent['evaluation'], aruco=True)
    world = sim.prepare(absent, tmp_path / 'absent_ok')
    included = [item.findtext('name') for item in ET.parse(world).findall('world/include')]
    assert included == ['reference_distractor_0']
    assert 'reference_marker' not in included

    # Distractor colliding with perception (dictionary, target_id) must be rejected.
    colliding = yamlio.load_unique((ROOT / 'scenarios/aruco_absent.yaml').read_text())
    colliding['world_package'] = None
    colliding['vehicle'] = absent['vehicle']
    colliding['rviz_config'] = {'package': 'reference_bringup', 'name': 'mission'}
    colliding['evaluation'] = _module('scenario').resolve_evaluation(colliding['evaluation'], aruco=True)
    colliding['distractors'][0]['id'] = colliding['perception']['target_id']
    with pytest.raises(ValueError, match='must not match perception target identity'):
        sim.prepare(colliding, tmp_path / 'bad_distractor')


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
    world = _module('prepare_sim').prepare(data, tmp_path)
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
    data = _sim_scenario(scenario)
    world = _module('prepare_sim').prepare(data, tmp_path)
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


def test_check_cli_keeps_live_reference_assets_untouched(tmp_path):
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


def _place_marker(share, include_body='', snippet=None):
    if snippet is None:
        snippet = (
            '<include><name>reference_marker</name><uri>model://reference_marker</uri>' + include_body + '</include>'
        )
    (share / 'gz/worlds/yard.sdf').write_text(f'<sdf version="1.9"><world name="yard">{snippet}</world></sdf>')


def _marker_pose_element(world):
    include = next(i for i in ET.parse(world).findall('world/include') if i.findtext('name') == 'reference_marker')
    return include.find('pose')


def _rpy_matrix(roll, pitch, yaw):
    """SDF's roll, pitch, yaw: rotations about the fixed X, Y and Z axes in that order."""

    def about(axis, angle):
        c, s = np.cos(angle), np.sin(angle)
        i, j = [(1, 2), (2, 0), (0, 1)][axis]
        matrix = np.eye(3)
        matrix[i, i] = matrix[j, j] = c
        matrix[i, j], matrix[j, i] = -s, s
        return matrix

    return about(2, yaw) @ about(1, pitch) @ about(0, roll)


def _quaternion_matrix(q):
    x, y, z, w = np.asarray(q, dtype=float) / np.linalg.norm(q)
    v = np.array([x, y, z])
    cross = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return (w * w - v @ v) * np.eye(3) + 2 * np.outer(v, v) + 2 * w * cross


@pytest.mark.parametrize(
    'pose,translation,rotation',
    [
        ('<pose>6 3 1.5 0.2 -0.4 0.7</pose>', [6, 3, 1.5], _rpy_matrix(0.2, -0.4, 0.7)),
        ('<pose degrees="true">6 3 1.5 0 90 0</pose>', [6, 3, 1.5], _rpy_matrix(0, np.pi / 2, 0)),
        ('<pose rotation_format="quat_xyzw">6 3 1.5 0 0 2 2</pose>', [6, 3, 1.5], _rpy_matrix(0, 0, np.pi / 2)),
        # Gimbal lock: roll, pitch and yaw cannot carry this orientation back and forth.
        (
            '<pose rotation_format="quat_xyzw">6 3 1.5 -0.5 0.5 0.5 0.5</pose>',
            [6, 3, 1.5],
            _quaternion_matrix([-0.5, 0.5, 0.5, 0.5]),
        ),
        ('<pose/>', [0, 0, 0], np.eye(3)),
        ('', [0, 0, 0], np.eye(3)),
    ],
)
def test_marker_placed_by_an_external_world_stays_and_is_recorded(
    custom_aruco_scene, tmp_path, pose, translation, rotation
):
    sim, data, share = custom_aruco_scene
    _place_marker(share, pose)
    original = _marker_pose_element(share / 'gz/worlds/yard.sdf')
    data.update(marker={'dictionary': 'DICT_4X4_50', 'id': 7, 'size_m': 0.5}, spawn_pose_enu=[10, -4, 0.5, 0, 0, 0])
    world = sim.prepare(data, tmp_path / 'output')
    recorded = data['marker']['world_pose_enu']
    assert recorded['translation'] == pytest.approx(translation)
    assert _quaternion_matrix(recorded['rotation_xyzw']) == pytest.approx(rotation, abs=1e-6)
    written = _marker_pose_element(world)
    assert (original is None and written is None) or (
        written.text == original.text and written.attrib == original.attrib
    )
    resolved = json.loads((tmp_path / 'output/resolved.json').read_text())
    assert resolved['scenario']['marker']['world_pose_enu'] == recorded


@pytest.mark.parametrize(
    'marker,expected',
    [
        ({'offset_enu_m': [1, 2, 0.5]}, [11, -2, 1.0, 0, 0, 0]),
        ({'offset_enu_m': [1, 2, 0.5], 'yaw_rad': 0.4}, [11, -2, 1.0, 0, 0, 0.4]),
        ({'yaw_rad': 0.4}, [6, 3, 1.5, 0, 0, 0.4]),
    ],
)
def test_scenario_placement_moves_an_external_marker(custom_aruco_scene, tmp_path, marker, expected):
    sim, data, share = custom_aruco_scene
    _place_marker(share, '<pose degrees="true">6 3 1.5 0 0 90</pose>')
    data.update(marker={'dictionary': 'DICT_4X4_50', 'id': 7, 'size_m': 0.5, **marker})
    data['spawn_pose_enu'] = [10, -4, 0.5, 0, 0, 0]
    element = _marker_pose_element(sim.prepare(data, tmp_path / 'output'))
    assert element.attrib == {}
    assert [float(item) for item in element.text.split()] == pytest.approx(expected)
    recorded = data['marker']['world_pose_enu']
    assert recorded['translation'] == pytest.approx(expected[:3])
    assert _quaternion_matrix(recorded['rotation_xyzw']) == pytest.approx(_rpy_matrix(*expected[3:]))


def test_yaw_alone_does_not_flatten_a_tilted_marker(custom_aruco_scene, tmp_path):
    sim, data, share = custom_aruco_scene
    _place_marker(share, '<pose degrees="true">6 3 1.5 0 90 0</pose>')
    data.update(marker={'dictionary': 'DICT_4X4_50', 'id': 7, 'size_m': 0.5, 'yaw_rad': 0.4})
    with pytest.raises(ValueError, match=r'marker\.yaw_rad: .*tilts reference_marker'):
        sim.prepare(data, tmp_path / 'output')


@pytest.mark.parametrize('pose', ['<pose relative_to="pad">1 0 0 0 0 0</pose>', '<pose relative_to="pad"/>'])
def test_marker_pose_in_another_frame_is_refused(custom_aruco_scene, tmp_path, pose):
    sim, data, share = custom_aruco_scene
    _place_marker(share, pose)
    data.update(marker={'dictionary': 'DICT_4X4_50', 'id': 7, 'size_m': 0.5})
    with pytest.raises(ValueError, match='relative to the world'):
        sim.prepare(data, tmp_path / 'output')


def test_configured_marker_needs_a_world_that_places_one(custom_aruco_scene, tmp_path, capsys):
    sim, data, share = custom_aruco_scene
    scenario = tmp_path / 'scenario.json.tmp'
    data.update(evaluation={'ground_truth': False}, distractors=[])
    data['marker'] = {'dictionary': 'DICT_4X4_50', 'id': 7, 'size_m': 0.5, 'required': True}
    scenario.write_text(json.dumps(data))
    with pytest.raises(SystemExit) as failure:
        sim.main(['--check', str(scenario)])
    error = capsys.readouterr().err
    assert failure.value.code == 1 and error.count('\n') == 1
    assert 'scenarios/aruco_inspection.yaml: marker: world yard has no <include> named reference_marker' in error

    # A default marker nobody configured is not an error, and no position is claimed for it.
    del data['marker']['required']
    scenario.write_text(json.dumps(data))
    sim.main(['--check', str(scenario)])
    prefix, _, record = capsys.readouterr().out.partition(' ')
    assert prefix == 'edra-record:' and 'world_pose_enu' not in json.loads(record)['marker']

    _place_marker(share, '<pose>6 3 1.5 0 0 0</pose>')
    sim.main(['--check', str(scenario)])
    record = json.loads(capsys.readouterr().out.partition(' ')[2])
    assert record['marker'].pop('world_pose_enu') == {'translation': [6, 3, 1.5], 'rotation_xyzw': [0, 0, 0, 1]}
    assert record['marker'] == data['marker']


def _arena_scenario(*objects, world='default', package=None):
    return {
        'name': 'find',
        'vehicle': _module('scenario').load_vehicle('x500'),
        'world': world,
        'world_package': package,
        'rviz_config': {'package': 'reference_bringup', 'name': 'mission'},
        'evaluation': {'ground_truth': True, 'expect_target': False, 'targets': []},
        'graphics': {},
        'spawn_pose_enu': [50, 60, 0, 0, 0, 1],
        'arena': {'name': 'field', 'objects': list(objects)},
    }


def _arena_object(name, east, north, height, yaw, **fields):
    return {'name': name, 'position_enu_m': [east, north], 'height_m': height, 'yaw_rad': yaw, **fields}


SEVEN = {'id': 7, 'dictionary': 'DICT_4X4_50', 'size_m': 0.4}
ARENA_OBJECTS = [
    _arena_object('flat', 3, 0, 0.02, 0.5, pad_size_m=1.0, marker=SEVEN),
    _arena_object('raised', 0, 3, 0.6, -0.8, pad_size_m=1.0, marker=SEVEN),
    _arena_object('bare', -3, 0, 0.3, 0, pad_size_m=0.7),
    _arena_object('painted', 0, -3, 0.001, 0, marker=SEVEN | {'id': 8}),
]


def test_arena_objects_carry_their_own_marker(tmp_path):
    _module('prepare_sim').prepare(_arena_scenario(*ARENA_OBJECTS), tmp_path)
    detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50))
    textures = set()
    for name, expected in (('flat', 7), ('raised', 7), ('painted', 8)):
        model = ET.parse(tmp_path / f'models/arena_{name}/model.sdf')
        assert model.findtext('.//plane/size') == '0.5 0.5'
        uri = model.findtext('.//albedo_map').removeprefix('model://')
        textures.add(Path(uri).name)
        image = cv2.imread(str(tmp_path / 'models' / uri), cv2.IMREAD_GRAYSCALE)
        assert detector.detectMarkers(image)[1].flatten().tolist() == [expected]
        # Paint on a pad lies just above its surface; in the same plane both would flicker.
        assert (model.findtext('.//visual/pose') == '0 0 0.001 0 0 0') == (name != 'painted')
    assert len(textures) == 3  # Equal basenames are drawn as one texture.
    assert ET.parse(tmp_path / 'models/arena_bare/model.sdf').find('.//plane') is None


def test_a_drawn_pad_is_as_large_as_its_drawing_and_carries_it(tmp_path):
    drawn = {'file': 'ref_pad_base.svg', 'size_m': [1.5, 1.0]}
    _module('prepare_sim').prepare(_arena_scenario(_arena_object('art', 3, 0, 0.4, 0, drawing=drawn)), tmp_path)
    model = ET.parse(tmp_path / 'models/arena_art/model.sdf')
    assert model.findtext('.//plane/size') == '1.5 1.0'
    assert {box.findtext('size') for box in model.iter('box')} == {'1.5 1.0 0.4'}
    picture = cv2.imread(str(tmp_path / 'models/arena_art/materials/textures/arena_art.png'))
    assert picture.shape == (1000, 1500, 3)
    # The border is green and the middle orange, in the order B, G, R.
    assert picture[10, 10].tolist() == [69, 93, 11] and picture[500, 750].tolist() == [32, 145, 242]


def test_arena_objects_stand_where_listed_and_pads_hold_a_load(tmp_path):
    """Gazebo's own poses, and a dropped box that has to come to rest on each pad."""
    world = _module('prepare_sim').prepare(_arena_scenario(*ARENA_OBJECTS), tmp_path)
    tree = ET.parse(world)
    for item in ARENA_OBJECTS:
        east, north = item['position_enu_m']
        inertia = ''.join(f'<{axis}>0.01</{axis}>' for axis in ('ixx', 'iyy', 'izz'))
        shape = '<geometry><box><size>0.2 0.2 0.2</size></box></geometry>'
        tree.getroot().find('world').append(
            ET.fromstring(
                f'<model name="load_{item["name"]}"><pose>{east} {north} {item["height_m"] + 0.2} 0 0 0</pose>'
                f'<link name="link"><inertial><mass>2</mass><inertia>{inertia}</inertia></inertial>'
                f'<collision name="collision">{shape}</collision></link></model>'
            )
        )
    tree.write(world)
    env = dict(
        os.environ, GZ_PARTITION=uuid.uuid4().hex, GZ_SIM_RESOURCE_PATH=str(tmp_path / 'models'), HOME=str(tmp_path)
    )

    def pose(name):
        out = subprocess.check_output(['gz', 'model', '-m', name, '-p'], env=env, text=True, timeout=15)
        assert f'Name: {name}' in out, out
        return [float(n) for line in out.strip().splitlines()[-2:] for n in line.strip(' []').split()]

    server = subprocess.Popen(['gz', 'sim', '-s', '-r', str(world)], env=env, start_new_session=True)
    try:
        for item in ARENA_OBJECTS:
            assert pose(item['name']) == pytest.approx(
                [*item['position_enu_m'], item['height_m'], 0, 0, item['yaw_rad']], abs=1e-6
            )
        time.sleep(3)
        for item in ARENA_OBJECTS:
            # A marker without a pad is paint: the load rests on the ground.
            top = item['height_m'] if 'pad_size_m' in item else 0
            assert pose(f'load_{item["name"]}') == pytest.approx(
                [*item['position_enu_m'], top + 0.1, 0, 0, 0], abs=2e-3
            )
    finally:
        os.killpg(server.pid, signal.SIGKILL)
        server.wait()


@pytest.mark.parametrize('ground_truth', [False, True])
def test_arena_world_must_not_bring_its_own_reference_marker(tmp_path, ground_truth):
    data = _arena_scenario(*ARENA_OBJECTS, world='marker', package='reference_sim')
    data['evaluation']['ground_truth'] = ground_truth
    with pytest.raises(
        ValueError, match=r'^scenarios/arenas/field\.yaml: world: marker brings its own reference_marker'
    ):
        _module('prepare_sim').prepare(data, tmp_path)


def test_worlds_offered_for_arenas_are_those_without_a_reference_marker():
    sim, scenario = _module('prepare_sim'), _module('scenario')
    without = set()
    for name in scenario.WORLDS:
        package = None if name == 'default' else 'reference_sim'
        source, _ = sim.resolve_world({'world': name, 'world_package': package}, Path('/opt/px4/Tools/simulation/gz'))
        if not sim._contains_reference_marker(ET.parse(source).getroot().find('world')):
            without.add(name)
    assert without == scenario.ARENA_WORLDS


@pytest.mark.parametrize('name', ['ground_plane', 'world', '__pad__', 'x500_0'])
def test_arena_object_cannot_take_a_name_gazebo_needs(tmp_path, name):
    data = _arena_scenario(ARENA_OBJECTS[0], ARENA_OBJECTS[1] | {'name': name})
    with pytest.raises(ValueError, match=rf'field\.yaml: objects\[1\]\.name: {name} is reserved or already'):
        _module('prepare_sim').prepare(data, tmp_path)


def test_simulator_reads_the_objects_kept_out_of_the_run_record(tmp_path, monkeypatch):
    sim = _module('prepare_sim')
    data = _arena_scenario(ARENA_OBJECTS[0])
    arena = data.pop('arena')
    record = tmp_path / 'scenario.json'
    record.write_text(json.dumps(data | {'arena': {'name': 'field'}}))
    (tmp_path / 'evaluation').mkdir()
    (tmp_path / 'evaluation/arena.json').write_text(json.dumps(arena))
    seen = []
    monkeypatch.setattr(sim, 'prepare', lambda data: seen.append(data['arena']))
    sim.main([str(record)])
    assert seen == [arena]
