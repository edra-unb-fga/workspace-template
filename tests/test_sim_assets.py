import importlib.util
from pathlib import Path
import xml.etree.ElementTree as ET
import cv2
import numpy as np
import pytest
import yaml

pytestmark = pytest.mark.sim

ROOT = Path(__file__).resolve().parents[1]


def module(name):
    spec = importlib.util.spec_from_file_location(name, ROOT / 'tools' / f'{name}.py')
    value = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(value)
    return value


def _sim_scenario(name, camera_resolution=None):
    data = yaml.safe_load((ROOT / 'scenarios' / f'{name}.yaml').read_text())
    if camera_resolution is not None:
        data.setdefault('graphics', {})['camera_resolution'] = camera_resolution
    return data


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
    assert list(map(float, target.findtext('pose').split()))[:3] == [1., 2., .001]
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
        assert [ET.tostring(e) for e in original.findall(f'.//{tag}')] == [ET.tostring(e) for e in generated.findall(f'.//{tag}')]
    stock_camera = ET.parse(upstream / 'models/mono_cam/model.sdf').find('.//sensor')
    camera = ET.parse(tmp_path / 'models/mono_cam/model.sdf').find('.//sensor')
    assert camera.findtext('camera/image/width') == '640'
    assert camera.findtext('camera/image/height') == '360'
    assert camera.findtext('update_rate') == stock_camera.findtext('update_rate')
    assert camera.findtext('pose') == stock_camera.findtext('pose')


@pytest.mark.parametrize('scenario,target,distractor', [
    ('aruco_front_inspection', (1., 2., .001, 0., 0., 0.), (1.8, 2., .001, 0., 0., 0.)),
    ('aruco_inspection', (0., 0., .001, 0., 0., 0.), (.7, 0., .001, 0., 0., .3)),
])
def test_gazebo_fixture_world_poses(tmp_path, scenario, target, distractor):
    import os
    import signal
    import subprocess
    import uuid

    data = _sim_scenario(scenario)
    world = module('prepare_sim').prepare(data, tmp_path)
    # A paused, isolated server avoids shared topics with tools/demo test.
    env = dict(os.environ, GZ_PARTITION=uuid.uuid4().hex,
               GZ_SIM_RESOURCE_PATH=str(tmp_path / 'models'), HOME=str(tmp_path))
    server = subprocess.Popen(['gz', 'sim', '-s', str(world)], env=env, start_new_session=True)
    try:
        for name, expected in [('reference_marker', target), ('reference_distractor_0', distractor)]:
            out = subprocess.check_output(['gz', 'model', '-m', name, '-p'],
                                          env=env, text=True, timeout=15)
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
