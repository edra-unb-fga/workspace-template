import importlib.util
from pathlib import Path
import xml.etree.ElementTree as ET
import cv2
import pytest

ROOT = Path(__file__).resolve().parents[1]
def module(name):
    spec=importlib.util.spec_from_file_location(name,ROOT/'tools'/f'{name}.py')
    value=importlib.util.module_from_spec(spec);spec.loader.exec_module(value)
    return value


def test_generated_assets_preserve_stock_flight_and_distinguish_marker_identities(tmp_path):
    upstream = Path('/opt/px4/Tools/simulation/gz')
    if not upstream.exists(): pytest.skip('desktop image owns pinned simulator assets')
    data=module('scenario').load_scenario('aruco_front_inspection',camera_resolution='360p')
    world=module('prepare_sim').prepare(data,tmp_path)
    tree=ET.parse(world)
    target=next(i for i in tree.findall('.//include') if i.findtext('name')=='reference_marker')
    assert list(map(float,target.findtext('pose').split()))[:3] == [1.,2.,.001]
    detector=cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50))
    for name,expected in [('reference_marker',7),('reference_distractor_0',8)]:
        uri=ET.parse(tmp_path/'models'/name/'model.sdf').findtext('.//albedo_map')
        texture=Path(uri).name
        assert texture == ('marker.png' if expected==7 else 'reference_distractor_0.png')
        image=cv2.imread(str(tmp_path/'models'/name/'materials/textures'/texture),cv2.IMREAD_GRAYSCALE)
        assert detector.detectMarkers(image)[1].flatten().tolist()==[expected]
    # Evaluation can add a pose publisher; it must not alter active flight dynamics.
    original=ET.parse(upstream/'models/x500_mono_cam/model.sdf')
    generated=ET.parse(tmp_path/'models/x500_mono_cam/model.sdf')
    for tag in ('inertial','collision','joint','sensor'):
        assert [ET.tostring(e) for e in original.findall(f'.//{tag}')] == [ET.tostring(e) for e in generated.findall(f'.//{tag}')]
    stock_camera=ET.parse(upstream/'models/mono_cam/model.sdf').find('.//sensor')
    camera=ET.parse(tmp_path/'models/mono_cam/model.sdf').find('.//sensor')
    assert camera.findtext('camera/image/width')=='640'
    assert camera.findtext('camera/image/height')=='360'
    assert camera.findtext('update_rate')==stock_camera.findtext('update_rate')
    assert camera.findtext('pose')==stock_camera.findtext('pose')
