import importlib.util
from pathlib import Path
import pytest

pytestmark = pytest.mark.sim

spec = importlib.util.spec_from_file_location('bridge', Path(__file__).resolve().parents[1] / 'tools/bridge.py')
bridge = importlib.util.module_from_spec(spec)
spec.loader.exec_module(bridge)


def test_mono_mapping_uses_actual_model_topics():
    prefix = '/world/marker/model/x500_mono_cam_down_0/link/camera_link/sensor/camera'
    actual = bridge.select_topics([prefix + '/image', prefix + '/camera_info'],
                                  'gz_x500_mono_cam_down', 'mono', 'camera')
    assert [m[1] for m in actual] == ['/camera/image_raw', '/camera/camera_info']
    assert bridge.bridge_config(actual)[0]['direction'] == 'GZ_TO_ROS'


def test_missing_actual_frame_source_fails():
    with pytest.raises(ValueError):
        bridge.select_topics(['/camera/image'], 'gz_x500_mono_cam', 'mono')


def test_depth_model_name_does_not_hide_rgb_sensor():
    p = '/world/marker/model/x500_depth_0/link/camera_link/sensor/IMX214'
    topics = [p + '/image', p + '/camera_info', '/depth_camera', '/camera_info']
    mapping = bridge.select_topics(topics, 'gz_x500_depth', 'depth', 'IMX214', '/depth_camera')
    assert len(mapping) == 4
    assert mapping[0][0] == p + '/image'
