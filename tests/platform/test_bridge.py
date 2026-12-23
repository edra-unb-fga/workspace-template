import importlib.util

import pytest

import edra_pytest

pytestmark = pytest.mark.sim


def _load_bridge():
    path = edra_pytest.repo_root() / 'tools/bridge.py'
    spec = importlib.util.spec_from_file_location('bridge', path)
    bridge = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(bridge)
    return bridge


def test_mono_mapping_uses_actual_model_topics():
    bridge = _load_bridge()
    prefix = '/world/marker/model/x500_mono_cam_down_0/link/camera_link/sensor/camera'
    actual = bridge.select_topics(
        [prefix + '/image', prefix + '/camera_info'], 'gz_x500_mono_cam_down', 'mono', 'camera'
    )
    assert [m[1] for m in actual] == ['/camera/image_raw', '/camera/camera_info']
    assert bridge.bridge_config(actual)[0]['direction'] == 'GZ_TO_ROS'


def test_missing_actual_frame_source_fails():
    bridge = _load_bridge()
    with pytest.raises(ValueError):
        bridge.select_topics(['/camera/image'], 'gz_x500_mono_cam', 'mono')


def test_depth_model_name_does_not_hide_rgb_sensor():
    bridge = _load_bridge()
    p = '/world/marker/model/x500_depth_0/link/camera_link/sensor/IMX214'
    topics = [p + '/image', p + '/camera_info', '/depth_camera', '/camera_info']
    mapping = bridge.select_topics(topics, 'gz_x500_depth', 'depth', 'IMX214', '/depth_camera')
    assert len(mapping) == 4
    assert mapping[0][0] == p + '/image'


def test_camera_info_is_reliable_with_deep_queue_while_images_stay_sensor_data():
    bridge = _load_bridge()
    p = '/world/marker/model/x500_depth_0/link/camera_link/sensor/IMX214'
    mappings = bridge.select_topics(
        [p + '/image', p + '/camera_info', '/depth_camera', '/camera_info'],
        'gz_x500_depth',
        'depth',
        'IMX214',
        '/depth_camera',
    )
    config = {entry['ros_topic_name']: entry for entry in bridge.bridge_config(mappings)}
    assert set(config) == {
        '/camera/image_raw',
        '/camera/camera_info',
        '/camera/depth/image_raw',
        '/camera/depth/camera_info',
    }
    for topic in ('/camera/camera_info', '/camera/depth/camera_info'):
        assert config[topic]['publisher_queue'] == 128
        assert 'qos_profile' not in config[topic]
        assert config[topic]['direction'] == 'GZ_TO_ROS'
    for topic in ('/camera/image_raw', '/camera/depth/image_raw'):
        assert config[topic]['qos_profile'] == 'SENSOR_DATA'
        assert 'publisher_queue' not in config[topic]
