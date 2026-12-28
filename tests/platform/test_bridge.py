import importlib.util
import json
import sys
from types import SimpleNamespace

import pytest

import edra_pytest
import yamlio

pytestmark = pytest.mark.sim

RGB = '/world/marker/model/x500_depth_0/link/camera_link/sensor/IMX214'
CAMERAS = {
    'camera': {
        'expected_frame': 'camera_optical_frame',
        'image_topic': '/camera/image_raw',
        'info_topic': '/camera/camera_info',
        'depth_topic': '/camera/depth/image_raw',
        'depth_info_topic': '/camera/depth/camera_info',
        'gazebo': {
            'image_topic': f'{RGB}/image',
            'info_topic': f'{RGB}/camera_info',
            'depth_topic': '/depth_camera',
            'depth_info_topic': '/camera_info',
        },
    },
    'front': {
        'expected_frame': 'front_optical_frame',
        'image_topic': '/front/image_raw',
        'info_topic': '/front/camera_info',
        'gazebo': {'image_topic': '/eye/image', 'info_topic': '/eye/camera_info'},
    },
}


@pytest.fixture
def bridge():
    path = edra_pytest.repo_root() / 'tools/bridge.py'
    spec = importlib.util.spec_from_file_location('bridge', path)
    bridge = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(bridge)
    return bridge


def test_every_camera_gets_its_own_topics_and_frame(bridge):
    config = {entry['ros_topic_name']: entry for entry in bridge.bridge_config(CAMERAS)}
    assert {ros: (entry['gz_topic_name'], entry['frame_id']) for ros, entry in config.items()} == {
        '/camera/image_raw': (f'{RGB}/image', 'camera_optical_frame'),
        '/camera/camera_info': (f'{RGB}/camera_info', 'camera_optical_frame'),
        '/camera/depth/image_raw': ('/depth_camera', 'camera_optical_frame'),
        '/camera/depth/camera_info': ('/camera_info', 'camera_optical_frame'),
        '/front/image_raw': ('/eye/image', 'front_optical_frame'),
        '/front/camera_info': ('/eye/camera_info', 'front_optical_frame'),
    }
    assert {entry['direction'] for entry in config.values()} == {'GZ_TO_ROS'}


def test_camera_info_is_reliable_with_deep_queue_while_images_stay_sensor_data(bridge):
    for entry in bridge.bridge_config(CAMERAS):
        if entry['ros_topic_name'].endswith('camera_info'):
            assert entry['publisher_queue'] == 128 and 'qos_profile' not in entry
            assert entry['ros_type_name'] == 'sensor_msgs/msg/CameraInfo'
        else:
            assert entry['qos_profile'] == 'SENSOR_DATA' and 'publisher_queue' not in entry
            assert entry['ros_type_name'] == 'sensor_msgs/msg/Image'


def test_the_bridge_waits_for_every_topic_and_names_those_that_never_come(bridge, tmp_path, monkeypatch):
    resolved, output = tmp_path / 'resolved.json', tmp_path / 'bridge.yaml'
    resolved.write_text(json.dumps({'scenario': {'vehicle': {'cameras': CAMERAS}}}))
    present = [entry['gz_topic_name'] for entry in bridge.bridge_config(CAMERAS)]
    answers = [[], [name for name in present if name != '/depth_camera'], present]
    seen = []

    def topics(*_args, **_kwargs):
        seen.append(output.exists())
        return SimpleNamespace(returncode=0, stdout='\n'.join(answers[min(len(seen), len(answers)) - 1]))

    monkeypatch.setattr(bridge.subprocess, 'run', topics)
    monkeypatch.setattr(bridge.time, 'sleep', lambda _: None)
    monkeypatch.setattr(sys, 'argv', ['bridge.py', str(resolved), '--output', str(output)])
    started = []
    monkeypatch.setattr(bridge.os, 'execvp', lambda *args: started.append(args) or (_ for _ in ()).throw(SystemExit))
    with pytest.raises(SystemExit):
        bridge.main()
    assert seen == [False] * 3 and len(started) == 1
    assert yamlio.load_unique(output.read_text()) == bridge.bridge_config(CAMERAS)

    answers[2] = answers[1]
    clock = iter([0, *range(0, 200, 30)])
    monkeypatch.setattr(bridge.time, 'monotonic', lambda: next(clock))
    with pytest.raises(SystemExit, match=r'never appeared in Gazebo: /depth_camera$'):
        bridge.main()


def test_only_the_fisheye_image_goes_through_calibration(bridge):
    cameras = CAMERAS | {'camera': CAMERAS['camera'] | {'equidistant_hfov_rad': 1.8}}
    expected = bridge.bridge_config(CAMERAS)
    expected = [item for item in expected if item['ros_topic_name'] != '/camera/camera_info']
    image = next(item for item in expected if item['ros_topic_name'] == '/camera/image_raw')
    image['ros_topic_name'] = '/camera/image_raw/_gazebo'
    assert bridge.bridge_config(cameras) == expected


@pytest.mark.parametrize(('width', 'height'), [(640, 480), (1280, 720)])
def test_fisheye_calibration_keeps_the_image_stamp_frame_and_size(bridge, width, height):
    from sensor_msgs.msg import Image

    image = Image(width=width, height=height)
    image.header.stamp.sec = 17
    image.header.stamp.nanosec = 123456789
    image.header.frame_id = 'front_optical_frame'
    published = []
    sink = SimpleNamespace(publish=published.append)
    bridge.publish_equidistant(image, hfov=1.6, infos=sink, images=sink)
    result, forwarded = published
    assert forwarded is image
    assert result.header.frame_id == 'front_optical_frame'
    assert (result.header.stamp.sec, result.header.stamp.nanosec) == (17, 123456789)
    assert (result.width, result.height) == (width, height)
    assert result.distortion_model == 'equidistant' and list(result.d) == [0.0] * 4
    f, x, y = width / 1.6, width / 2, height / 2
    assert list(result.k) == [f, 0, x, 0, f, y, 0, 0, 1]
    assert list(result.r) == [1, 0, 0, 0, 1, 0, 0, 0, 1]
    assert list(result.p) == [f, 0, x, 0, 0, f, y, 0, 0, 0, 1, 0]
