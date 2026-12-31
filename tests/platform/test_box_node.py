"""The trained detector's node: its model files, the two output forms, and what it publishes.

The tiny models give constant boxes, made with data/make_tiny_models.py.
"""

import hashlib
import shutil
import signal
import sys
import time
from pathlib import Path
from unittest.mock import Mock

import cv2
import numpy as np
import onnxruntime
import pytest
import rclpy
from cv_bridge import CvBridge

import edra_pytest
import scenario

sys.path.insert(0, str(edra_pytest.repo_root() / 'src/camera_tools'))
sys.path.insert(0, str(edra_pytest.repo_root() / 'src/pad_perception'))
from pad_perception.box_node import BoxNode, main
from pad_perception.model import Model

FAMILIES = ('libreyolo26', 'yolo9')
DATA = Path(__file__).parent / 'data'
NAMES = '{"0": "ref_pad_target", "1": "ref_pad_base"}'
PICTURE = np.zeros((360, 640, 3), np.uint8)
TARGET, CUT_BASE, LOW_BASE = (100, 50, 200, 150), (500, 0, 600, 60), (0, 300, 80, 360)


def place_model(folder, family='libreyolo26', confidence=0.5, checksum=None):
    """A copy of a tiny model with its description, as a team would put them in `models/`."""
    path = folder / f'{family}.onnx'
    shutil.copy(DATA / f'tiny_{family}.onnx', path)
    checksum = checksum or hashlib.sha256(path.read_bytes()).hexdigest()
    path.with_suffix('.yaml').write_text(f'sha256: {checksum}\nconfidence: {confidence}\n')
    return path


def rounded(boxes):
    return [(name, round(score, 2), tuple(round(v) for v in box)) for name, score, box in boxes]


@pytest.mark.parametrize('family', FAMILIES)
def test_each_output_form_gives_boxes_in_the_camera_picture(tmp_path, family):
    found = rounded(Model(str(place_model(tmp_path, family))).boxes(PICTURE))
    # Cut at the border, only the best of two alike, nothing unsure or wholly outside the picture.
    wanted = [('ref_pad_target', 0.9, TARGET), ('ref_pad_base', 0.85, CUT_BASE), ('ref_pad_base', 0.7, LOW_BASE)]
    if family == 'libreyolo26':  # As LibreYOLO: this family tells these two apart before the cut.
        wanted.insert(2, ('ref_pad_base', 0.75, CUT_BASE))
    assert found == wanted


@pytest.mark.parametrize('family', FAMILIES)
def test_a_box_can_carry_two_classes(tmp_path, family):
    found = rounded(Model(str(place_model(tmp_path, family, confidence=0.25))).boxes(PICTURE))
    assert [name for name, score, box in found if box == (300, 100, 400, 200)] == ['ref_pad_target', 'ref_pad_base']


@pytest.mark.parametrize(('family', 'top', 'rows'), [('libreyolo26', 69, 181), ('yolo9', 0, 180)])
def test_the_picture_lies_in_the_models_square_as_libreyolo_puts_it(tmp_path, family, top, rows):
    red = np.zeros((241, 427, 3), np.uint8)
    red[..., 2] = 255  # OpenCV's order; the model takes red first.
    blob, (scale, left, above) = Model(str(place_model(tmp_path, family))).prepare(red)
    assert blob.shape == (1, 3, 320, 320) and (left, above) == (0, top) and scale == pytest.approx(320 / 427)
    wanted = np.full((3, 320, 320), 114 / 255, np.float32)
    wanted[:, top : top + rows] = np.array([1.0, 0.0, 0.0])[:, None, None]
    assert np.allclose(blob[0], wanted, atol=1e-6)


def test_one_setting_limits_the_threads_of_both_libraries(tmp_path):
    before = cv2.getNumThreads()
    try:
        model = Model(str(place_model(tmp_path)), threads=2)
        assert cv2.getNumThreads() == 2 == model.session.get_session_options().intra_op_num_threads
    finally:
        cv2.setNumThreads(before)


def test_a_missing_or_damaged_or_unsuitable_model_stops_and_says_what_to_do(tmp_path):
    def refused(path, words, **settings):
        with pytest.raises(ValueError, match=words):
            Model(str(path), **settings)

    refused('', r'no ONNX file .* set the model parameter')
    refused(tmp_path / 'none.onnx', 'no ONNX file')
    path = place_model(tmp_path)
    refused(path, 'threads must be', threads=0)
    described = path.with_suffix('.yaml')
    good = described.read_text()
    for wrong in ('confidence: 0.5\n', good + 'imgsz: 320\n', good.replace('0.5', '57'), 'just text', '[1'):
        described.write_text(wrong)
        refused(path, 'must hold only')
    described.unlink()
    refused(path, 'libreyolo26.yaml is missing')
    refused(place_model(tmp_path, checksum='f' * 64), 'damaged or another file')
    original = path.read_bytes()
    for data, words in (
        (b'not a model', 'cannot load'),
        (original.replace(b'libreyolo26', b'libreyolo99'), 'libreyolo99'),
    ):
        path.write_bytes(data)
        path.with_suffix('.yaml').write_text(f'sha256: {hashlib.sha256(data).hexdigest()}\nconfidence: 0.5\n')
        refused(path, words)


def test_a_provider_that_is_not_there_stops_the_start(tmp_path, monkeypatch):
    path = str(place_model(tmp_path))
    with pytest.raises(ValueError, match=r'CUDAExecutionProvider is not in this ONNX Runtime, which has .*CPU'):
        Model(path, provider='CUDAExecutionProvider')
    # Listed but without its libraries: ONNX Runtime then takes the CPU and says so only as a warning.
    monkeypatch.setattr(onnxruntime, 'get_available_providers', lambda: ['CUDAExecutionProvider'])
    with pytest.raises(ValueError, match='did not start'):
        Model(path, provider='CUDAExecutionProvider')


def test_the_start_is_refused_before_the_simulator_runs(tmp_path):
    def node(**parameters):
        return {'package': 'pad_perception', 'executable': 'box_node', 'parameters': parameters}

    scenario.validate_box_models([node(model=str(place_model(tmp_path)), rate_hz=3.0)])
    scenario.validate_box_models([{'package': 'aruco_perception', 'executable': 'aruco_node'}])
    with pytest.raises(scenario.ScenarioError, match='box_node: model: no ONNX file'):
        scenario.validate_box_models([node(model='/models/none.onnx')])


def test_a_model_for_another_number_type_is_refused_at_load(tmp_path):
    with pytest.raises(ValueError, match=r'input must be float32 .*float16'):
        Model(str(place_model(tmp_path, 'fp16')))


@pytest.mark.parametrize(
    ('family', 'shapes', 'names'),
    [
        ('yolo9', [[1, 6, 8, 8]], NAMES),
        ('yolo9', [[2, 6, 7]], NAMES),
        ('libreyolo26', [[1, 10, 4], [1, 5, 2]], NAMES),
        ('libreyolo26', [[2, 7, 4], [2, 7, 2]], NAMES),
        ('libreyolo26', [[1, 7, 4, 1], [1, 7, 2]], NAMES),
        ('libreyolo26', [[1, 7, 4], [1, 7, 0]], '{}'),
    ],
)
def test_outputs_that_would_fail_in_flight_are_refused_at_load(tmp_path, family, shapes, names):
    model = Model(str(place_model(tmp_path)))
    taken = Mock(shape=[1, 3, 320, 320], type='tensor(float)')
    taken.name = 'images'
    model.session = Mock(get_inputs=lambda: [taken], get_outputs=lambda: [Mock(shape=shape) for shape in shapes])
    with pytest.raises(ValueError, match=r'outputs|classes'):
        model._read_metadata({'model_family': family, 'names': names})


def test_a_pad_class_that_no_model_knows_stops_the_start(tmp_path):
    model = str(place_model(tmp_path))

    def box(**parameters):
        return {'package': 'pad_perception', 'executable': 'box_node', 'parameters': {'model': model} | parameters}

    def pad(*classes, **parameters):
        return {
            'package': 'pad_perception',
            'executable': 'pad_node',
            'parameters': {'classes': list(classes)} | parameters,
        }

    words = 'pad_node: .*no class pad_base; it has ref_pad_target, ref_pad_base'
    with pytest.raises(scenario.ScenarioError, match=words):
        scenario.validate_box_models([pad('ref_pad_target', 'pad_base'), box()])
    scenario.validate_box_models([box(), pad('ref_pad_base')])
    # Boxes on another topic come from somebody else.
    scenario.validate_box_models([box(), pad('pad_base', boxes_topic='/other/boxes')])
    scenario.validate_box_models([pad('pad_base')])


@pytest.mark.parametrize(
    ('settings', 'words'),
    [(['model:=/models/none.onnx'], 'no ONNX file'), (['rate_hz:=0.0'], 'rate_hz must be above 0')],
)
def test_a_start_that_fails_says_why_in_one_line(tmp_path, monkeypatch, settings, words):
    if not settings[0].startswith('model:='):
        settings = [f'model:={place_model(tmp_path)}', *settings]
    monkeypatch.setattr(sys, 'argv', ['box_node', '--ros-args', *(part for s in settings for part in ('-p', s))])
    monkeypatch.setenv('ROS_DOMAIN_ID', '184')
    interrupt = signal.getsignal(signal.SIGINT)
    try:
        with pytest.raises(SystemExit, match=f'box_node: .*{words}'):
            main()
    finally:
        signal.signal(signal.SIGINT, interrupt)  # run() leaves it ignored.


@pytest.fixture
def box_node(tmp_path):
    path = place_model(tmp_path)
    rclpy.init(domain_id=184, args=['test', '--ros-args', '-p', f'model:={path}'])
    node = BoxNode()
    node.publisher, node.diagnostics = Mock(), Mock()
    node.get_clock = Mock(return_value=Mock(now=Mock()))
    set_clock(node, 10.0)
    yield node
    node.destroy_node()
    rclpy.shutdown()


def set_clock(node, seconds):
    node.get_clock.return_value.now.return_value = rclpy.time.Time(nanoseconds=round(seconds * 1e9))


def look(node, seconds):
    """Hand the node a picture at the moment it was taken."""
    set_clock(node, seconds)
    node.process(picture(seconds), time.monotonic())


def picture(seconds):
    image = CvBridge().cv2_to_imgmsg(PICTURE, encoding='bgr8')
    image.header.frame_id = 'camera_optical_frame'
    image.header.stamp = rclpy.time.Time(nanoseconds=round(seconds * 1e9)).to_msg()
    return image


def said(node):
    node.health()
    (status,) = node.diagnostics.publish.call_args.args[0].status
    return status.message, {item.key: item.value for item in status.values}


def test_each_picture_looked_at_gets_one_array_with_its_stamp(box_node):
    node = box_node
    first = picture(10.0)
    node.image(first)
    deadline = time.monotonic() + 10
    while not node.publisher.publish.called and time.monotonic() < deadline:
        time.sleep(0.01)
    published = node.publisher.publish.call_args.args[0]
    assert published.header == first.header and len(published.detections) == 4
    one = published.detections[0]
    assert one.header == first.header
    assert (one.bbox.center.position.x, one.bbox.center.position.y, one.bbox.size_x, one.bbox.size_y) == (
        150,
        100,
        100,
        100,
    )
    hypothesis = one.results[0].hypothesis
    assert hypothesis.class_id == 'ref_pad_target' and hypothesis.score == pytest.approx(0.9)


def test_an_empty_array_says_that_nothing_was_seen(box_node):
    node = box_node
    node.model.confidence = 0.99
    look(node, 10.0)
    assert node.publisher.publish.call_args.args[0].detections == []
    assert said(node)[1]['observations'] == '0'


def test_only_as_many_pictures_a_second_as_set_are_looked_at(box_node):
    node = box_node
    for k in range(31):  # One second of a 30 Hz camera, by the pictures' stamps.
        look(node, 10 + k / 30)
    assert node.publisher.publish.call_count == 6  # 10.0, 10.2 ... 11.0
    look(node, 3.0)  # The clock was set back.
    assert node.publisher.publish.call_count == 7


def test_a_picture_that_is_already_old_is_left_out(box_node):
    node = box_node
    set_clock(node, 10.6)
    node.process(picture(10.0), time.monotonic())  # Old by the pictures' clock.
    node.process(picture(10.5), time.monotonic() - 0.6)  # Waited too long on this computer.
    assert not node.publisher.publish.called
    message, values = said(node)
    assert message == 'stale' and values['stale_results'] == '0'  # No result was thrown away.
    node.process(picture(10.62), time.monotonic())  # A stamp a little ahead of this node's clock is not old.
    assert node.publisher.publish.call_count == 1


def test_boxes_that_grew_old_while_the_model_ran_are_not_published(box_node):
    node = box_node
    looked = node.model.boxes

    def slow(frame):
        set_clock(node, 10.6)
        return looked(frame)

    node.model.boxes = slow
    node.process(picture(10.0), time.monotonic())
    assert not node.publisher.publish.called
    message, values = said(node)
    assert message == 'stale_result' and values['stale_results'] == '1' and values['observations'] == '0'


def test_a_picture_without_a_time_stamp_is_refused_and_starts_no_waiting(box_node):
    node = box_node
    node.process(picture(0.0), time.monotonic())
    assert not node.publisher.publish.called and node.looked_ns is None
    assert said(node)[0] == 'stale'


def test_a_broken_picture_gets_no_answer_and_diagnostics_say_why(box_node):
    node = box_node
    broken = picture(10.0)
    broken.data = broken.data[:100]
    node.process(broken, time.monotonic())
    assert not node.publisher.publish.called
    assert said(node)[0] == 'rejected: invalid RGB buffer length'
    node.model.session = Mock(run=Mock(side_effect=RuntimeError('out of memory')))
    look(node, 11.0)
    assert not node.publisher.publish.called and said(node)[0] == 'rejected: out of memory'


def test_diagnostics_name_the_model_the_provider_and_the_time(box_node):
    node = box_node
    for k in range(10):
        look(node, 8.2 + k * 0.2)
    message, values = said(node)
    assert message == 'observed' and values['observations'] == '10'
    assert values['provider'] == 'CPUExecutionProvider' and values['model'] == 'libreyolo26.onnx'
    assert values['sha256'] == node.model.checksum and values['classes'] == 'ref_pad_target,ref_pad_base'
    assert values['pictures_per_s'] == '2.0' and float(values['time_ms']) > 0 and values['threads'] == '1'
