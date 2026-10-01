"""Validate the ROS consumer boundary with deterministic external inference output.

The model is substituted; recognition accuracy and Ultralytics internals are not
under test. No inference dependency is required in the core image.
"""
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from vision_msgs.msg import Detection2DArray
from cv_bridge import CvBridge

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/yolo_perception'))
from yolo_perception.node import YoloNode


class Values:
    def __init__(self, data): self.data = data
    def cpu(self): return self
    def tolist(self): return self.data


class Model:
    def __init__(self, weights):
        self.calls = []
        self.delay = 0
    def predict(self, frame, **options):
        self.calls.append((frame.shape, options))
        time.sleep(self.delay)
        boxes = SimpleNamespace(xyxy=Values([[10, 20, 110, 80]]),
                                conf=Values([.8]), cls=Values([2]))
        return [SimpleNamespace(boxes=boxes)]


@pytest.fixture
def observer(tmp_path, monkeypatch):
    monkeypatch.setitem(sys.modules, 'torch', SimpleNamespace(set_num_threads=lambda _: None))
    monkeypatch.setitem(sys.modules, 'ultralytics', SimpleNamespace(YOLO=Model))
    weights = tmp_path / 'fake-model.pt'; weights.touch()
    rclpy.init(args=['--ros-args', '-p', 'weights:='+str(weights)], domain_id=174)
    node = YoloNode(); client = rclpy.create_node('yolo_contract_consumer')
    received = []
    client.create_subscription(Detection2DArray, '/perception/yolo/detections', received.append, 10)
    executor = SingleThreadedExecutor(); executor.add_node(node); executor.add_node(client)
    deadline = time.monotonic()+3
    while node.pub.get_subscription_count() == 0 and time.monotonic() < deadline:
        executor.spin_once(timeout_sec=.05)
    assert node.pub.get_subscription_count() == 1
    try: yield node, received, executor
    finally:
        executor.shutdown(); client.destroy_node(); node.destroy_node(); rclpy.shutdown()


def frame(node, value=0):
    message = CvBridge().cv2_to_imgmsg(np.full((360, 640, 3), value, np.uint8), 'bgr8')
    message.header.frame_id = 'camera_optical_frame'
    message.header.stamp = node.get_clock().now().to_msg()
    return message


def test_latest_frame_preserves_header_and_original_pixel_boxes(observer):
    node, received, executor = observer
    # Holding the input lock deterministically prevents the worker from consuming
    # the first two arrivals, modelling a consumer that temporarily falls behind.
    with node.lock:
        node.image(frame(node, 1)); node.image(frame(node, 2))
        latest = frame(node, 3); node.image(latest)
    deadline = time.monotonic()+3
    while not received and time.monotonic() < deadline:
        executor.spin_once(timeout_sec=.05)
    assert received and node.replaced == 2
    output = received[0]
    assert output.header == latest.header
    box = output.detections[0].bbox
    assert (box.center.position.x, box.center.position.y, box.size_x, box.size_y) == (60, 50, 100, 60)
    assert output.detections[0].results[0].hypothesis.class_id == '2'
    assert output.detections[0].results[0].hypothesis.score == .8
    shape, options = node.model.calls[0]
    assert shape == (360, 640, 3) and options['imgsz'] == 320 and options['rect'] is False


def test_stale_input_and_slow_result_publish_no_detection(observer):
    node, received, executor = observer
    old = frame(node)
    old.header.stamp = rclpy.time.Time(nanoseconds=node.get_clock().now().nanoseconds-10**9).to_msg()
    node.process(old)
    assert not node.model.calls
    node.model.delay = .6  # longer than the public 0.5 s freshness budget
    node.process(frame(node))
    executor.spin_once(timeout_sec=.1)
    assert not received and node.processed == 0 and node.stale == 2
    assert node.state == 'stale_result'
