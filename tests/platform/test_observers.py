"""Observer process and startup contract."""

import signal
import subprocess
import sys
from contextlib import nullcontext

import pytest
import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.node import Node
from rclpy.parameter import Parameter

from camera_tools.detector import DetectorNode, run
from camera_tools.frames import main as frames


@pytest.fixture(autouse=True)
def ctrl_c():
    """run() ignores Ctrl-C at its end, because its process ends too. This one goes on."""
    before = signal.getsignal(signal.SIGINT)
    yield
    signal.signal(signal.SIGINT, before)


def test_camera_nodes_terminate_cleanly():
    # Signal the process when it enters spin, without depending on discovery or startup time.
    script = """
import os, signal, sys, threading, rclpy
from camera_tools.detector import DetectorNode, run
from camera_tools.frames import main
spin = rclpy.spin
def ready(node):
    threading.Timer(0.2, os.kill, args=(os.getpid(), int(sys.argv[2]))).start()
    spin(node)
rclpy.spin = ready
main() if sys.argv[1] == 'frames' else run(lambda: DetectorNode('detector', 'test'))
"""
    for how in (signal.SIGTERM, signal.SIGINT):
        for node in ('frames', 'detector'):
            result = subprocess.run(
                [sys.executable, '-c', script, node, str(int(how))], capture_output=True, text=True, timeout=15
            )
            assert result.returncode == 0 and 'Traceback' not in result.stderr, result.stderr


@pytest.mark.parametrize('kind', ['detector', 'frames'])
def test_camera_nodes_reject_typos(kind, monkeypatch):
    monkeypatch.setattr(rclpy, 'spin', lambda node: None)
    monkeypatch.setattr(sys, 'argv', ['test', '--ros-args', '-p', 'optical_fram:=wrong'])
    with pytest.raises(ValueError, match='optical_fram'):
        frames() if kind == 'frames' else run(lambda: DetectorNode('test', 'test'))


def test_a_node_without_use_for_the_optical_frame_starts(monkeypatch):
    seen = []
    monkeypatch.setattr(rclpy, 'spin', seen.append)
    monkeypatch.setattr(sys, 'argv', ['test', '--ros-args', '-p', 'optical_frame:=camera_optical_frame'])
    run(lambda: Node('front_camera'))
    assert len(seen) == 1


def test_a_detector_may_declare_its_own_setting_late(monkeypatch):
    class Late(DetectorNode):
        def __init__(self):
            super().__init__('test', 'test')
            seen.append(self.declare_parameter('smallest_px', 5).value)

    seen = []
    monkeypatch.setattr(rclpy, 'spin', lambda node: None)
    monkeypatch.setattr(sys, 'argv', ['test', '--ros-args', '-p', 'smallest_px:=9'])
    run(Late)
    assert seen == [9]


@pytest.mark.parametrize('stopped', [True, False])
def test_a_stop_while_rclpy_prepares_to_wait_is_no_fault(monkeypatch, stopped):
    def spin(node):
        if stopped:
            rclpy.shutdown()
        raise RCLError('failed to initialize wait set')

    monkeypatch.setattr(rclpy, 'spin', spin)
    monkeypatch.setattr(sys, 'argv', ['test'])
    with nullcontext() if stopped else pytest.raises(RCLError):
        frames()


def test_a_detector_cannot_silently_ignore_a_change():
    with rclpy.init(args=['--ros-args', '-p', 'max_age_s:=1.0']):
        node = DetectorNode('test', 'test')
        try:
            assert node.max_age == 1.0
            (result,) = node.set_parameters([Parameter('max_age_s', value=99.0)])
            assert not result.successful
        finally:
            node.destroy_node()
