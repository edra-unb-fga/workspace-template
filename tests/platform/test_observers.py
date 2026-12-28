"""Observer process and startup contract."""

import signal
import subprocess
import sys

import pytest
import rclpy
from rclpy.parameter import Parameter

from camera_tools.detector import DetectorNode
from camera_tools.frames import main as frames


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
        if kind == 'frames':
            frames()
        else:
            with rclpy.init():
                DetectorNode('test', 'test').destroy_node()


def test_a_detector_cannot_silently_ignore_a_change():
    with rclpy.init(args=['--ros-args', '-p', 'max_age_s:=1.0']):
        node = DetectorNode('test', 'test')
        try:
            assert node.max_age == 1.0
            (result,) = node.set_parameters([Parameter('max_age_s', value=99.0)])
            assert not result.successful
        finally:
            node.destroy_node()
