"""Observer process and startup contract."""

import signal
import subprocess
import sys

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
