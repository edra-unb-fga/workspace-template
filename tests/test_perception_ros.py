"""Qualify ROS serialization and stale-image handling, not just cv2 imports."""
import sys
import time
from pathlib import Path

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import Image

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/aruco_perception'))
from aruco_perception.node import ArucoNode


def test_diagnostics_serialize_and_stale_input_is_rejected():
    rclpy.init(domain_id=171)
    node = ArucoNode()
    observer = rclpy.create_node('perception_test_observer')
    received = []
    observer.create_subscription(DiagnosticArray, '/diagnostics', received.append, 10)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(observer)
    try:
        image = Image()
        image.header.stamp = rclpy.time.Time(nanoseconds=node.get_clock().now().nanoseconds-10**9).to_msg()
        node.process(image, [])
        assert node.state == 'stale'
        assert node.count == 0
        deadline = time.monotonic()+3
        while not received and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.1)
        assert received
        status = received[-1].status[0]
        assert status.level == DiagnosticStatus.WARN
        assert status.message == 'stale'
    finally:
        executor.shutdown()
        observer.destroy_node()
        node.destroy_node()
        rclpy.shutdown()
