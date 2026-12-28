"""Process lifetime for observers that have no flight to end."""

import signal

import rclpy
from rclpy.executors import ExternalShutdownException


def run(factory):
    rclpy.init()
    node = None
    try:
        node = factory()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Ctrl-C can arrive twice, from the terminal and then from launch.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
