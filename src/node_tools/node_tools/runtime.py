"""Process lifetime for observers that have no flight to end."""

import signal

import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException

from node_tools.parameters import check_parameters


def timer_clock(node):
    """Count ticks in simulator time when flying in simulation, on a steady clock otherwise."""
    return node.get_clock() if node.get_parameter('use_sim_time').value else Clock(clock_type=ClockType.STEADY_TIME)


def run(factory):
    rclpy.init()
    node = None
    try:
        node = factory()
        check_parameters(node)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RCLError:
        # A stop that arrives while rclpy prepares to wait ends as this error. With ROS still up it is a real fault.
        if rclpy.ok():
            raise
    finally:
        # Ctrl-C can arrive twice, from the terminal and then from launch.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
