"""Publish where one camera sits on the vehicle, as its optical frame."""

import signal

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from tf2_ros import StaticTransformBroadcaster

from camera_tools.topics import OPTICAL_FRAME


def main():
    rclpy.init()
    node = Node('camera_frames')
    position = node.declare_parameter('translation', [0.0, 0.0, 0.0]).value
    quaternion = node.declare_parameter('rotation_xyzw', [-0.5, 0.5, -0.5, 0.5]).value
    frame = node.declare_parameter('optical_frame', OPTICAL_FRAME).value
    tf = TransformStamped()
    tf.header.stamp = node.get_clock().now().to_msg()
    tf.header.frame_id = 'base_link'
    tf.child_frame_id = frame
    tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = map(float, position)
    tf.transform.rotation.x, tf.transform.rotation.y, tf.transform.rotation.z, tf.transform.rotation.w = map(
        float, quaternion
    )
    broadcaster = StaticTransformBroadcaster(node)
    broadcaster.sendTransform(tf)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Ctrl-C in a terminal reaches this program twice: from the terminal and from the launch.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        rclpy.try_shutdown()
