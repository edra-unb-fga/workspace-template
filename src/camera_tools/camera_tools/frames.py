"""Publish where one camera sits on the vehicle, as its optical frame."""

from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from tf2_ros import StaticTransformBroadcaster

from camera_tools.parameters import check_parameters, fixed
from camera_tools.runtime import run
from camera_tools.topics import OPTICAL_FRAME


def camera_frames():
    node = Node('camera_frames')
    position = fixed(node, 'translation', [0.0, 0.0, 0.0])
    quaternion = fixed(node, 'rotation_xyzw', [-0.5, 0.5, -0.5, 0.5])
    frame = fixed(node, 'optical_frame', OPTICAL_FRAME)
    check_parameters(node)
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
    return node


def main():
    run(camera_frames)
