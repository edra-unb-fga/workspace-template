"""Observe actual frames and CameraInfo, not merely names in the ROS graph."""
import argparse
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo


class Probe(Node):
    def __init__(self, frame, depth=False):
        super().__init__('camera_probe')
        self.frame = frame
        self.image_count = self.info_count = self.depth_count = 0
        self.first_image_stamp = self.last_image_stamp = None
        self.errors = []
        self.create_subscription(Image, '/camera/image_raw', self.image, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.info, qos_profile_sensor_data)
        if depth:
            self.create_subscription(Image, '/camera/depth/image_raw', self.depth, qos_profile_sensor_data)
        self.depth_required = depth

    def check(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        if not msg.header.frame_id or self.frame != msg.header.frame_id:
            self.errors.append(f'unexpected frame {msg.header.frame_id}')
        return stamp

    def image(self, msg):
        stamp = self.check(msg)
        if self.first_image_stamp is None:
            self.first_image_stamp = stamp
        self.last_image_stamp = stamp
        if msg.width == 0 or msg.height == 0 or not msg.data:
            self.errors.append('empty image frame')
        self.image_count += 1

    def info(self, msg):
        self.check(msg)
        if msg.width == 0 or msg.height == 0 or msg.k[0] <= 0:
            self.errors.append('invalid camera calibration')
        self.info_count += 1

    def depth(self, msg):
        self.check(msg)
        if msg.width == 0 or msg.height == 0 or not msg.data:
            self.errors.append('empty depth frame')
        self.depth_count += 1


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--frame', default='camera_optical_frame')
    parser.add_argument('--depth', action='store_true')
    parser.add_argument('--seconds', type=float, default=15)
    args = parser.parse_args()
    rclpy.init()
    node = Probe(args.frame, args.depth)
    end = time.monotonic() + args.seconds
    while rclpy.ok() and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.2)
    ok = (node.image_count >= 2 and node.info_count >= 1
          and (not args.depth or node.depth_count >= 2)
          and node.first_image_stamp is not None and node.last_image_stamp > node.first_image_stamp
          and not node.errors)
    duration = (node.last_image_stamp - node.first_image_stamp) if node.first_image_stamp is not None else 0
    fps = (node.image_count - 1) / duration if duration > 0 else 0
    print(f'image={node.image_count} info={node.info_count} depth={node.depth_count} fps={fps:.1f} errors={node.errors}')
    node.destroy_node()
    rclpy.shutdown()
    raise SystemExit(0 if ok else 1)
