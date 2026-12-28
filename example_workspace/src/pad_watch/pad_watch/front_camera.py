"""Say five times a second whether the front camera delivers images."""

import contextlib

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool

from camera_tools.qos import OBSERVATIONS, SENSOR


class FrontCamera(Node):
    def __init__(self):
        super().__init__('front_camera')
        self.images = 0
        self.working = self.create_publisher(Bool, 'front/working', OBSERVATIONS)
        self.create_subscription(Image, 'front/image_raw', self.image, SENSOR)
        self.create_timer(0.2, self.report)

    def image(self, _):
        self.images += 1

    def report(self):
        self.working.publish(Bool(data=self.images > 0))
        self.images = 0


def main():
    rclpy.init()
    with contextlib.suppress(KeyboardInterrupt, ExternalShutdownException):
        rclpy.spin(FrontCamera())
