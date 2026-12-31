"""Say five times a second whether the front camera delivers images, to the mission and to people in RViz."""

from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool
from visualization_msgs.msg import Marker, MarkerArray

from node_tools.qos import OBSERVATIONS, SENSOR
from node_tools.runtime import run


def sign(working):
    """A text in front of the drone. The platform's RViz view shows whatever arrives on view/team."""
    marker = Marker(ns='front_camera', type=Marker.TEXT_VIEW_FACING, frame_locked=True)
    marker.header.frame_id = 'base_link'  # without a time stamp: where the drone is now
    marker.text = 'front camera works' if working else 'NO FRONT IMAGE'
    marker.pose.position.x = 0.8
    marker.scale.z = 0.15
    marker.color.r, marker.color.g, marker.color.b, marker.color.a = (
        (0.5, 0.8, 1.0, 1.0) if working else (1.0, 0.2, 0.2, 1.0)
    )
    marker.lifetime.sec = 1  # disappears when this program stops
    return marker


class FrontCamera(Node):
    def __init__(self):
        super().__init__('front_camera')
        self.images = 0
        self.working = self.create_publisher(Bool, 'front/working', OBSERVATIONS)
        self.view = self.create_publisher(MarkerArray, 'view/team', OBSERVATIONS)
        self.create_subscription(Image, 'front/image_raw', self.image, SENSOR)
        self.create_timer(0.2, self.report)

    def image(self, _):
        self.images += 1

    def report(self):
        working = self.images > 0
        self.working.publish(Bool(data=working))
        self.view.publish(MarkerArray(markers=[sign(working)]))
        self.images = 0


def main():
    run(FrontCamera)
