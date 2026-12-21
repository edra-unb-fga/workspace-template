from camera_tools.perception import LatestSlot as Slot, evaluate_freshness as fresh
from camera_tools.topics import CAMERA_INFO_TOPIC as INFO
import camera_tools.topics as topics
from rclpy.qos import qos_profile_sensor_data as sensor
from sensor_msgs.msg import Image as Frame, CameraInfo

class Observer(Node):
    def setup(self):
        self.create_subscription(Frame, topics.CAMERA_IMAGE_TOPIC, self.image, sensor)
        self.create_subscription(CameraInfo, INFO, self.info, qos_profile=sensor)

    def image(self, msg):
        self.slot.put(msg)

    def worker(self, msg):
        cv2.imshow('image', self.bridge.imgmsg_to_cv2(msg))
