import cv2 as cv
from sensor_msgs.msg import CompressedImage as Frame
from flight_interfaces import action
from flight_interfaces.srv import BeginExecution
from rclpy.action import ActionClient as Client
from rclpy.qos import qos_profile_sensor_data

class Observer(Node):
    def setup(self):
        self.create_subscription(Frame, '/wrong', self.image, 10, qos_profile_sensor_data)
        Client(self, action.Takeoff, 'takeoff')

    def image(self, msg):
        cv.imshow('image', self.bridge.imgmsg_to_cv2(msg))
