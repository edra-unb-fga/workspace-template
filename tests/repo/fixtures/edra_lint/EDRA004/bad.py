import time as clock
import rclpy as ros
from rclpy.node import Node as RosNode
from time import sleep as pause

class Observer(RosNode):
    def callback(self):
        clock.sleep(1)
        pause(2)
        ros.spin_once(self)
        spin_until_future_complete(self, future)

def main():
    def callback():
        ros.spin(node)
    node.create_timer(0.1, lambda: pause(1))
