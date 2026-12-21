import time
import rclpy

def main():
    while rclpy.ok():
        rclpy.spin_once(node)
        time.sleep(0.5)
