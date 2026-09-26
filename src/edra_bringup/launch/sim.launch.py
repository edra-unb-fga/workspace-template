"""Long-running ROS application nodes for the single-container simulator."""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='edra_px4', executable='flight_adapter', output='screen'),
    ])
