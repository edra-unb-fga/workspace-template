"""Long-running ROS application nodes for the single-container simulator."""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'], output='screen'),
        Node(package='px4_flight_adapter', executable='flight_adapter', output='screen',
             parameters=[{'use_sim_time': True}]),
    ])
