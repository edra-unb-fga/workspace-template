"""Scenario owns the persistent ROS graph; missions are explicit action requests."""
import json
from pathlib import Path
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    scenario = json.loads(Path('/run/reference/scenario.json').read_text())
    mission = scenario['mission']
    params = mission['parameters']
    x, y, z = params['waypoint_enu_m']
    rx, ry, _ = params['route_waypoint_enu_m']
    executor = {'use_sim_time': True, 'action_name': '/mission/execute', 'tick_frequency': 20,
                'plugins': ['mission_executor/plugins'], 'behavior_trees': [mission['package'] + '/trees'],
                'mission': mission['tree'], 'x': float(x), 'y': float(y), 'z': float(z),
                'route_x': float(rx), 'route_y': float(ry)}
    for key in ('takeoff_m', 'tolerance_m', 'hold_s', 'timeout_s', 'mission_timeout_s'):
        executor[key] = float(params[key])
    return LaunchDescription([
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'], output='screen'),
        Node(package='px4_flight_adapter', executable='flight_adapter', output='screen',
             parameters=[{'use_sim_time': True}]),
        Node(package='mission_executor', executable='mission_runner', output='screen', parameters=[executor]),
    ])
