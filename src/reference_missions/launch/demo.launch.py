"""Scenario owns the persistent ROS graph; missions are explicit action requests."""
import json
from pathlib import Path
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown


def generate_launch_description():
    scenario = json.loads(Path('/run/reference/scenario.json').read_text())
    mission = scenario['mission']
    params = mission['parameters']
    x, y, z = params['waypoint_enu_m']
    rx, ry, rz = params['route_waypoint_enu_m']
    executor = {'use_sim_time': True, 'action_name': '/mission/execute', 'tick_frequency': 20,
                'plugins': ['mission_executor/plugins'] + mission.get('plugins', []), 'behavior_trees': [mission['package'] + '/trees'],
                'mission': mission['tree'], 'x': float(x), 'y': float(y), 'z': float(z),
                'route_x': float(rx), 'route_y': float(ry), 'route_z': float(rz)}
    for key in ('takeoff_m', 'tolerance_m', 'hold_s', 'timeout_s', 'mission_timeout_s'):
        executor[key] = float(params[key])
    nodes = [
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'], output='screen'),
        Node(package='px4_flight_adapter', executable='flight_adapter', output='screen',
             parameters=[{'use_sim_time': True}]),
        Node(package='mission_executor', executable='mission_runner', output='screen', parameters=[executor]),
    ]
    camera = scenario['camera']
    if camera['kind'] != 'none':
        nodes.append(Node(package='camera_tools', executable='camera_frames', output='screen', parameters=[camera['extrinsics'] | {'optical_frame': camera['expected_frame'], 'use_sim_time': True}]))
    perception = scenario['perception']
    if perception['kind'] == 'aruco':
        nodes.append(Node(package='aruco_perception', executable='aruco_node', output='screen', parameters=[{'use_sim_time': True, 'dictionary': perception.get('dictionary', 'DICT_4X4_50'), 'target_id': int(perception.get('target_id',7)), 'marker_size_m': float(perception.get('marker_size_m', .5))}]))
    if perception['kind'] == 'yolo':
        python = '/opt/reference-yolo/bin/python'
        if not Path(python).is_file():
            raise RuntimeError('YOLO scenario needs the derived image: tools/demo build-yolo')
        nodes.append(Node(package='yolo_perception', executable='yolo_node', prefix=python,
                          output='screen', parameters=[{'use_sim_time': True,
                              'input_size': int(perception.get('input_size', 320)),
                              'max_age_s': float(perception.get('max_age_s', .5))}]))
    return LaunchDescription([RegisterEventHandler(OnProcessExit(
        on_exit=[EmitEvent(event=Shutdown(reason='ROS graph component exited'))]))] + nodes)
