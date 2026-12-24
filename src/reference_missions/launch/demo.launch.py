"""Scenario owns the persistent ROS graph; missions are explicit action requests."""

import atexit
import contextlib
import json
import os
import tempfile
from pathlib import Path

import yaml
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from launch import LaunchDescription


class _QuotedStrDumper(yaml.SafeDumper):
    pass


_QuotedStrDumper.add_representer(
    str, lambda dumper, data: dumper.represent_scalar('tag:yaml.org,2002:str', data, style='"')
)


# tools/scenario.py also uses these two to check a mission before the simulator starts.
def _executor_parameters(mission, use_sim_time=True):
    params = mission['parameters']
    double_keys, double_vals = [], []
    string_keys, string_vals = [], []
    bool_keys, bool_vals = [], []

    def add_double(key, value):
        double_keys.append(str(key))
        double_vals.append(float(value))

    for key, value in sorted(params.items()):
        if key in ('mission_timeout_s', 'recovery_timeout_s'):
            continue
        if key == 'waypoint_enu_m':
            add_double('x', value[0])
            add_double('y', value[1])
            add_double('z', value[2])
        elif key == 'route_waypoint_enu_m':
            add_double('route_x', value[0])
            add_double('route_y', value[1])
            add_double('route_z', value[2])
        elif isinstance(value, bool):
            bool_keys.append(str(key))
            bool_vals.append(bool(value))
        elif isinstance(value, (int, float)):
            add_double(key, value)
        elif isinstance(value, str):
            string_keys.append(str(key))
            string_vals.append(value)

    executor = {
        'use_sim_time': use_sim_time,
        'action_name': '/mission/execute',
        'tick_frequency': 20,
        'ros_plugins_timeout': 5000,
        'mission_packages': [mission['package'], *mission.get('packages', [])],
        'mission': mission['tree'],
        'mission_timeout_s': float(params['mission_timeout_s']),
    }
    if 'recovery_timeout_s' in params:
        executor['recovery_timeout_s'] = float(params['recovery_timeout_s'])
    if double_keys:
        executor['mission_double_keys'] = double_keys
        executor['mission_double_values'] = double_vals
    if string_keys:
        executor['mission_string_keys'] = string_keys
        executor['mission_string_values'] = string_vals
    if bool_keys:
        executor['mission_bool_keys'] = bool_keys
        executor['mission_bool_values'] = bool_vals
    return executor


def _write_executor_params_file(executor):
    # Quote all string scalars so rcl_yaml_param_parser never coerces YAML 1.1
    # tokens such as "y" or "on" inside string sequences into booleans.
    payload = {'/**': {'ros__parameters': executor}}
    with tempfile.NamedTemporaryFile(
        mode='w', prefix='mission_executor_params_', suffix='.yaml', delete=False
    ) as handle:
        yaml.dump(payload, handle, Dumper=_QuotedStrDumper, default_flow_style=False)
        return handle.name


def _cleanup_file(path):
    with contextlib.suppress(FileNotFoundError):
        os.unlink(path)


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'use_sim_time',
                default_value='true',
                choices=['true', 'false'],
                description='Use an externally supplied ROS /clock',
            ),
            OpaqueFunction(function=_launch_nodes),
        ]
    )


def _launch_nodes(context):
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context) == 'true'
    scenario = json.loads(Path('/run/reference/scenario.json').read_text())
    mission = scenario['mission']
    executor_params_file = _write_executor_params_file(_executor_parameters(mission, use_sim_time))
    atexit.register(_cleanup_file, executor_params_file)
    adapter_params = {'use_sim_time': use_sim_time}
    if 'recovery_timeout_s' in mission['parameters']:
        # Give PX4 adapter a 5 s head start so its recovery fault latches cleanly
        # before MissionExecutor hits its own recovery_timeout_s watchdog.
        adapter_params['recovery_timeout_s'] = max(1.0, float(mission['parameters']['recovery_timeout_s']) - 5.0)
    mission_runner = Node(
        package='mission_executor',
        executable='mission_runner',
        output='screen',
        parameters=[executor_params_file],
    )
    critical_nodes = [
        Node(package='px4_flight_adapter', executable='flight_adapter', output='screen', parameters=[adapter_params]),
        mission_runner,
    ]
    cameras = scenario['vehicle']['cameras']
    perception_nodes = []
    for name, camera in cameras.items():
        critical_nodes.append(
            Node(
                package='camera_tools',
                executable='camera_frames',
                name=f'{name}_frames',
                output='screen',
                parameters=[
                    camera['extrinsics'] | {'optical_frame': camera['expected_frame'], 'use_sim_time': use_sim_time}
                ],
            )
        )
    # The topics in camera_tools.topics belong to the camera called `camera`, so perception gets its frame.
    perception_params = {'use_sim_time': use_sim_time}
    if 'camera' in cameras:
        perception_params['optical_frame'] = cameras['camera']['expected_frame']
    for node in scenario['perception'].get('nodes', []):
        perception_nodes.append(
            Node(
                package=node['package'],
                executable=node['executable'],
                output='screen',
                parameters=[node.get('parameters', {}) | perception_params],
                respawn=True,
                respawn_delay=2.0,
            )
        )
    handlers = [
        RegisterEventHandler(
            OnProcessExit(
                target_action=node, on_exit=[EmitEvent(event=Shutdown(reason='Flight-critical ROS component exited'))]
            )
        )
        for node in critical_nodes
    ]
    handlers.append(
        RegisterEventHandler(
            OnProcessExit(
                target_action=mission_runner,
                on_exit=[OpaqueFunction(function=lambda _ctx: _cleanup_file(executor_params_file))],
            )
        )
    )
    return handlers + critical_nodes + perception_nodes
