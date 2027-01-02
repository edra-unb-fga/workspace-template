"""Scenario owns the persistent ROS graph; missions are explicit action requests."""

import atexit
import contextlib
import json
import math
import os
import tempfile
import time
from pathlib import Path

import yaml
from flight_interfaces.msg import VehicleState
from flight_interfaces.srv import LandNow
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.ros_adapters import get_ros_node
from rcl_interfaces.srv import GetParameters
from rclpy.parameter import parameter_value_to_python

from camera_tools.topics import CAMERA_IMAGE_TOPIC, CAMERA_INFO_TOPIC, DEPTH_IMAGE_TOPIC, DEPTH_INFO_TOPIC
from launch import LaunchDescription
from node_tools.qos import FLIGHT
from node_tools.service import RepeatableRequest
from px4_flight_adapter.vehicle import flight_parameters, mission_parameters

# No mission of the flight node, or a pilot or PX4 flies.
OVER = (VehicleState.PHASE_IDLE, VehicleState.PHASE_HANDED_OVER)
ASK_AGAIN_S = 1.0
# For the first state. The flight node sends 5 a second, also without PX4.
FIRST_STATE_S = 5.0
READ_BACK_S = 60.0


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


class _Ending:
    """Ends everything when a program that the flight needs has exited, but lets the flight node land first."""

    def __init__(self, context):
        self.state = None
        self.asked = -math.inf
        self.limit = float(LaunchConfiguration('landing_timeout_s').perform(context))
        node = get_ros_node(context)
        node.create_subscription(VehicleState, 'flight/state', self._hear, FLIGHT)
        self.land_now = node.create_client(LandNow, 'flight/land_now')
        self.landing = RepeatableRequest(node, self.land_now, LandNow.Request())

    def _hear(self, state):
        self.state = state

    def at_once(self, context, name):
        # Only an exception gives the launch an error exit code. When somebody stops it, the programs exit as well.
        if not context.is_shutdown:
            raise RuntimeError(
                f'{name} has exited, and the flight needs it; run tools/demo restart-core before the next mission'
            )

    def after_landing(self, context, name, since=None):
        now, state = time.monotonic(), self.state
        since = now if since is None else since
        over = state is not None and state.phase in OVER
        if over or context.is_shutdown or (state and state.mission_ending):
            self.landing.forget()
        if over or context.is_shutdown or now - since > (self.limit if state else FIRST_STATE_S):
            return self.at_once(context, name)
        # A request can get lost. Repeating it does no harm, and the flight node refuses it when a pilot flies.
        if not (state and state.mission_ending) and now - self.asked >= ASK_AGAIN_S:
            self.asked = now
            self.landing.request.reason = f'{name} has exited'
            self.landing.ask()
        return [TimerAction(period=0.2, actions=[OpaqueFunction(function=self.after_landing, args=[name, since])])]


class _ReadBack:
    """Asks the flight node which numbers it has, and starts the mission program only when all are right."""

    def __init__(self, context, vehicle, given, then):
        node = get_ros_node(context)
        self.log, self.vehicle, self.given, self.then = node.get_logger(), vehicle, given, then
        # Reading parameters has no side effect. Use the service directly so we can drop a lost request.
        client = node.create_client(GetParameters, 'flight_node/get_parameters')
        self.read = RepeatableRequest(node, client, GetParameters.Request(names=list(given)))
        self.problem = None  # until it has answered
        self.until = time.monotonic() + READ_BACK_S

    def ask(self, _context):
        if self.problem is None and time.monotonic() > self.until:
            self.read.forget()
            self.problem = 'the flight node did not say which numbers it has'
        if self.problem:
            raise RuntimeError(self.problem)
        if self.problem == '':
            return self.then
        if (pending := self.read.ask()) is not None:
            pending.add_done_callback(self._hear)
        return [TimerAction(period=0.2, actions=[OpaqueFunction(function=self.ask)])]

    def _hear(self, future):
        if self.problem is not None:  # a second answer
            return
        # When the node does not know one of the names, it may leave all values out.
        values = [parameter_value_to_python(value) for value in future.result().values]
        has = dict(zip(self.given, values, strict=False))
        text = ', '.join(
            f'{key} {value:g}' if isinstance(value, float) else f'{key} {value}' for key, value in has.items()
        )
        self.log.info(f'flight_node runs with: {text}')
        wrong = [f'{key} {has.get(key)}, not {value}' for key, value in self.given.items() if has.get(key) != value]
        if wrong:
            self.problem = (
                f'the flight node does not have the numbers of the vehicle {self.vehicle}: {"; ".join(wrong)}'
            )
            self.log.error(self.problem)  # At once: a launch that somebody stops does not ask again.
        else:
            self.log.info(f'the flight node has all {len(self.given)} numbers of the vehicle {self.vehicle}')
            self.problem = ''


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'use_sim_time',
                default_value='true',
                choices=['true', 'false'],
                description='Use an externally supplied ROS /clock',
            ),
            DeclareLaunchArgument(
                'landing_timeout_s',
                # Braking (10 s) and landing from 20 m (25 s), in a simulator at a quarter of real time, and some more.
                default_value='150',
                description='After another program has exited in flight: how long the flight node has to land (wall time)',
            ),
            OpaqueFunction(function=_launch_nodes),
        ]
    )


def _launch_nodes(context):
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context) == 'true'
    scenario = json.loads(Path('/run/reference/scenario.json').read_text())
    mission = scenario['mission']
    vehicle = scenario['vehicle']
    numbers = flight_parameters(vehicle)
    executor_params_file = _write_executor_params_file(
        _executor_parameters(mission, use_sim_time) | mission_parameters(vehicle)
    )
    atexit.register(_cleanup_file, executor_params_file)
    mission_runner = Node(
        package='mission_executor',
        executable='mission_runner',
        output='screen',
        parameters=[executor_params_file],
    )
    ending = _Ending(context)
    flight_node = Node(
        package='px4_flight_adapter',
        executable='flight_node',
        output='screen',
        parameters=[numbers | {'use_sim_time': use_sim_time}],
    )
    critical_nodes = {'flight_node': flight_node, 'mission_runner': mission_runner}
    cameras = vehicle['cameras']
    for name, camera in cameras.items():
        critical_nodes[f'{name}_frames'] = Node(
            package='camera_tools',
            executable='camera_frames',
            name=f'{name}_frames',
            output='screen',
            parameters=[
                camera['extrinsics'] | {'optical_frame': camera['expected_frame'], 'use_sim_time': use_sim_time}
            ],
        )
    scenario_nodes = []
    for node in scenario.get('nodes', []):
        params = {
            key: json.dumps(value) if isinstance(value, list) and value and isinstance(value[0], dict) else value
            for key, value in node.get('parameters', {}).items()
        } | {'use_sim_time': use_sim_time}
        remappings = []
        if 'camera' in node:
            camera = cameras[node['camera']]
            params['optical_frame'] = camera['expected_frame']
            if node['camera'] != 'camera':
                remappings = [
                    (CAMERA_IMAGE_TOPIC, camera['image_topic']),
                    (CAMERA_INFO_TOPIC, camera['info_topic']),
                ]
                if 'depth_topic' in camera:
                    remappings += [
                        (DEPTH_IMAGE_TOPIC, camera['depth_topic']),
                        (DEPTH_INFO_TOPIC, camera['depth_info_topic']),
                    ]
        kwargs = {
            'package': node['package'],
            'executable': node['executable'],
            'output': 'screen',
            'parameters': [params],
            'respawn': True,
            'respawn_delay': 2.0,
        }
        if 'name' in node:
            kwargs['name'] = node['name']
        if remappings:
            kwargs['remappings'] = remappings
        scenario_nodes.append(Node(**kwargs))
    # Not a critical node: without the map the flight goes on, and the mission is told that the map is not usable.
    map_nodes = []
    if 'target_map' in scenario:
        settings = scenario['target_map'].copy()
        if 'detection_errors' in scenario:
            if not use_sim_time:
                raise ValueError('detection_errors requires use_sim_time:=true')
            source = settings['detections']
            settings['detections'] = source + '/with_errors'
            root = os.environ.get('REFERENCE_PLATFORM_ROOT', '/opt/reference')
            plan = json.dumps(scenario['detection_errors'])
            cmd = ['python3', f'{root}/tools/detection_errors.py', source, settings['detections'], plan]
            map_nodes.append(ExecuteProcess(cmd=[*cmd, '--ros-args', '-p', 'use_sim_time:=true'], output='screen'))
        map_nodes.append(
            Node(
                package='target_map',
                executable='target_map',
                output='screen',
                parameters=[{'settings': json.dumps(settings), 'use_sim_time': use_sim_time}],
                respawn=True,
                respawn_delay=2.0,
            )
        )
    # Only for people who watch. Nothing in a flight waits for it. It needs no clock, and /clock would cost it more
    # processor time than its work.
    view = Node(package='target_map', executable='mission_view', output='screen', respawn=True, respawn_delay=2.0)
    handlers = [
        RegisterEventHandler(
            OnProcessExit(
                target_action=node,
                on_exit=[
                    OpaqueFunction(
                        function=ending.at_once if node is flight_node else ending.after_landing, args=[name]
                    )
                ],
            )
        )
        for name, node in critical_nodes.items()
    ]
    handlers.append(
        RegisterEventHandler(
            OnProcessExit(
                target_action=mission_runner,
                on_exit=[OpaqueFunction(function=lambda _ctx: _cleanup_file(executor_params_file))],
            )
        )
    )
    read_back = OpaqueFunction(function=_ReadBack(context, vehicle['name'], numbers, [mission_runner]).ask)
    at_once = [node for node in critical_nodes.values() if node is not mission_runner]
    return handlers + at_once + scenario_nodes + map_nodes + [view, read_back]
