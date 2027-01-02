#!/usr/bin/env python3
"""Resolve versioned scenario composition before starting Docker."""

import argparse
import contextlib
import copy
import difflib
import json
import math
import os
import re
import subprocess
import sys
from pathlib import Path

import yaml

import drawing
import yamlio
from px4_settings import LIMITS, POSITION_SOURCES, SIM_TRUTH_ON_A_DRONE

WORLDS = {'marker', 'default', 'aruco', 'benchmark_yard'}
ARENA_WORLDS = {'default', 'aruco'}  # The others bring a reference_marker of their own.
# scenario.py also runs without the core packages. EDRA005 checks every
# entry in this mirror against camera_tools.topics. They belong to the camera
# called `camera`; one with another name has that name in its place.
CAMERA_FIELDS = {
    'expected_frame': 'camera_optical_frame',
    'image_topic': '/camera/image_raw',
    'info_topic': '/camera/camera_info',
    'depth_topic': '/camera/depth/image_raw',
    'depth_info_topic': '/camera/depth/camera_info',
}
SCENARIO_FIELDS = (
    'schema',
    'name',
    'vehicle',
    'arena',
    'world',
    'rviz_config',
    'mission',
    'launch',
    'spawn_pose_enu',
    'marker',
    'distractors',
    'nodes',
    'perception',
    'target_map',
    'detection_errors',
    'verification',
    'evaluation',
    'graphics',
    'max_rtf',
)
VEHICLE_FIELDS = (
    'schema',
    'name',
    'based_on',
    'supervisor',
    'position',
    'simulation',
    'limits',
    'braking',
    'allowed_space',
    'shape',
    'flight',
    'cameras',
)
VEHICLE_V1_ONLY = ('model', 'airframe', 'localization')
VEHICLE_V2_ONLY = ('position', 'simulation')
VEHICLE_V1_CAMERA_ONLY = ('image_sensor', 'depth_sensor')
VEHICLE_V2_CAMERA_ONLY = ('depth',)
SHAPE_FIELDS = ('radius_m', 'feet_m', 'body_height_m')
CAN_BE_OFF = ('mission_dead_after_s', 'hover_limit_s')  # Limits of the block `flight` that 0 turns off.
# What decides where a drone stops when it brakes in level flight.
BRAKING_LIMITS = ('sideways_speed_m_s', 'sideways_acceleration_m_s2', 'jerk_m_s3', 'tilt_deg')
MARKER_FIELDS = ('dictionary', 'id', 'size_m', 'offset_enu_m', 'yaw_rad')
# An arena says all of this for the scenarios that name it.
ARENA_REPLACES = ('world', 'spawn_pose_enu', 'marker', 'distractors')
DEFAULT_PAD_HEIGHT_M = 0.02
PAINTED_MARKER_HEIGHT_M = 0.001
PAPER_SCALE = 1.25  # The white paper around a marker, compared with its coded square.
DICTIONARIES = {'DICT_4X4_50': 50, 'DICT_5X5_100': 100, 'DICT_6X6_250': 250}
DEFAULT_DICTIONARY = 'DICT_4X4_50'
DEFAULT_MARKER_ID = 7
DEFAULT_MARKER_SIZE_M = 0.5
ARUCO_NODE = ('aruco_perception', 'aruco_node')
BOX_NODE = ('pad_perception', 'box_node')
PAD_NODE = ('pad_perception', 'pad_node')
CAMERA_REQUIRED_NODES = {ARUCO_NODE, BOX_NODE, PAD_NODE}
PAD_BOXES_TOPIC = '/perception/pads/boxes'
PAD_OLD_PARAMS = ('classes', 'drawings', 'widths_m', 'heights_m')
ARUCO_DETECTIONS_TOPIC = '/perception/aruco/optical'
CRITICAL_NODES = {
    ('px4_flight_adapter', 'flight_node'),
    ('mission_executor', 'mission_runner'),
    ('camera_tools', 'camera_frames'),
}
MISSION_READY_TIMEOUT_S = 120.0
MISSION_SERVER_WAIT_TIMEOUT_S = 10.0
MISSION_GOAL_ACCEPT_TIMEOUT_S = 10.0
MISSION_DISCOVERY_TIMEOUT_S = MISSION_SERVER_WAIT_TIMEOUT_S + MISSION_GOAL_ACCEPT_TIMEOUT_S
MISSION_RESULT_BUFFER_S = 25.0
MISSION_CANCEL_TIMEOUT_S = 5.0
VERIFY_SUBPROCESS_BUFFER_S = 10.0
DEFAULT_RECOVERY_TIMEOUT_S = 65.0
# Part of recovery_timeout_s that the landing cannot count on: the drone brakes before it lands. Simulated time.
RECOVERY_BRAKING_S = 5.0
# What landing costs PX4 v1.18 multicopters in simulated time, at the defaults this platform flies.
PX4_LAND_SPEED_M_S = 0.7  # MPC_LAND_SPEED, up to MPC_LAND_ALT2 (5 m)
PX4_LAND_ALT1_M = 10.0  # PX4 speeds up between the two, to the vehicle's descent speed; counting that stretch as slow errs on the safe side
PX4_TOUCHDOWN_DETECT_S = 1.0  # multicopter land detector
PX4_DISARM_AFTER_LAND_S = 2.0  # COM_DISARM_LAND
# Braking and starting the descent. No parameter states it; SITL cancels from 2 m and 12 m took 0.6 to 1 s.
PX4_DESCENT_START_S = 1.0


class ScenarioError(ValueError):
    """A mistake in what the user wrote or selected, reported as one line without a traceback."""


def recovery_timeout_s(params):
    return float(params.get('recovery_timeout_s', DEFAULT_RECOVERY_TIMEOUT_S))


def wall_budget(seconds, max_rtf):
    """Allow extra time for slow motion. A faster speed is only a request."""
    return seconds / min(max_rtf, 1.0)


def mission_result_timeout_s(params, max_rtf):
    return (
        wall_budget(float(params['mission_timeout_s']) + recovery_timeout_s(params), max_rtf) + MISSION_RESULT_BUFFER_S
    )


def verify_mission_timeout_s(params, max_rtf):
    return (
        MISSION_READY_TIMEOUT_S
        + MISSION_DISCOVERY_TIMEOUT_S
        + mission_result_timeout_s(params, max_rtf)
        + MISSION_CANCEL_TIMEOUT_S
        + wall_budget(recovery_timeout_s(params), max_rtf)
        + VERIFY_SUBPROCESS_BUFFER_S
    )


def px4_landing_s(height, descent_speed):
    """Simulated seconds from a Land command at `height` until PX4 has disarmed."""
    low, high = min(height, PX4_LAND_ALT1_M), max(height - PX4_LAND_ALT1_M, 0.0)
    descent_s = low / min(PX4_LAND_SPEED_M_S, descent_speed) + high / descent_speed
    return PX4_DESCENT_START_S + descent_s + PX4_TOUCHDOWN_DETECT_S + PX4_DISARM_AFTER_LAND_S


def mission_height_m(params):
    heights = [params.get('takeoff_m', 0.0)]
    heights += [params[key][2] for key in ('waypoint_enu_m', 'route_waypoint_enu_m') if key in params]
    return max(heights)


def known_fields(mapping, allowed, path=''):
    for key in mapping:
        if key not in allowed:
            close = difflib.get_close_matches(str(key), allowed, n=1)
            hint = f' (did you mean {close[0]}?)' if close else ''
            raise ScenarioError(f'{path}{key}: unknown field{hint}')


def read_yaml(path, label):
    try:
        return yamlio.load_unique(path.read_text())
    except (OSError, ValueError, yaml.YAMLError) as exc:
        raise ScenarioError(f'{label}: cannot read {path}: {" ".join(str(exc).split())}') from exc


def positive(value, label):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
        raise ScenarioError(f'invalid {label}')


def identifier(value, label):
    if not isinstance(value, str) or not value.isidentifier():
        raise ScenarioError(f'{label} must be an identifier')
    return value


def package_name(value, field):
    # ament answers other names with a ValueError, and only once something looks the package up.
    if not isinstance(value, str) or not re.fullmatch(r'[A-Za-z]\w+', value, re.ASCII):
        raise ScenarioError(f'{field}: not a valid ROS package name: {value!r}')


def marker_identity(data, id_key, label):
    dictionary = data['dictionary']
    value = data[id_key]
    if (
        not isinstance(dictionary, str)
        or dictionary not in DICTIONARIES
        or type(value) is not int
        or not 0 <= value < DICTIONARIES[dictionary]
    ):
        raise ScenarioError(f'invalid {label} dictionary/id')


def package_resource(resource, label):
    if isinstance(resource, dict):
        known_fields(resource, ('package', 'name'), f'{label}.')
    if not isinstance(resource, dict) or set(resource) != {'package', 'name'}:
        raise ScenarioError(f'{label} requires exactly package and name')
    package_name(resource['package'], f'{label}.package')
    identifier(resource['name'], f'{label} name')
    return resource


def aruco_node(data):
    """The ArUco node entry in a resolved scenario's `nodes` list, or None."""
    return next((node for node in data.get('nodes', ()) if (node['package'], node['executable']) == ARUCO_NODE), None)


def _validate_pads(pads, path, root):
    """Validate pad_node's `pads:` list: one {class, file, size_m} entry per pad."""
    if not isinstance(pads, list) or not pads:
        raise ScenarioError(f'{path}: must be a non-empty list of {{class, file, size_m}}')
    seen = set()
    normalized = []
    for index, item in enumerate(pads):
        item_path = f'{path}[{index}].'
        same_fields(item, ('class', 'file', 'size_m'), item_path)
        class_id, name, size = item['class'], item['file'], item['size_m']
        if not isinstance(class_id, str) or not class_id:
            raise ScenarioError(f'{item_path}class: must be a non-empty string')
        if class_id in seen:
            raise ScenarioError(f'{item_path}class: duplicate class {class_id!r}')
        seen.add(class_id)
        if not isinstance(name, str) or not name:
            raise ScenarioError(f'{item_path}file: must be a drawing file name')
        if not finite_numbers(size, 2) or min(size) <= 0:
            raise ScenarioError(f'{item_path}size_m: must be [width, height] in metres')
        try:
            drawing.find(name, root)
        except ValueError as exc:
            raise ScenarioError(f'{item_path}file: {exc}') from exc
        normalized.append({'class': class_id, 'file': name, 'size_m': [float(size[0]), float(size[1])]})
    return normalized


def scenario_node(node, path, cameras, root):
    if not isinstance(node, dict):
        raise ScenarioError(f'{path[:-1]}: invalid node')
    known_fields(node, ('package', 'executable', 'camera', 'name', 'parameters'), path)
    package_name(node.get('package'), f'{path}package')
    identifier(node.get('executable'), f'{path}executable')
    pair = (node['package'], node['executable'])
    if pair in CRITICAL_NODES:
        raise ScenarioError('nodes cannot start a second instance of a critical node')
    if 'name' in node:
        identifier(node['name'], f'{path}name')
    if 'camera' in node:
        camera = node['camera']
        if not isinstance(camera, str) or not camera:
            raise ScenarioError(f'{path}camera: must be the name of a camera on the vehicle')
        if not cameras:
            raise ScenarioError(f'{path}camera: vehicle has no cameras')
        if camera not in cameras:
            raise ScenarioError(f'{path}camera: unknown camera {camera!r}; vehicle has {", ".join(cameras)}')
    elif pair in CAMERA_REQUIRED_NODES:
        raise ScenarioError(f'{path}camera: {node["executable"]} requires a camera')
    params = node.get('parameters', {})
    if not isinstance(params, dict):
        raise ScenarioError(f'{path}parameters must be a mapping')
    params = copy.deepcopy(params)
    if pair == PAD_NODE:
        for old_key in PAD_OLD_PARAMS:
            if old_key in params:
                raise ScenarioError(f'{path}parameters.{old_key}: use pads: [{{class, file, size_m}}, ...] instead')
        if 'pads' not in params:
            raise ScenarioError(f'{path}parameters.pads: missing; list each pad as {{class, file, size_m}}')
        params['pads'] = _validate_pads(params['pads'], f'{path}parameters.pads', root)
    for key, value in params.items():
        identifier(key, f'{path}parameter')
        if key in ('use_sim_time', 'optical_frame'):
            raise ScenarioError(f'{path}parameter {key} is runtime-owned')
        if pair == PAD_NODE and key == 'pads':
            continue
        values = value if isinstance(value, list) else [value]
        if (
            not values
            or type(values[0]) not in (bool, int, float, str)
            or any(type(item) is not type(values[0]) for item in values)
            or any(type(item) is int and not -(2**63) <= item < 2**63 for item in values)
            or any(isinstance(item, float) and not math.isfinite(item) for item in values)
        ):
            raise ScenarioError(f'invalid node parameter {key}')
    return node | {'parameters': params}


def validate_perception_executables(nodes):
    """Use the same ament package and libexec lookup as launch before teardown."""
    if not nodes:
        return
    from ament_index_python.packages import PackageNotFoundError
    from launch.substitutions import SubstitutionFailure
    from launch_ros.substitutions import ExecutableInPackage

    from launch import LaunchContext

    context = LaunchContext()
    for node in nodes:
        package, executable = node['package'], node['executable']
        try:
            ExecutableInPackage(package=package, executable=executable).perform(context)
        except (PackageNotFoundError, SubstitutionFailure) as exc:
            reason = ' '.join(str(exc).split())
            raise ScenarioError(f'node executable unavailable: {package}/{executable}: {reason}') from exc


def validate_box_models(nodes):
    """Open each trained model as box_node will, so a missing or wrong one stops the start.

    A pad_node that reads these boxes must look for classes that a model names, or it would find nothing in flight.
    """
    known = {}  # boxes topic -> the classes of the models that publish there, in their order
    for node in nodes:
        if (node['package'], node['executable']) != BOX_NODE:
            continue
        from pad_perception.model import Model

        parameters = node.get('parameters', {})
        try:
            model = Model(**{name: parameters[name] for name in ('model', 'provider', 'threads') if name in parameters})
        except ValueError as exc:
            raise ScenarioError(f'box_node: {exc}') from exc
        known.setdefault(parameters.get('boxes_topic', PAD_BOXES_TOPIC), {}).update(dict.fromkeys(model.names))
    for node in nodes:
        if (node['package'], node['executable']) != PAD_NODE:
            continue
        parameters = node.get('parameters', {})
        names = known.get(parameters.get('boxes_topic', PAD_BOXES_TOPIC))
        pad_classes = [pad['class'] for pad in parameters.get('pads', [])]
        if names and (unknown := [str(c) for c in pad_classes if c not in names]):
            raise ScenarioError(
                f'pad_node: the model on its boxes topic has no class {", ".join(unknown)}; it has {", ".join(names)}'
            )


def validate_launch(launch):
    """Find and load the file the way `ros2 launch <package> <file>` will in the core container."""
    try:
        from ament_index_python.packages import PackageNotFoundError
        from launch.launch_description_sources.python_launch_file_utilities import load_python_launch_file_as_module
        from ros2launch.api import MultipleLaunchFilesError, get_share_file_path_from_package
    except ImportError as exc:
        if os.environ.get('ROS_DISTRO'):
            raise ScenarioError(f'launch.file: cannot check it, this ROS installation is incomplete: {exc}') from exc
        # Only outside the containers; tools/demo always resolves inside core.
        print('ROS is not installed here, so the launch file was not checked, nor were the trees', file=sys.stderr)
        return

    try:
        path = get_share_file_path_from_package(package_name=launch['package'], file_name=launch['file'])
    except PackageNotFoundError as exc:
        raise ScenarioError(f'launch.package: package {launch["package"]} is not installed') from exc
    except (OSError, ValueError, MultipleLaunchFilesError) as exc:
        raise ScenarioError(f'launch.file: {" ".join(str(exc).split())}') from exc
    try:
        # stdout carries the resolved scenario, and the file may print while loading.
        with contextlib.redirect_stdout(sys.stderr):
            module = load_python_launch_file_as_module(path)
    except Exception as exc:  # This runs the user's file, which can fail in any way.
        raise ScenarioError(f'launch.file: {launch["file"]}: {" ".join(str(exc).split())}') from exc
    # generate_launch_description() is not called: it may read the run record, which is not written yet.
    if not callable(getattr(module, 'generate_launch_description', None)):
        raise ScenarioError(f'launch.file: {launch["file"]} has no generate_launch_description() function')


def validate_flight(vehicle, field):
    """Let the flight node's own code check the numbers of the vehicle, as it will when it starts."""
    try:
        from px4_flight_adapter.vehicle import check
    except ImportError:
        return  # validate_launch() says so.
    try:
        check(vehicle)
    except ValueError as exc:
        label = file_label(_find_file(vehicle['name'], None, 'vehicle'))
        raise ScenarioError(f'{field}: {label}: the flight node refuses it: {exc}') from exc


def validate_mission(mission, vehicle):
    """Let the mission runner itself load and check the mission, as it will before it accepts a flight."""
    try:
        from ament_index_python.packages import get_package_prefix, get_package_share_directory
        from launch.launch_description_sources.python_launch_file_utilities import load_python_launch_file_as_module
    except ImportError:
        return  # validate_launch() has said so.
    runner = Path(get_package_prefix('mission_executor')) / 'lib/mission_executor/mission_runner'
    launch_file = Path(get_package_share_directory('reference_missions')) / 'launch/demo.launch.py'
    launch = load_python_launch_file_as_module(str(launch_file))
    parameters = launch._write_executor_params_file(
        launch._executor_parameters(mission) | launch.mission_parameters(vehicle)
    )
    try:
        command = [runner, '--check', '--ros-args', '--log-level', 'error', '--params-file', parameters]
        result = subprocess.run(command, check=False, text=True, capture_output=True, timeout=60)
    except subprocess.TimeoutExpired as exc:
        raise ScenarioError(
            f'{mission["package"]}/config/{mission["name"]}.yaml: the check of the mission did not end within 60 s'
        ) from exc
    finally:
        os.unlink(parameters)
    if result.returncode:
        reason = result.stderr.strip() or f'mission_runner --check ended with {result.returncode}'
        raise ScenarioError(f'{mission["package"]}/config/{mission["name"]}.yaml: the mission cannot fly\n{reason}')


def check_detection_errors(data):
    if 'detection_errors' not in data:
        return
    if 'target_map' not in data:
        raise ScenarioError('detection_errors requires target_map')
    if data['launch'] != {'package': 'reference_missions', 'file': 'demo.launch.py'}:
        raise ScenarioError('detection_errors requires reference_missions/demo.launch.py')
    plan = data['detection_errors']
    if not isinstance(plan, dict):
        raise ScenarioError('detection_errors must be a mapping')
    kind = plan.get('kind')
    kinds = ('offset', 'drift', 'duplicate', 'drop', 'no_orientation')
    if kind not in kinds:
        raise ScenarioError(f'detection_errors.kind: expected one of {", ".join(kinds)}')
    allowed = ['kind', 'between_s']
    if kind in ('offset', 'duplicate', 'drift'):
        allowed.append('x_m_s' if kind == 'drift' else 'x_m')
    allowed.extend(('share', 'seed') if 'share' in plan else ('every', 'burst'))
    known_fields(plan, allowed, 'detection_errors.')

    def number(x):
        return type(x) in (float, int) and math.isfinite(x)

    for key in ('x_m', 'x_m_s'):
        if key in allowed and (not number(plan.get(key)) or plan[key] == 0):
            raise ScenarioError(f'detection_errors.{key}: expected a finite nonzero number')
    if 'share' in plan:
        if not number(plan['share']) or not 0 < plan['share'] <= 1:
            raise ScenarioError('detection_errors.share: expected a fraction above 0 and at most 1')
        if type(plan.get('seed', 0)) is not int:
            raise ScenarioError('detection_errors.seed: expected an integer')
    every, burst = plan.get('every', 1), plan.get('burst', 1)
    if type(every) is not int or every < 1:
        raise ScenarioError('detection_errors.every: expected a positive integer')
    if type(burst) is not int or not 1 <= burst <= every:
        raise ScenarioError('detection_errors.burst: expected an integer from 1 to every')
    times = plan.get('between_s', [0, 1])
    if not isinstance(times, list) or len(times) != 2 or not all(map(number, times)) or not 0 <= times[0] < times[1]:
        raise ScenarioError('detection_errors.between_s: expected [start, end] with 0 <= start < end')
    print(f'WARNING: adding simulated detection errors: {plan}', file=sys.stderr)


def resolve_target_map(data, definition, mission_label):
    """Fill in every number of the target map, if the scenario asks for one. The mission file may give numbers too."""
    if 'target_map' not in data and 'target_map' not in definition:
        return
    try:
        from target_map import settings
    except ImportError:  # outside the core image: the package is in the source tree
        sys.path.append(str(Path(__file__).resolve().parents[1] / 'src/target_map'))
        try:
            from target_map import settings
        except ImportError as exc:
            raise ScenarioError('target_map: the package target_map is not installed') from exc
    try:
        own = settings.check_block(definition.get('target_map'), f'{mission_label}: target_map')
        if 'target_map' not in data:
            print(
                f'WARNING: {mission_label}: target_map has numbers, but the scenario has no target_map block, '
                'so no map runs',
                file=sys.stderr,
            )
            return
        if not isinstance(data['target_map'], dict):
            raise ScenarioError('target_map: must be a mapping of names to values')
        if 'detections' not in data['target_map'] and 'detections' not in own:
            raise ScenarioError(
                f'target_map.detections: missing; name the Detection3DArray topic, such as {ARUCO_DETECTIONS_TOPIC}'
            )
        data['target_map'] = settings.complete(own, data['target_map'])  # the scenario wins
    except ValueError as exc:
        raise ScenarioError(str(exc)) from exc
    for line in settings.warnings(settings.parse(data['target_map'])):
        print(f'WARNING: {line}', file=sys.stderr)


def aruco_identity(config, marker):
    params = {
        'dictionary': config.get('dictionary', DEFAULT_DICTIONARY),
        'target_id': config.get('target_id', DEFAULT_MARKER_ID),
        'marker_size_m': config.get('marker_size_m', DEFAULT_MARKER_SIZE_M),
    }
    marker_identity(params, 'target_id', 'perception')
    positive(params['marker_size_m'], 'perception marker_size_m')
    params['marker_size_m'] = float(params['marker_size_m'])
    # An arena lists what is in the world; what the detector looks for is its own setting.
    if marker is not None and (
        params['dictionary'] != marker['dictionary']
        or params['target_id'] != marker['id']
        or not math.isclose(params['marker_size_m'], float(marker['size_m']), rel_tol=0.0, abs_tol=1e-9)
    ):
        raise ScenarioError('ArUco perception dictionary, target_id and marker_size_m must match marker')
    return params


def _translate_scenario(data, name, label, cameras, mission_definition):
    """Translate a scenario file once: schema 2 becomes schema 3, mixed files are refused."""
    if data['schema'] == 3:
        if 'perception' in data:
            if 'nodes' in data:
                raise ScenarioError('cannot use both perception and nodes; list aruco_node under nodes: instead')
            perc = data['perception']
            if not isinstance(perc, dict):
                raise ScenarioError('perception must be a mapping')
            kind = perc.get('kind')
            if kind is None and ('package' in perc or 'executable' in perc):
                raise ScenarioError(
                    'perception shorthand belongs to scenario schema 2; use top-level nodes: instead '
                    '(cannot mix schema 2 and schema 3)'
                )
            if kind in ('custom', 'none'):
                raise ScenarioError(
                    f'perception.kind: {kind} belongs to scenario schema 2; '
                    'use top-level nodes: instead (cannot mix schema 2 and schema 3)'
                )
            if kind != 'aruco':
                raise ScenarioError(
                    'perception.kind: only aruco is supported in schema 3; use nodes: for other programs'
                )
        return data

    # Schema 2 -> schema 3 translation.
    if 'nodes' in data:
        raise ScenarioError('nodes: belongs to scenario schema 3; set schema: 3 (cannot mix schema 2 and schema 3)')
    if 'perception' in data and isinstance(data['perception'], dict):
        perc = data['perception']
        check_nodes = (
            perc.get('nodes') if isinstance(perc.get('nodes'), list) else ([perc] if 'kind' not in perc else [])
        )
        for entry in check_nodes:
            if isinstance(entry, dict):
                for field in ('camera', 'name'):
                    if field in entry:
                        raise ScenarioError(
                            f'perception.{field}: belongs to scenario schema 3; set schema: 3 and use top-level nodes: '
                            '(cannot mix schema 2 and schema 3)'
                        )
    print(
        f'WARNING: {label}: scenario schema 2 is old; set schema: 3, use top-level nodes: '
        'with camera: and set target_map.detections (docs/scenarios.md)',
        file=sys.stderr,
    )
    data['schema'] = 3
    if 'perception' in data:
        perc = data.pop('perception')
        if not isinstance(perc, dict):
            raise ScenarioError('perception must be a mapping')
        shorthand = 'kind' not in perc
        if shorthand:
            known_fields(perc, ('kind', 'package', 'executable', 'parameters'), 'perception.')
            perc = {'kind': 'custom', 'nodes': [perc]}
        kind = perc['kind']
        if kind == 'none':
            known_fields(perc, ('kind',), 'perception.')
            data['nodes'] = []
        elif kind == 'aruco':
            known_fields(perc, ('kind', 'dictionary', 'target_id', 'marker_size_m'), 'perception.')
            data['perception'] = perc
        elif kind == 'custom':
            known_fields(perc, ('kind', 'nodes'), 'perception.')
            raw_nodes = perc.get('nodes')
            if not isinstance(raw_nodes, list) or not raw_nodes:
                raise ScenarioError('custom perception requires a non-empty nodes list')
            if not cameras:
                raise ScenarioError('perception requires a camera')
            translated = []
            for entry in raw_nodes:
                if not isinstance(entry, dict):
                    raise ScenarioError('invalid perception node')
                item = copy.deepcopy(entry)
                if 'camera' in cameras:
                    item['camera'] = 'camera'
                translated.append(item)
            data['nodes'] = translated
        else:
            raise ScenarioError('unknown perception kind')
    if (
        'target_map' in data
        and isinstance(data['target_map'], dict)
        and 'detections' not in data['target_map']
        and 'detections' not in (mission_definition.get('target_map') or {})
    ):
        data['target_map'] = data['target_map'] | {'detections': ARUCO_DETECTIONS_TOPIC}
    return data


def resolve_nodes(data, cameras, marker, root):
    if 'perception' in data:
        perc = data.pop('perception')
        known_fields(perc, ('kind', 'dictionary', 'target_id', 'marker_size_m', 'camera'), 'perception.')
        cam = perc.get('camera', 'camera')
        if not cameras:
            raise ScenarioError('perception requires a camera')
        if not isinstance(cam, str) or cam not in cameras:
            raise ScenarioError(
                f'perception: ArUco uses the camera called {cam}, but the vehicle has {", ".join(cameras)}'
            )
        raw_nodes = [
            {
                'package': ARUCO_NODE[0],
                'executable': ARUCO_NODE[1],
                'camera': cam,
                'parameters': {key: value for key, value in perc.items() if key not in ('kind', 'camera')},
            }
        ]
    else:
        raw_nodes = data.get('nodes', [])
        if not isinstance(raw_nodes, list):
            raise ScenarioError('nodes must be a list')
    nodes = [scenario_node(node, f'nodes[{index}].', cameras, root) for index, node in enumerate(raw_nodes)]
    seen_aruco = False
    box_cameras = {}
    for node in nodes:
        pair = (node['package'], node['executable'])
        if pair == ARUCO_NODE:
            if seen_aruco:
                raise ScenarioError('nodes cannot publish duplicate ArUco observation streams')
            seen_aruco = True
            identity = aruco_identity(node['parameters'], marker)
            node['parameters'] = node['parameters'] | identity
        elif pair == BOX_NODE:
            topic = node['parameters'].get('boxes_topic', PAD_BOXES_TOPIC)
            box_cameras.setdefault(topic, set()).add(node['camera'])
    for node in nodes:
        if (node['package'], node['executable']) == PAD_NODE:
            topic = node['parameters'].get('boxes_topic', PAD_BOXES_TOPIC)
            cams = box_cameras.get(topic)
            if cams and node['camera'] not in cams:
                raise ScenarioError(f'pad_node and box_node on {topic} must use the same camera')
    return nodes


def resolve_verification(config):
    if not isinstance(config, dict):
        raise ScenarioError('verification must be a mapping')
    known_fields(config, ('expect_flight', 'reason'), 'verification.')
    if not isinstance(config.get('expect_flight'), bool):
        raise ScenarioError('verification.expect_flight must be a boolean')
    if not config['expect_flight'] or 'reason' in config:
        reason = config.get('reason')
        if not isinstance(reason, str) or not reason.strip():
            raise ScenarioError('verification.reason must be a non-empty string')
    return config


def resolve_evaluation(config, aruco):
    if not isinstance(config, dict):
        raise ScenarioError('evaluation must be a mapping')
    known_fields(config, ('ground_truth', 'expect_target', 'targets'), 'evaluation.')
    truth = config.get('ground_truth', False)
    expect = config.get('expect_target', truth and aruco)
    if not isinstance(truth, bool) or not isinstance(expect, bool):
        raise ScenarioError('evaluation ground_truth and expect_target must be booleans')
    targets = config.get('targets', ['reference_marker'] if expect and aruco else [])
    if not isinstance(targets, list) or (expect and not targets):
        raise ScenarioError('evaluation targets must be a list and non-empty when expect_target is true')
    for target in targets:
        identifier(target, 'evaluation target')
    if truth and expect and aruco and 'reference_marker' not in targets:
        raise ScenarioError('ArUco evaluation targets must include reference_marker')
    return config | {'ground_truth': truth, 'expect_target': expect, 'targets': targets}


def mission_resource(package, name):
    package_name(package, 'mission.package')
    identifier(name, 'mission name')
    try:
        from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
    except ImportError:
        share = Path(__file__).resolve().parents[1] / 'src' / package
    else:
        try:
            share = Path(get_package_share_directory(package))
        except PackageNotFoundError as exc:
            raise ScenarioError(f'mission.package: package {package} is not installed') from exc
    path = share / 'config' / f'{name}.yaml'
    if not path.is_file():
        raise ScenarioError(f'mission resource unavailable: {package}/config/{name}.yaml')
    definition = read_yaml(path, 'mission resource')
    label = f'{package}/config/{name}.yaml'
    if isinstance(definition, dict):
        if 'plugins' in definition:
            raise ScenarioError(
                f"{label}: plugins: remove it; the nodes of the mission's own package are always loaded, "
                'and other packages go into `packages`'
            )
        known_fields(definition, ('tree', 'package', 'parameters', 'packages', 'target_map'), f'{label}: ')
    if (
        not isinstance(definition, dict)
        or not isinstance(definition.get('tree'), str)
        or not isinstance(definition.get('parameters'), dict)
    ):
        raise ScenarioError('invalid mission resource')
    identifier(definition['tree'], 'tree ID')
    packages = definition.setdefault('packages', [])
    if not isinstance(packages, list):
        raise ScenarioError(f'{label}: packages: must be a list of package names')
    for item in packages:
        package_name(item, f'{label}: packages')
    return definition


def schema_is(data, *known):
    return type(data.get('schema')) is int and data['schema'] in known  # In Python, True == 1.


def _find_file(name, root, kind='scenario'):
    folder = {'scenario': '', 'arena': 'arenas', 'vehicle': '../vehicles'}[kind]
    if root is not None:
        return Path(root) / folder / f'{name}.yaml'
    search = os.environ.get('REFERENCE_SCENARIO_PATH', '')
    directories = dict.fromkeys(Path(item).resolve() for item in search.split(os.pathsep) if item)
    own = Path(__file__).resolve().parents[1] / 'scenarios'
    if kind == 'vehicle' and directories:
        directories[own] = None  # A workspace adds vehicles to the platform's.
    if not directories:
        shipped = (own / folder).resolve()
        if not (shipped / f'{name}.yaml').is_file():
            raise unknown_name(name, [path.stem for path in shipped.glob('*.yaml')], kind)
        return shipped / f'{name}.yaml'
    files = {}
    for directory in dict.fromkeys((item / folder).resolve() for item in directories):
        for path in sorted(directory.glob('*.yaml')):
            # A drone gets its vehicles/ as a folder, and the image may have the same files.
            if path.stem in files and (kind != 'vehicle' or path.read_bytes() != files[path.stem].read_bytes()):
                raise ScenarioError(f'Duplicate {kind} name {path.stem!r}: {files[path.stem]} and {path}')
            files[path.stem] = path
    if name not in files:
        raise unknown_name(name, files, kind)
    return files[name]


def unknown_name(name, known, kind):
    close = difflib.get_close_matches(name, known, n=1)
    hint = f' (did you mean {close[0]}?)' if close else ''
    return ScenarioError(f'Unknown {kind} {name!r}{hint}; available: {", ".join(sorted(known))}')


def file_label(path):
    root = Path(__file__).resolve().parents[1]
    return str(path.relative_to(root) if path.is_relative_to(root) else path)


def load_scenario(name, *, root=None, preflight=False, drone=False, **overrides):
    """Resolve a scenario. `preflight` also looks up what only the installed core packages know."""
    identifier(name, 'scenario name')
    path = _find_file(name, root)
    label = file_label(path)
    data = read_yaml(path, label)
    if overrides.get('arena') is not None:
        find_arena(overrides['arena'], root, '--arena')  # A wrong option is not a mistake in the scenario file.
    if overrides.get('vehicle') is not None:
        chosen = find_vehicle(overrides['vehicle'], '--vehicle', simulated=not drone)
        if preflight:
            validate_flight(chosen, '--vehicle')
    try:
        resolved = _resolve(name, data, root=root, label=label, drone=drone, **overrides)
        if preflight:
            validate_flight(resolved['vehicle'], 'vehicle')
            validate_perception_executables(resolved['nodes'])
            validate_box_models(resolved['nodes'])
            validate_launch(resolved['launch'])
            validate_mission(resolved['mission'], resolved['vehicle'])
    except ScenarioError as exc:
        raise ScenarioError(f'{label}: {exc}') from exc
    return resolved


def same_fields(mapping, fields, path):
    """Require exactly these fields. `path` is empty for the file itself, or ends in a dot."""
    if not isinstance(mapping, dict):
        raise ScenarioError(f'{path[:-1] or "the file"} must be a mapping')
    known_fields(mapping, fields, path)
    for field in fields:
        if field not in mapping:
            raise ScenarioError(f'{path}{field}: missing')


def positive_fields(mapping, fields, path):
    same_fields(mapping, fields, path)
    for field, value in mapping.items():
        if not finite_numbers([value], 1) or value <= 0:
            raise ScenarioError(f'{path}{field} must be a number above 0, not {value!r}')


def check_flight(flight):
    """The platform's own x500 has every number, so it says which ones exist."""
    default = yamlio.load_unique(_find_file('x500', None, 'vehicle').read_text())['flight']
    if not isinstance(flight, dict):
        raise ScenarioError('flight: must be a mapping')
    known_fields(flight, default, 'flight.')
    for field, value in flight.items():
        if field in CAN_BE_OFF:
            if not finite_numbers([value], 1) or value < 0:
                raise ScenarioError(f'flight.{field} must be a number, or 0 for no limit, not {value!r}')
        else:
            positive_fields({field: value}, (field,), 'flight.')
    return default | flight


def check_braking(vehicle, base, own):
    """Braking numbers hold only for the limits they were measured with."""
    limits, braking = vehicle['limits'], vehicle['braking']
    same_fields(braking, ('divisor_m_s2', 'lead_s', 'measured_with'), 'braking.')
    positive_fields({k: braking[k] for k in ('divisor_m_s2', 'lead_s')}, ('divisor_m_s2', 'lead_s'), 'braking.')
    positive_fields(braking['measured_with'], BRAKING_LIMITS, 'braking.measured_with.')
    changed = {field for field in BRAKING_LIMITS if limits[field] != braking['measured_with'][field]}
    if not own:
        changed |= {field for field in LIMITS if limits[field] != base['limits'][field]}
    if changed:
        raise ScenarioError(
            f'braking: no numbers that were measured with this {" and ".join(f for f in LIMITS if f in changed)}. '
            'Measure where the drone stops from 3 m/s and from its highest speed with these limits, and write '
            'divisor_m_s2, lead_s and measured_with into this file (docs/vehicles.md#braking-numbers)'
        )


def _check_camera_name(name, prefix='cameras'):
    # The name becomes part of ROS topics and frames.
    if not isinstance(name, str) or not re.fullmatch(r'[a-z][a-z0-9]*(_[a-z0-9]+)*', name):
        raise ScenarioError(f'{prefix}.{name}: a camera name has small letters, digits and single underscores')


def _refuse_mixed_vehicle(given):
    v2 = given['schema'] == 2
    other = 1 if v2 else 2
    fields = VEHICLE_V1_ONLY if v2 else VEHICLE_V2_ONLY
    for field in fields:
        if field in given:
            where = 'position.sources' if field == 'localization' else 'simulation'
            hint = f'move it under {where}' if v2 else 'set schema: 2 and update old fields'
            raise ScenarioError(
                f'{field}: belongs to vehicle schema {other}; {hint} (cannot mix schema 1 and schema 2)'
            )
    if isinstance(given.get('cameras'), dict):
        cam_fields = VEHICLE_V1_CAMERA_ONLY if v2 else VEHICLE_V2_CAMERA_ONLY
        cam_hint = ('' if v2 else 'set schema: 2 and ') + 'move sensor names under simulation.cameras'
        for cam_name, cam in given['cameras'].items():
            if isinstance(cam, dict):
                for field in cam_fields:
                    if field in cam:
                        raise ScenarioError(
                            f'cameras.{cam_name}.{field}: belongs to vehicle schema {other}; '
                            f'{cam_hint} (cannot mix schema 1 and schema 2)'
                        )


def _translate_vehicle(given, name, label):
    """Translate a vehicle file once: schema 1 becomes schema 2, mixed files are refused."""
    if not isinstance(given, dict):
        raise ScenarioError('the file must be a mapping')
    if not schema_is(given, 1, 2) or given.get('name') != name:
        raise ScenarioError(f'schema must be 2 and name must be {name}')
    _refuse_mixed_vehicle(given)
    if given['schema'] == 2:
        known_fields(given, VEHICLE_FIELDS)
        return copy.deepcopy(given)
    known_fields(given, (*[f for f in VEHICLE_FIELDS if f not in VEHICLE_V2_ONLY], *VEHICLE_V1_ONLY))
    print(
        f'WARNING: {label}: vehicle schema 1 is old; set schema: 2, use position.sources '
        'and move model, airframe and sensors under simulation (docs/vehicles.md)',
        file=sys.stderr,
    )
    out = {k: copy.deepcopy(v) for k, v in given.items() if k not in (*VEHICLE_V1_ONLY, 'cameras')}
    out['schema'] = 2
    if 'localization' in given:
        loc = given['localization']
        if loc == 'gps':
            out['position'] = {'sources': ['gps']}
        elif loc == 'vision':
            out['position'] = {'sources': ['sim_truth']}
        else:
            raise ScenarioError(f'localization: must be gps or vision, not {loc!r}')
    sim = {}
    if 'model' in given:
        sim['model'] = copy.deepcopy(given['model'])
    if 'airframe' in given:
        sim['airframe'] = given['airframe']
    if 'cameras' in given:
        raw_cameras = given['cameras']
        if not isinstance(raw_cameras, dict):
            raise ScenarioError('cameras: must be a mapping from names to cameras')
        new_cameras, sim_cameras = {}, {}
        for cam_name, cam in raw_cameras.items():
            _check_camera_name(cam_name)
            path = f'cameras.{cam_name}.'
            if not isinstance(cam, dict):
                raise ScenarioError(f'{path[:-1]}: must be a mapping with image_sensor')
            known_fields(cam, ('image_sensor', 'depth_sensor', 'mount'), path)
            for field in ('image_sensor', 'depth_sensor'):
                if field == 'depth_sensor' and field not in cam:
                    continue
                if not isinstance(cam.get(field), str) or not cam[field]:
                    raise ScenarioError(f'{path}{field}: must be the name of a sensor in the model')
            entry = {}
            if 'mount' in cam:
                entry['mount'] = copy.deepcopy(cam['mount'])
            if 'depth_sensor' in cam:
                entry['depth'] = True
            new_cameras[cam_name] = entry
            sim_cameras[cam_name] = (
                {'image': cam['image_sensor'], 'depth': cam['depth_sensor']}
                if 'depth_sensor' in cam
                else cam['image_sensor']
            )
        out['cameras'] = new_cameras
        sim['cameras'] = sim_cameras
    if sim:
        out['simulation'] = sim
    return out


def _check_position(position):
    same_fields(position, ('sources',), 'position.')
    sources = position['sources']
    if not isinstance(sources, list) or not sources or any(not isinstance(s, str) for s in sources):
        raise ScenarioError('position.sources: must be a non-empty list of position sources')
    for source in sources:
        if source not in POSITION_SOURCES:
            raise ScenarioError(
                f'position.sources: {source!r} is not supported yet; only {", ".join(POSITION_SOURCES)} can be checked'
            )
    if len(sources) != len(set(sources)):
        raise ScenarioError('position.sources: duplicate position source')
    if len(sources) > 1:
        raise ScenarioError('position.sources: gps and sim_truth cannot be combined')


def _normalize_simulation(sim):
    if sim is None:
        return None
    if not isinstance(sim, dict):
        raise ScenarioError('simulation: must be a mapping')
    known_fields(sim, ('model', 'airframe', 'cameras'), 'simulation.')
    for field in ('model', 'airframe'):
        if field not in sim:
            raise ScenarioError(f'simulation.{field}: missing')
    if isinstance(sim['model'], dict):
        package_resource(sim['model'], 'simulation.model')
    else:
        identifier(sim['model'], 'simulation.model')
    if type(sim['airframe']) is not int or sim['airframe'] <= 0:
        raise ScenarioError("simulation.airframe: must be the number of one of PX4's airframes, such as 4001")
    raw_cameras = sim.get('cameras', {})
    if not isinstance(raw_cameras, dict):
        raise ScenarioError('simulation.cameras: must be a mapping from camera names to sensors')
    sim_cameras = {}
    for cam_name, spec in raw_cameras.items():
        _check_camera_name(cam_name, 'simulation.cameras')
        path = f'simulation.cameras.{cam_name}'
        if isinstance(spec, str):
            if not spec:
                raise ScenarioError(f'{path}: must be the name of a sensor in the model')
            sim_cameras[cam_name] = {'image': spec}
        elif isinstance(spec, dict):
            known_fields(spec, ('image', 'depth'), f'{path}.')
            if not isinstance(spec.get('image'), str) or not spec['image']:
                raise ScenarioError(f'{path}.image: must be the name of a sensor in the model')
            if 'depth' in spec and (not isinstance(spec['depth'], str) or not spec['depth']):
                raise ScenarioError(f'{path}.depth: must be the name of a sensor in the model')
            sim_cameras[cam_name] = dict(spec)
        else:
            raise ScenarioError(f'{path}: must be a sensor name or {{image, depth}}')
    return sim | {'cameras': sim_cameras}


def resolve_cameras(cameras, sim_cameras=None, *, simulated=False):
    if not isinstance(cameras, dict):
        raise ScenarioError('cameras: must be a mapping from names to cameras')
    resolved = {}
    for name, camera in cameras.items():
        _check_camera_name(name)
        path = f'cameras.{name}.'
        if not isinstance(camera, dict):
            raise ScenarioError(f'{path[:-1]}: must be a mapping')
        known_fields(camera, ('mount', 'depth'), path)
        if 'mount' in camera:
            mount = camera['mount']
            same_fields(mount, ('position_m', 'rpy_deg'), path + 'mount.')
            for key, axes in (('position_m', 'forward, left, up'), ('rpy_deg', 'roll, pitch, yaw')):
                if not finite_numbers(mount[key], 3):
                    raise ScenarioError(f'{path}mount.{key}: must be three finite numbers [{axes}]')
        if 'depth' in camera and not isinstance(camera['depth'], bool):
            raise ScenarioError(f'{path}depth: must be a boolean')
        if simulated:
            if name not in sim_cameras:
                raise ScenarioError(f'simulation.cameras.{name}: missing sensor mapping for camera {name}')
            sim_cam = sim_cameras[name]
            if camera.get('depth') is True and 'depth' not in sim_cam:
                raise ScenarioError(f'simulation.cameras.{name}.depth: missing depth sensor for camera {name}')
            if camera.get('depth') is False and 'depth' in sim_cam:
                raise ScenarioError(f'{path}depth: is false, but simulation.cameras.{name} names a depth sensor')
            has_depth = camera.get('depth') is True or 'depth' in sim_cam
        else:
            has_depth = camera.get('depth') is True
        entry = dict(camera)
        if has_depth:
            entry['depth'] = True
        resolved[name] = entry | {
            field: value.replace('camera', name, 1)
            for field, value in CAMERA_FIELDS.items()
            if has_depth or not field.startswith('depth_')
        }
    if simulated:
        for name in sim_cameras:
            if name not in cameras:
                raise ScenarioError(f'simulation.cameras.{name}: no such camera in cameras')
    return resolved


def _merge_vehicle(name, given, above, label):
    given = _translate_vehicle(given, name, label)
    if 'based_on' not in given:
        return None, given
    parent = given['based_on']
    if parent in above:
        circle = above[above.index(parent) :]
        raise ScenarioError(
            f'based_on: {" and ".join(circle)} {"are based on each other" if circle[1:] else "is based on itself"}'
        )
    try:
        base = _read_vehicle(parent, above)
    except ScenarioError as exc:
        raise ScenarioError(f'based_on: {exc}') from exc
    merged = copy.deepcopy(base) | given
    for field in ('limits', 'allowed_space', 'shape', 'flight'):
        if isinstance(given.get(field), dict):
            merged[field] = base[field] | given[field]
    if 'simulation' in given:
        if given['simulation'] is None:
            merged['simulation'] = None
        elif isinstance(given['simulation'], dict) and isinstance(base.get('simulation'), dict):
            merged['simulation'] = base['simulation'] | given['simulation']
    if given.get('cameras') == {} and isinstance(merged.get('simulation'), dict):
        own_sim = given.get('simulation')
        if not isinstance(own_sim, dict) or 'cameras' not in own_sim:
            merged['simulation'] = merged['simulation'] | {'cameras': {}}
    del merged['based_on']
    return base, merged


def _read_vehicle(name, above=()):
    if not isinstance(name, str) or not name.isidentifier():
        raise ScenarioError(f'must be the name of a vehicle file, not {name!r}')
    path = _find_file(name, None, 'vehicle')
    label = file_label(path)
    given = read_yaml(path, label)
    try:
        base, vehicle = _merge_vehicle(name, given, (*above, name), label)
        vehicle.setdefault('flight', {})
        vehicle.setdefault('position', {'sources': ['gps']})
        required = [field for field in VEHICLE_FIELDS if field not in ('based_on', 'simulation')]
        for field in required:
            if field not in vehicle:
                raise ScenarioError(f'{field}: missing')
        known_fields(vehicle, [field for field in VEHICLE_FIELDS if field != 'based_on'])
        if vehicle['supervisor'] != 'nobody':
            raise ScenarioError(f'supervisor: {vehicle["supervisor"]} cannot take over yet. Only nobody is supported')
        _check_position(vehicle['position'])
        if 'simulation' in vehicle:
            vehicle['simulation'] = _normalize_simulation(vehicle['simulation'])
        positive_fields(vehicle['limits'], LIMITS, 'limits.')
        check_braking(vehicle, base, 'braking' in given)
        space = vehicle['allowed_space']
        positive_fields(
            space,
            ('radius_m', 'min_height_m', 'max_height_m', 'low_height_m', 'low_sideways_m', 'low_speed_m_s'),
            'allowed_space.',
        )
        if space['min_height_m'] >= space['max_height_m']:
            raise ScenarioError('allowed_space.max_height_m: must be above min_height_m')
        same_fields(vehicle['shape'], SHAPE_FIELDS, 'shape.')
        positive_fields({key: vehicle['shape'][key] for key in SHAPE_FIELDS[:2]}, SHAPE_FIELDS[:2], 'shape.')
        height = vehicle['shape']['body_height_m']
        if not finite_numbers([height], 1) or height < 0:  # 0: base_link is the origin of the model
            raise ScenarioError(f'shape.body_height_m must be a number of metres, 0 or more, not {height!r}')
        vehicle['flight'] = check_flight(vehicle['flight'])
        resolve_cameras(vehicle['cameras'])
    except ScenarioError as exc:
        raise ScenarioError(f'{label}: {exc}') from exc
    return vehicle


def load_vehicle(name, *, simulated=True):
    """The vehicle as every part of the platform uses it, and as the run record keeps it."""
    vehicle = _read_vehicle(name)
    label = file_label(_find_file(name, None, 'vehicle'))
    del vehicle['schema']
    sim = vehicle.get('simulation')
    try:
        if simulated and sim is None:
            raise ScenarioError('simulation: missing; add a simulation block to fly this vehicle in the simulator')
        if sim is not None:
            if isinstance(sim['model'], dict):
                sim = sim | {'model': sim['model']['name'], 'model_package': sim['model']['package']}
            else:
                sim = sim | {'model_package': None}
            vehicle['simulation'] = sim
        vehicle['cameras'] = resolve_cameras(
            vehicle['cameras'], sim['cameras'] if sim is not None else None, simulated=simulated
        )
    except ScenarioError as exc:
        raise ScenarioError(f'{label}: {exc}') from exc
    return vehicle


def find_vehicle(name, field, *, simulated=True):
    try:
        return load_vehicle(name, simulated=simulated)
    except ScenarioError as exc:
        raise ScenarioError(f'{field}: {exc}') from exc


def finite_numbers(value, count):
    return (
        isinstance(value, list)
        and len(value) == count
        and not any(isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x) for x in value)
    )


def arena_place(item, path, default_height):
    """Fill in and check where a takeoff point or an object is, in the arena's own frame."""
    if not finite_numbers(item.get('position_enu_m'), 2):
        raise ScenarioError(f'{path}position_enu_m: must be [east, north] in metres')
    item.setdefault('height_m', default_height)
    if not finite_numbers([item['height_m']], 1) or item['height_m'] < 0:
        raise ScenarioError(f'{path}height_m: must be a number of metres, 0 or more')
    item.setdefault('yaw_rad', 0.0)
    if not finite_numbers([item['yaw_rad']], 1):
        raise ScenarioError(f'{path}yaw_rad: must be an angle in radians')


def pad_sides(item):
    """The width and height of an object's pad in metres, or None for an object without a pad."""
    if 'drawing' in item:
        return tuple(item['drawing']['size_m'])
    return (item['pad_size_m'],) * 2 if 'pad_size_m' in item else None


def arena_drawing(item, path, root):
    """A pad with a drawing is as large as the drawing, so it has no size of its own and no marker."""
    for field in ('pad_size_m', 'marker'):
        if field in item:
            raise ScenarioError(f'{path}{field}: a drawing takes the place of the marker and gives the pad its size')
    same_fields(item['drawing'], ('file', 'size_m'), f'{path}drawing.')
    size = item['drawing']['size_m']
    if not finite_numbers(size, 2) or min(size) <= 0:
        raise ScenarioError(f'{path}drawing.size_m: must be [width, height] in metres')
    try:
        drawing.find(item['drawing']['file'], root)
    except ValueError as exc:
        raise ScenarioError(f'{path}drawing.file: {exc}') from exc


def arena_object(item, path, root):
    if not isinstance(item, dict):
        raise ScenarioError(f'{path[:-1]}: must be a mapping')
    known_fields(item, ('name', 'position_enu_m', 'height_m', 'yaw_rad', 'pad_size_m', 'marker', 'drawing'), path)
    identifier(item.get('name'), f'{path}name')
    if 'drawing' in item:
        arena_drawing(item, path, root)
    is_pad = 'pad_size_m' in item or 'drawing' in item
    if not is_pad and 'marker' not in item:
        raise ScenarioError(f'{path}marker: an object needs a marker, a pad_size_m or both, or a drawing')
    arena_place(item, path, DEFAULT_PAD_HEIGHT_M if is_pad else PAINTED_MARKER_HEIGHT_M)
    if item['height_m'] == 0:
        raise ScenarioError(f'{path}height_m: must be above 0; leave it out for an object on the ground')
    if 'pad_size_m' in item and (not finite_numbers([item['pad_size_m']], 1) or item['pad_size_m'] <= 0):
        raise ScenarioError(f'{path}pad_size_m: must be a length above 0')
    if 'marker' not in item:
        return
    marker = item['marker']
    if not isinstance(marker, dict):
        raise ScenarioError(f'{path}marker: must be a mapping')
    known_fields(marker, ('dictionary', 'id', 'size_m'), f'{path}marker.')
    marker.setdefault('dictionary', DEFAULT_DICTIONARY)
    marker.setdefault('size_m', DEFAULT_MARKER_SIZE_M)
    if 'id' not in marker:
        raise ScenarioError(f'{path}marker.id: is required')
    marker_identity(marker, 'id', f'{path}marker')
    positive(marker['size_m'], f'{path}marker.size_m')
    if is_pad and marker['size_m'] * PAPER_SCALE > item['pad_size_m'] + 1e-9:
        raise ScenarioError(
            f'{path}pad_size_m: a {marker["size_m"]:g} m marker and its white border need a pad of '
            f'{marker["size_m"] * PAPER_SCALE:g} m or more'
        )


def _check_arena(name, arena, root):
    if not isinstance(arena, dict):
        raise ScenarioError('must be a mapping')
    known_fields(arena, ('schema', 'name', 'world', 'takeoff', 'objects', 'landing_pad'))
    if not schema_is(arena, 1):
        raise ScenarioError('schema: must be 1')
    if arena.get('name') != name:
        raise ScenarioError(f'name: must be {name}')
    takeoff, objects = arena.get('takeoff'), arena.get('objects')
    if not isinstance(takeoff, dict):
        raise ScenarioError('takeoff: must be a mapping with position_enu_m')
    known_fields(takeoff, ('position_enu_m', 'height_m', 'yaw_rad'), 'takeoff.')
    arena_place(takeoff, 'takeoff.', 0.0)
    if not isinstance(objects, list):
        raise ScenarioError('objects: must be a list')
    names = set()
    for index, item in enumerate(objects):
        arena_object(item, f'objects[{index}].', root)
        if item['name'] in names:
            raise ScenarioError(f'objects[{index}].name: {item["name"]} is used twice')
        names.add(item['name'])
    if 'landing_pad' in arena and not any(
        item['name'] == arena['landing_pad'] and (('marker' in item and 'pad_size_m' in item) or 'drawing' in item)
        for item in objects
    ):
        raise ScenarioError('landing_pad: expected a pad with a marker or a drawing')


def pad_frame(pad, position):
    """How far a position is from the centre of a pad, along its width and along its height."""
    east, north = (a - b for a, b in zip(position, pad['position_enu_m'], strict=True))
    cos, sin = math.cos(pad['yaw_rad']), math.sin(pad['yaw_rad'])
    return abs(east * cos + north * sin), abs(north * cos - east * sin)


def pad_margin(pad, position):
    """How far a position is beyond the edge of a pad. Below 0 on the pad."""
    return max(away - side / 2 for away, side in zip(pad_frame(pad, position), pad_sides(pad), strict=True))


def pads_overlap(one, other):
    # Two rectangles are apart when a line along a side of either one separates them. Touching is fine.
    turn = one['yaw_rad'] - other['yaw_rad']
    cos, sin = abs(math.cos(turn)), abs(math.sin(turn))

    def may_overlap(a, b):
        width, height = pad_sides(b)
        reach = (width * cos + height * sin) / 2, (width * sin + height * cos) / 2
        return all(
            away < side / 2 + far - 1e-9
            for away, side, far in zip(pad_frame(a, b['position_enu_m']), pad_sides(a), reach, strict=True)
        )

    return may_overlap(one, other) and may_overlap(other, one)


def check_objects(objects, flat_ground):
    pads = []
    for index, item in enumerate(objects):
        if pad_sides(item) is None:
            if flat_ground and item['height_m'] > PAINTED_MARKER_HEIGHT_M:
                raise ScenarioError(
                    f'objects[{index}].height_m: a marker without a pad would float here; '
                    'add pad_size_m to raise it, or leave out height_m'
                )
            continue
        for pad in pads:
            if pads_overlap(pad, item):
                raise ScenarioError(f'objects[{index}].position_enu_m: {item["name"]} overlaps {pad["name"]}')
        pads.append(item)


def check_takeoff(takeoff, objects, flat_ground, shape):
    """Refuse a start inside a pad, over its edge or in the air: the drone falls and can turn over."""
    height = takeoff['height_m']
    held = height == 0 or not flat_ground
    for item in objects:
        if pad_sides(item) is None:
            continue
        beyond_edge = pad_margin(item, takeoff['position_enu_m'])
        on_top = beyond_edge <= -shape['feet_m']
        if height < item['height_m'] and beyond_edge < shape['radius_m']:
            advice = f'use {item["height_m"]:g} to start on it' if on_top else 'move the takeoff point away'
            raise ScenarioError(f'takeoff.height_m: the drone would start inside {item["name"]}; {advice}')
        held = held or (on_top and math.isclose(height, item['height_m']))
    if not held:
        raise ScenarioError(
            f'takeoff.height_m: nothing holds the drone at {height:g} m; use the height of a pad and stay '
            f'{shape["feet_m"]:g} m or more inside its edge, or start on the ground'
        )


def find_arena(name, root, field):
    if not isinstance(name, str) or not name.isidentifier():
        raise ScenarioError(f'{field}: must be the name of an arena without .yaml, such as pads')
    try:
        return _find_file(name, root, 'arena')
    except ScenarioError as exc:
        raise ScenarioError(f'{field}: {exc}') from exc


def load_arena(name, root, shape):
    path = find_arena(name, root, 'arena')
    label = file_label(path)
    arena = read_yaml(path, label)
    try:
        _check_arena(name, arena, root)
        arena['world'], arena['world_package'] = resolve_world(arena.get('world'), ARENA_WORLDS)
        # Only an external world can have ground or buildings that hold something higher up.
        flat_ground = arena['world_package'] in (None, 'reference_sim')
        check_objects(arena['objects'], flat_ground)
        check_takeoff(arena['takeoff'], arena['objects'], flat_ground, shape)
    except ScenarioError as exc:
        raise ScenarioError(f'arena: {label}: {exc}') from exc
    del arena['schema']
    return arena


def resolve_world(selected, available=WORLDS):
    if isinstance(selected, dict):
        resource = package_resource(selected, 'world')
        return resource['name'], resource['package']
    world = 'marker' if selected == 'edra_marker' else selected
    if not isinstance(world, str) or world not in available:
        known = isinstance(world, str) and world in WORLDS
        problem = 'not for arenas, it brings its own marker:' if known else 'unknown world'
        raise ScenarioError(f'world: {problem} {world!r}; available: {", ".join(sorted(available))}')
    return world, None if world == 'default' else 'reference_sim'


def resolve_marker(data):
    configured_marker = 'marker' in data
    marker = data.setdefault('marker', {})
    if not isinstance(marker, dict):
        raise ScenarioError('invalid marker configuration')
    known_fields(marker, MARKER_FIELDS, 'marker.')
    marker.setdefault('dictionary', DEFAULT_DICTIONARY)
    marker.setdefault('id', DEFAULT_MARKER_ID)
    marker.setdefault('size_m', DEFAULT_MARKER_SIZE_M)
    # An external world places its own marker. Project and stock worlds keep the spawn-relative fixture.
    if data['world_package'] in (None, 'reference_sim'):
        marker.setdefault('offset_enu_m', [0, 0, 0.001])
        marker.setdefault('yaw_rad', 0.0)
    # The sim preflight reads the SDF; tell it when a configured marker must exist there.
    if configured_marker:
        marker['required'] = True
    marker_identity(marker, 'id', 'marker')
    positive(marker.get('size_m'), 'marker size_m')
    offset = marker.get('offset_enu_m', [0, 0, 0])
    if (
        not isinstance(offset, list)
        or len(offset) != 3
        or any(isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x) for x in offset)
    ):
        raise ScenarioError('invalid marker offset_enu_m')
    yaw = marker.get('yaw_rad', 0.0)
    if isinstance(yaw, bool) or not isinstance(yaw, (int, float)) or not math.isfinite(yaw):
        raise ScenarioError('invalid marker yaw_rad')
    return marker


def check_distractors(data, marker, aruco):
    distractors = data.setdefault('distractors', [])
    if not isinstance(distractors, list):
        raise ScenarioError('distractors must be a list')
    aruco_params = aruco['parameters'] if aruco is not None else {}
    for index, item in enumerate(distractors):
        if not isinstance(item, dict):
            raise ScenarioError('invalid distractor')
        known_fields(item, MARKER_FIELDS, f'distractors[{index}].')
        item.setdefault('dictionary', DEFAULT_DICTIONARY)
        if 'id' not in item:
            raise ScenarioError('distractor id is required')
        marker_identity(item, 'id', 'distractor')
        if (
            'target_id' in aruco_params
            and item['id'] == aruco_params['target_id']
            and item['dictionary'] == aruco_params.get('dictionary')
        ):
            raise ScenarioError('distractor must not match perception target identity')
        if item['id'] == marker['id'] and item['dictionary'] == marker['dictionary']:
            raise ScenarioError('distractor must have a different marker identity')
        positive(item.get('size_m'), 'distractor size_m')
        xyz = item.get('offset_enu_m')
        if (
            not isinstance(xyz, list)
            or len(xyz) != 3
            or any(isinstance(x, bool) or not isinstance(x, (float, int)) or not math.isfinite(x) for x in xyz)
        ):
            raise ScenarioError('invalid distractor offset_enu_m')
        angle = item.get('yaw_rad', 0.0)
        if isinstance(angle, bool) or not isinstance(angle, (float, int)) or not math.isfinite(angle):
            raise ScenarioError('invalid distractor yaw_rad')


def _resolve(
    name,
    data,
    *,
    root=None,
    label='',
    drone=False,
    vehicle=None,
    arena=None,
    world=None,
    max_rtf=None,
    mission=None,
    profile=None,
    camera_resolution=None,
    shadows=None,
    gui_size=None,
    rviz=None,
):
    if isinstance(data, dict) and schema_is(data, 1):
        raise ScenarioError('schema 1 is unsupported. Set schema: 3 and move mission values under mission.parameters')
    if not isinstance(data, dict) or not schema_is(data, 2, 3) or data.get('name') != name:
        raise ScenarioError('unsupported or mismatched scenario schema/name')
    data = copy.deepcopy(data)
    if 'world_package' in data:
        raise ScenarioError('world_package: specify external worlds with world: {package, name}')
    if 'camera' in data:
        raise ScenarioError('camera: comes from the vehicle now; remove it')
    known_fields(data, SCENARIO_FIELDS)
    data['vehicle'] = find_vehicle(data.get('vehicle') if vehicle is None else vehicle, 'vehicle', simulated=not drone)
    cameras = data['vehicle']['cameras']
    takeoff_height = 0.0
    if 'arena' in data:
        for field in ARENA_REPLACES:
            if field in data:
                raise ScenarioError(f'{field}: comes from the arena; remove it, or remove arena')
        if world is not None:
            raise ScenarioError('--world: this scenario names an arena, which has its own world')
        data['arena'] = load_arena(data['arena'] if arena is None else arena, root, data['vehicle']['shape'])
        data['world'] = data['arena'].pop('world')
        data['world_package'] = data['arena'].pop('world_package')
        takeoff = data['arena']['takeoff']
        takeoff_height = takeoff['height_m']
        data['spawn_pose_enu'] = [*takeoff['position_enu_m'], takeoff_height, 0, 0, takeoff['yaw_rad']]
    elif arena is not None:
        raise ScenarioError('--arena: this scenario names a world, not an arena')
    else:
        # The scenario's own world is checked even when --world replaces it.
        if isinstance(data.get('world'), dict):
            known_fields(data['world'], ('package', 'name'), 'world.')
        data['world'], data['world_package'] = resolve_world(world if world is not None else data.get('world'))
    data['rviz_config'] = package_resource(
        data.get('rviz_config', {'package': 'reference_bringup', 'name': 'mission'}), 'rviz_config'
    )
    chosen = data.get('mission')
    if not isinstance(chosen, dict):
        raise ScenarioError('missing mission')
    known_fields(chosen, ('name', 'package', 'parameters'), 'mission.')
    base_package = chosen.get('package', 'reference_missions')
    base_name = chosen.get('name', 'waypoint')
    base_definition = mission_resource(base_package, base_name)
    raw_overrides = chosen.get('parameters', {})
    if not isinstance(raw_overrides, dict):
        raise ScenarioError('mission parameters must be a mapping')
    unknown_base = sorted(map(str, set(raw_overrides) - set(base_definition['parameters'])))
    if unknown_base:
        raise ScenarioError(f'unknown mission parameters for {base_package}/{base_name}: {", ".join(unknown_base)}')

    package = base_package
    name = mission or base_name
    definition = base_definition if name == base_name else mission_resource(package, name)
    overrides = raw_overrides if name == base_name else {}
    params = definition['parameters'] | overrides
    positive_flight_keys = {
        'takeoff_m',
        'hold_s',
        'mission_timeout_s',
        'recovery_timeout_s',
    }
    vector_flight_keys = {'waypoint_enu_m', 'route_waypoint_enu_m'}
    unsupported_flight_keys = {'waypoints_enu_m'}
    # The flight node had these for all goals. Now every goal has its own, and nothing reads them.
    goal_ports = {'tolerance_m': 'tolerance', 'timeout_s': 'timeout'}
    for key, value in params.items():
        identifier(key, 'mission parameter')
        if key in unsupported_flight_keys:
            raise ScenarioError(f'unsupported mission parameter {key}')
        if key in goal_ports:
            raise ScenarioError(
                f'mission parameter {key} no longer has any effect; '
                f"set the port {goal_ports[key]} of the flight nodes in the mission's tree instead"
            )
        if key in vector_flight_keys:
            if (
                not isinstance(value, list)
                or len(value) != 3
                or any(isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x) for x in value)
            ):
                raise ScenarioError(f'invalid {key}')
            if value[2] <= 0:
                raise ScenarioError('invalid mission altitude')
            continue
        if key in positive_flight_keys:
            positive(value, f'mission {key}')
            continue
        default_val = definition['parameters'][key]
        if isinstance(default_val, bool):
            if not isinstance(value, bool):
                raise ScenarioError(f'invalid mission {key}: expected bool')
        elif isinstance(default_val, (int, float)):
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                raise ScenarioError(f'invalid mission {key}')
        elif isinstance(default_val, str):
            if not isinstance(value, str) or not value:
                raise ScenarioError(f'invalid mission {key}: expected non-empty string')
        else:
            raise ScenarioError(
                f'unsupported list mission parameter {key}'
                if isinstance(default_val, list)
                else f'unsupported mission parameter type for {key}'
            )
    expanded_keys = []
    for key in params:
        if key == 'waypoint_enu_m':
            expanded_keys.extend(('x', 'y', 'z'))
        elif key == 'route_waypoint_enu_m':
            expanded_keys.extend(('route_x', 'route_y', 'route_z'))
        else:
            expanded_keys.append(key)
    if len(expanded_keys) != len(set(expanded_keys)):
        raise ScenarioError('mission parameters produce duplicate blackboard keys')
    positive(params.get('mission_timeout_s'), 'mission mission_timeout_s')
    data['mission'] = {
        'name': name,
        'package': package,
        'tree': definition['tree'],
        'parameters': params,
        'packages': definition['packages'],
    }
    data = _translate_scenario(data, data['name'], label or f'scenarios/{data["name"]}.yaml', cameras, definition)
    resolve_target_map(data, definition, f'{package}/config/{name}.yaml')
    data.setdefault('launch', {'package': 'reference_missions', 'file': 'demo.launch.py'})
    if not isinstance(data['launch'], dict):
        raise ScenarioError('launch must be a mapping')
    known_fields(data['launch'], ('package', 'file'), 'launch.')
    package_name(data['launch'].get('package'), 'launch.package')
    launch_file = data['launch'].get('file')
    if not isinstance(launch_file, str) or '/' in launch_file or not launch_file.endswith('.launch.py'):
        raise ScenarioError('launch file must be a package-local .launch.py resource')
    check_detection_errors(data)
    spawn = data.setdefault('spawn_pose_enu', [0, 0, 0, 0, 0, 0])
    if (
        not isinstance(spawn, list)
        or len(spawn) != 6
        or any(isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x) for x in spawn)
    ):
        raise ScenarioError('invalid spawn_pose_enu')
    marker = None if 'arena' in data else resolve_marker(data)
    if marker is None and isinstance(data.get('evaluation'), dict):
        for field in ('expect_target', 'targets'):
            if field in data['evaluation']:
                raise ScenarioError(f'evaluation.{field}: comes from the arena; only ground_truth can be set')
    data['nodes'] = resolve_nodes(data, cameras, marker, root)
    aruco = aruco_node(data)
    data['verification'] = resolve_verification(data.get('verification', {'expect_flight': True}))
    data['evaluation'] = resolve_evaluation(data.get('evaluation', {}), aruco is not None and marker is not None)
    if marker is not None:
        check_distractors(data, marker, aruco)
    cap = max_rtf if max_rtf is not None else data.get('max_rtf', 1.0)
    if isinstance(cap, bool) or not isinstance(cap, (int, float)) or not math.isfinite(cap) or not 0.25 <= cap <= 5:
        raise ScenarioError('max_rtf must be between 0.25 and 5.0')
    data['max_rtf'] = cap
    height = mission_height_m(params) + takeoff_height
    recovery = recovery_timeout_s(params)
    landing = px4_landing_s(height, data['vehicle']['limits']['descent_speed_m_s'])
    minimum = RECOVERY_BRAKING_S + landing
    if recovery < minimum:
        where = (
            'mission.parameters' if 'recovery_timeout_s' in overrides else f'{package}/config/{name}.yaml: parameters'
        )
        value = f'{recovery:g} s' if 'recovery_timeout_s' in params else f'the default {recovery:g} s'
        raise ScenarioError(
            f'{where}.recovery_timeout_s: {value} is too short to land from {height:g} m; '
            f'use at least {math.ceil(minimum)} s (in simulated time, PX4 brakes for up to {RECOVERY_BRAKING_S:g} s '
            f'and then takes {landing:.1f} s to descend, touch down and disarm)'
        )
    explicit_profile = profile is not None
    scenario_graphics = data.get('graphics', {})
    if not isinstance(scenario_graphics, dict):
        raise ScenarioError('graphics must be a mapping')
    graphics_fields = ('camera_resolution', 'shadows', 'gui_size', 'rviz')
    known_fields(scenario_graphics, ('profile', *graphics_fields), 'graphics.')
    profile = profile or scenario_graphics.get('profile', 'normal')
    identifier(profile, 'graphics profile')
    profile_path = Path(__file__).resolve().parents[1] / 'profiles' / f'{profile}.yaml'
    settings = read_yaml(profile_path, 'graphics.profile')
    if isinstance(settings, dict):
        known_fields(settings, ('schema', 'name', *graphics_fields), f'profiles/{profile}.yaml: ')
    if not isinstance(settings, dict) or not schema_is(settings, 1) or settings.get('name') != profile:
        raise ScenarioError('invalid graphics profile')
    graphics = {k: v for k, v in settings.items() if k not in ('schema', 'name')}
    graphics.update(data.get('graphics', {}))
    # An explicitly chosen profile replaces the scenario's graphics settings.
    if explicit_profile:
        graphics = {k: v for k, v in settings.items() if k not in ('schema', 'name')}
    for key, value in [
        ('camera_resolution', camera_resolution),
        ('shadows', shadows),
        ('gui_size', gui_size),
        ('rviz', rviz),
    ]:
        if value is not None:
            graphics[key] = value
    if graphics.get('camera_resolution') not in ('stock', '720p', '360p'):
        raise ScenarioError('invalid camera_resolution')
    if not isinstance(graphics.get('shadows'), bool) or not isinstance(graphics.get('rviz'), bool):
        raise ScenarioError('shadows and rviz must be booleans')
    size = graphics.get('gui_size')
    if size not in ([1280, 720], [960, 540]):
        raise ScenarioError('gui_size must be [1280, 720] or [960, 540]')
    data['graphics'] = graphics | {'profile': profile}
    return data


# From a Gazebo camera, which looks along its x axis, to ROS's optical frame, which looks along z. (w, x, y, z).
OPTICAL_FROM_SENSOR = (0.5, -0.5, 0.5, -0.5)


def quaternion_from_rpy(roll, pitch, yaw):
    """[x, y, z, w] of SDF's roll, pitch and yaw: about the fixed X, then Y, then Z axis."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return [
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    ]


def optical_frame_pose(mount):
    """Where a camera's optical frame sits on base_link, from `mount`. In simulation prepare_sim.py reads the model."""
    x, y, z, w = quaternion_from_rpy(*map(math.radians, mount['rpy_deg']))
    ow, ox, oy, oz = OPTICAL_FROM_SENSOR
    return {
        'translation': [float(value) for value in mount['position_m']],
        'rotation_xyzw': [
            w * ox + x * ow + y * oz - z * oy,
            w * oy - x * oz + y * ow + z * ox,
            w * oz + x * oy - y * ox + z * ow,
            w * ow - x * ox - y * oy - z * oz,
        ],
    }


def on_drone(data):
    """The run record for a drone: nobody publishes the simulator's clock, and no model says where a camera sits."""
    if 'detection_errors' in data:
        raise ScenarioError('detection_errors: only for the simulator; remove it for a drone')
    if 'sim_truth' in data['vehicle']['position']['sources']:
        raise ScenarioError(SIM_TRUTH_ON_A_DRONE)
    data['vehicle'].pop('simulation', None)
    for name, camera in data['vehicle']['cameras'].items():
        if 'mount' not in camera:
            raise ScenarioError(
                f'vehicle: {data["vehicle"]["name"]} does not say where its camera {name} sits. Measure it on the drone '
                f'and add cameras.{name}.mount with position_m and rpy_deg to the vehicle file (docs/vehicles.md#cameras)'
            )
        camera['extrinsics'] = optical_frame_pose(camera['mount'])
    return data | {'use_sim_time': False, 'max_rtf': 1.0}


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('name', nargs='?', default='x500_down')
    parser.add_argument('--vehicle', help='Another vehicle: the name of a file in vehicles/')
    parser.add_argument('--arena', help='Another arena for a scenario that names one')
    parser.add_argument('--world', choices=sorted(WORLDS | {'edra_marker'}))
    parser.add_argument('--mission', help='Installed mission configuration name')
    parser.add_argument('--max-rtf', type=float)
    parser.add_argument('--profile', choices=['normal', 'fast'])
    parser.add_argument('--camera-resolution', choices=['stock', '720p', '360p'])
    parser.add_argument('--shadows', choices=['on', 'off'])
    parser.add_argument('--gui-size', choices=['1280x720', '960x540'])
    parser.add_argument('--no-rviz', action='store_true', default=None)
    parser.add_argument('--drone', action='store_true', help='for the computer on a drone, without a simulator')
    args = parser.parse_args()
    try:
        data = load_scenario(
            args.name,
            vehicle=args.vehicle,
            arena=args.arena,
            world=args.world,
            max_rtf=args.max_rtf,
            mission=args.mission,
            profile=args.profile,
            camera_resolution=args.camera_resolution,
            shadows=None if args.shadows is None else args.shadows == 'on',
            gui_size=None if args.gui_size is None else list(map(int, args.gui_size.split('x'))),
            rviz=None if args.no_rviz is None else False,
            preflight=True,
            drone=args.drone,
        )
        if args.drone:
            data = on_drone(data)
    except ScenarioError as exc:
        parser.exit(2, f'{exc}\n')
    print(json.dumps(data, sort_keys=True))
