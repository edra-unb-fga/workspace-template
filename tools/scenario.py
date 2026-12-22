#!/usr/bin/env python3
"""Resolve versioned scenario composition before starting Docker."""

import argparse
import copy
import json
import math
import os
import warnings
from pathlib import Path

import yamlio

VEHICLES = {'gz_x500', 'gz_x500_mono_cam', 'gz_x500_mono_cam_down', 'gz_x500_depth'}
WORLDS = {'marker', 'default', 'aruco', 'benchmark_yard'}
CAMERAS = {'gz_x500': 'none', 'gz_x500_mono_cam': 'mono', 'gz_x500_mono_cam_down': 'mono', 'gz_x500_depth': 'depth'}
# scenario.py also runs without the core packages. EDRA005 checks every
# entry in this mirror against camera_tools.topics.
CAMERA_FIELDS = {
    'expected_frame': 'camera_optical_frame',
    'image_topic': '/camera/image_raw',
    'info_topic': '/camera/camera_info',
    'depth_topic': '/camera/depth/image_raw',
    'depth_info_topic': '/camera/depth/camera_info',
}
DICTIONARIES = {'DICT_4X4_50': 50, 'DICT_5X5_100': 100, 'DICT_6X6_250': 250}
DEFAULT_DICTIONARY = 'DICT_4X4_50'
DEFAULT_MARKER_ID = 7
DEFAULT_MARKER_SIZE_M = 0.5
ARUCO_NODE = ('aruco_perception', 'aruco_node')
CRITICAL_NODES = {
    ('px4_flight_adapter', 'flight_adapter'),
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


def recovery_timeout_s(params):
    return float(params.get('recovery_timeout_s', DEFAULT_RECOVERY_TIMEOUT_S))


def mission_result_timeout_s(params):
    return float(params['mission_timeout_s']) + recovery_timeout_s(params) + MISSION_RESULT_BUFFER_S


def verify_mission_timeout_s(params):
    return (
        MISSION_READY_TIMEOUT_S
        + MISSION_DISCOVERY_TIMEOUT_S
        + mission_result_timeout_s(params)
        + MISSION_CANCEL_TIMEOUT_S
        + recovery_timeout_s(params)
        + VERIFY_SUBPROCESS_BUFFER_S
    )


def positive(value, label):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
        raise ValueError(f'invalid {label}')


def identifier(value, label):
    if not isinstance(value, str) or not value.isidentifier():
        raise ValueError(f'{label} must be an identifier')
    return value


def marker_identity(data, id_key, label):
    dictionary = data['dictionary']
    value = data[id_key]
    if (
        not isinstance(dictionary, str)
        or dictionary not in DICTIONARIES
        or type(value) is not int
        or not 0 <= value < DICTIONARIES[dictionary]
    ):
        raise ValueError(f'invalid {label} dictionary/id')


def package_resource(resource, label):
    if not isinstance(resource, dict) or set(resource) != {'package', 'name'}:
        raise ValueError(f'{label} requires exactly package and name')
    identifier(resource['package'], f'{label} package')
    identifier(resource['name'], f'{label} name')
    return resource


def perception_node(node):
    if not isinstance(node, dict) or set(node) - {'package', 'executable', 'parameters'}:
        raise ValueError('invalid perception node')
    identifier(node.get('package'), 'perception package')
    identifier(node.get('executable'), 'perception executable')
    if (node['package'], node['executable']) in CRITICAL_NODES:
        raise ValueError('perception cannot start a second instance of a critical node')
    params = node.get('parameters', {})
    if not isinstance(params, dict):
        raise ValueError('perception parameters must be a mapping')
    for key, value in params.items():
        identifier(key, 'perception parameter')
        if key in ('use_sim_time', 'optical_frame'):
            raise ValueError(f'perception parameter {key} is runtime-owned')
        values = value if isinstance(value, list) else [value]
        if (
            not values
            or type(values[0]) not in (bool, int, float, str)
            or any(type(item) is not type(values[0]) for item in values)
            or any(type(item) is int and not -(2**63) <= item < 2**63 for item in values)
            or any(isinstance(item, float) and not math.isfinite(item) for item in values)
        ):
            raise ValueError(f'invalid perception parameter {key}')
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
            raise ValueError(f'perception executable unavailable: {package}/{executable}: {exc}') from exc


def aruco_identity(config, marker):
    params = {
        'dictionary': config.get('dictionary', DEFAULT_DICTIONARY),
        'target_id': config.get('target_id', DEFAULT_MARKER_ID),
        'marker_size_m': config.get('marker_size_m', DEFAULT_MARKER_SIZE_M),
    }
    marker_identity(params, 'target_id', 'perception')
    positive(params['marker_size_m'], 'perception marker_size_m')
    params['marker_size_m'] = float(params['marker_size_m'])
    if (
        params['dictionary'] != marker['dictionary']
        or params['target_id'] != marker['id']
        or not math.isclose(params['marker_size_m'], float(marker['size_m']), rel_tol=0.0, abs_tol=1e-9)
    ):
        raise ValueError('ArUco perception dictionary, target_id and marker_size_m must match marker')
    return params


def resolve_perception(config, marker):
    if not isinstance(config, dict):
        raise ValueError('perception must be a mapping')
    if 'kind' not in config:
        config = {'kind': 'custom', 'nodes': [config]}
    kind = config['kind']
    if kind == 'none':
        if set(config) != {'kind'}:
            raise ValueError('unexpected fields for perception kind none')
        return {'kind': kind, 'nodes': []}
    if kind == 'custom':
        nodes = config.get('nodes')
        if set(config) != {'kind', 'nodes'} or not isinstance(nodes, list) or not nodes:
            raise ValueError('custom perception requires a non-empty nodes list')
        nodes = [perception_node(node) for node in nodes]
    elif kind == 'aruco':
        if set(config) - {'kind', 'dictionary', 'target_id', 'marker_size_m'}:
            raise ValueError('unexpected ArUco perception fields')
        nodes = [
            {
                'package': ARUCO_NODE[0],
                'executable': ARUCO_NODE[1],
                'parameters': {key: value for key, value in config.items() if key != 'kind'},
            }
        ]
    else:
        raise ValueError('unknown perception kind')
    identity = {}
    for node in nodes:
        if (node['package'], node['executable']) == ARUCO_NODE:
            if identity:
                raise ValueError('perception cannot publish duplicate ArUco observation streams')
            identity = aruco_identity(node['parameters'], marker)
            node['parameters'] = node['parameters'] | identity
    return {'kind': kind, **identity, 'nodes': nodes}


def resolve_verification(config):
    if not isinstance(config, dict) or set(config) - {'expect_flight', 'reason'}:
        raise ValueError('invalid verification fields')
    if not isinstance(config.get('expect_flight'), bool):
        raise ValueError('verification.expect_flight must be a boolean')
    if not config['expect_flight'] or 'reason' in config:
        reason = config.get('reason')
        if not isinstance(reason, str) or not reason.strip():
            raise ValueError('verification.reason must be a non-empty string')
    return config


def resolve_evaluation(config, aruco):
    if not isinstance(config, dict):
        raise ValueError('evaluation must be a mapping')
    if set(config) - {'ground_truth', 'expect_target', 'targets'}:
        raise ValueError('invalid evaluation fields')
    truth = config.get('ground_truth', False)
    expect = config.get('expect_target', truth and aruco)
    if not isinstance(truth, bool) or not isinstance(expect, bool):
        raise ValueError('evaluation ground_truth and expect_target must be booleans')
    targets = config.get('targets', ['reference_marker'] if expect and aruco else [])
    if not isinstance(targets, list) or (expect and not targets):
        raise ValueError('evaluation targets must be a list and non-empty when expect_target is true')
    for target in targets:
        identifier(target, 'evaluation target')
    if truth and expect and aruco and 'reference_marker' not in targets:
        raise ValueError('ArUco evaluation targets must include reference_marker')
    return config | {'ground_truth': truth, 'expect_target': expect, 'targets': targets}


def mission_resource(package, name):
    identifier(package, 'mission package')
    identifier(name, 'mission name')
    try:
        from ament_index_python.packages import get_package_share_directory

        share = Path(get_package_share_directory(package))
    except ImportError:
        share = Path(__file__).resolve().parents[1] / 'src' / package
    path = share / 'config' / f'{name}.yaml'
    if not path.is_file():
        raise ValueError(f'mission resource unavailable: {package}/config/{name}.yaml')
    definition = yamlio.load_unique(path.read_text())
    if (
        not isinstance(definition, dict)
        or not isinstance(definition.get('tree'), str)
        or not isinstance(definition.get('parameters'), dict)
    ):
        raise ValueError('invalid mission resource')
    identifier(definition['tree'], 'tree ID')
    plugins = definition.setdefault('plugins', [])
    if not isinstance(plugins, list):
        raise ValueError('mission plugins must be package-local directories')
    for plugin in plugins:
        if not isinstance(plugin, str) or plugin.split('/') != [package, 'plugins']:
            raise ValueError('mission plugins must be package-local directories')
    return definition


def _scenario_file(name, root):
    if root is not None:
        return Path(root) / f'{name}.yaml'
    search = os.environ.get('REFERENCE_SCENARIO_PATH', '')
    directories = dict.fromkeys(Path(item).resolve() for item in search.split(os.pathsep) if item)
    if not directories:
        return Path(__file__).resolve().parents[1] / 'scenarios' / f'{name}.yaml'
    scenarios = {}
    for directory in directories:
        for path in sorted(directory.glob('*.yaml')):
            if path.stem in scenarios:
                raise ValueError(f'Duplicate scenario name {path.stem!r}: {scenarios[path.stem]} and {path}')
            scenarios[path.stem] = path
    if name not in scenarios:
        raise ValueError(f'Unknown scenario {name!r} in {search}')
    return scenarios[name]


def load_scenario(
    name,
    vehicle=None,
    world=None,
    root=None,
    max_rtf=None,
    mission=None,
    profile=None,
    camera_resolution=None,
    shadows=None,
    gui_size=None,
    rviz=None,
):
    identifier(name, 'scenario name')
    data = yamlio.load_unique(_scenario_file(name, root).read_text())
    if not isinstance(data, dict) or data.get('schema') not in (1, 2) or data.get('name') != name:
        raise ValueError('unsupported or mismatched scenario schema/name')
    data = copy.deepcopy(data)
    legacy = data['schema'] == 1
    if legacy:
        warnings.warn('schema 1 migrated to schema 2; update your scenario', FutureWarning, stacklevel=2)
        previous = data.get('mission', {})
        data['mission'] = {'name': 'waypoint', 'package': 'reference_missions', 'parameters': previous}
        data['schema'] = 2
    data['vehicle'] = vehicle or data.get('vehicle')
    if data['vehicle'] not in VEHICLES:
        raise ValueError('unknown vehicle')
    if 'world_package' in data:
        raise ValueError('specify external worlds with world: {package, name}')
    selected_world = world if world is not None else data.get('world')
    if isinstance(selected_world, dict):
        resource = package_resource(selected_world, 'world')
        data['world'], data['world_package'] = resource['name'], resource['package']
    else:
        data['world'] = 'marker' if selected_world == 'edra_marker' else selected_world
        if not isinstance(data['world'], str) or data['world'] not in WORLDS:
            raise ValueError('unknown world')
        data['world_package'] = None if data['world'] == 'default' else 'reference_sim'
    data['rviz_config'] = package_resource(
        data.get('rviz_config', {'package': 'reference_bringup', 'name': 'camera'}), 'rviz_config'
    )
    camera = data.get('camera')
    if not isinstance(camera, dict) or camera.get('kind') != CAMERAS[data['vehicle']]:
        raise ValueError('camera contract does not match vehicle; choose another scenario')
    if camera['kind'] != 'none':
        for field, expected in CAMERA_FIELDS.items():
            if field.startswith('depth_') and camera['kind'] != 'depth':
                continue
            if camera.get(field) != expected:
                raise ValueError(f'camera {field} must be {expected}')
        if not isinstance(camera.get('gazebo_rgb_sensor'), str) or not camera['gazebo_rgb_sensor']:
            raise ValueError('missing camera gazebo_rgb_sensor')
        if camera['kind'] == 'depth':
            for field, default in (('gazebo_depth_topic', ''), ('gazebo_depth_info_topic', '/camera_info')):
                topic = camera.get(field, default)
                if not isinstance(topic, str) or not topic.startswith('/'):
                    raise ValueError(f'missing absolute {field}')
        try:
            from ament_index_python.packages import get_package_share_directory

            camera_file = Path(get_package_share_directory('reference_missions')) / 'config/cameras.yaml'
        except ImportError:
            camera_file = Path(__file__).resolve().parents[1] / 'src/reference_missions/config/cameras.yaml'
        camera['extrinsics'] = yamlio.load_unique(camera_file.read_text())[data['vehicle']]
    chosen = data.get('mission')
    if not isinstance(chosen, dict):
        raise ValueError('missing mission')
    base_package = chosen.get('package', 'reference_missions')
    base_name = chosen.get('name', 'waypoint')
    base_definition = mission_resource(base_package, base_name)
    raw_overrides = chosen.get('parameters', {})
    if not isinstance(raw_overrides, dict):
        raise ValueError('mission parameters must be a mapping')
    unknown_base = sorted(set(raw_overrides) - set(base_definition['parameters']))
    if unknown_base:
        raise ValueError(f'unknown mission parameters for {base_package}/{base_name}: {", ".join(unknown_base)}')

    package = base_package
    name = mission or base_name
    definition = base_definition if name == base_name else mission_resource(package, name)
    overrides = raw_overrides if name == base_name else {}
    params = definition['parameters'] | overrides
    positive_flight_keys = {
        'takeoff_m',
        'tolerance_m',
        'hold_s',
        'timeout_s',
        'mission_timeout_s',
        'recovery_timeout_s',
    }
    vector_flight_keys = {'waypoint_enu_m', 'route_waypoint_enu_m'}
    unsupported_flight_keys = {'waypoints_enu_m'}
    for key, value in params.items():
        identifier(key, 'mission parameter')
        if key == 'execution_id':
            raise ValueError('execution_id cannot be set by mission parameters')
        if key in unsupported_flight_keys:
            raise ValueError(f'unsupported mission parameter {key}')
        if key in vector_flight_keys:
            if (
                not isinstance(value, list)
                or len(value) != 3
                or any(isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x) for x in value)
            ):
                raise ValueError(f'invalid {key}')
            if value[2] <= 0:
                raise ValueError('invalid mission altitude')
            continue
        if key in positive_flight_keys:
            positive(value, f'mission {key}')
            continue
        default_val = definition['parameters'][key]
        if isinstance(default_val, bool):
            if not isinstance(value, bool):
                raise ValueError(f'invalid mission {key}: expected bool')
        elif isinstance(default_val, (int, float)):
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                raise ValueError(f'invalid mission {key}')
        elif isinstance(default_val, str):
            if not isinstance(value, str) or not value:
                raise ValueError(f'invalid mission {key}: expected non-empty string')
        else:
            raise ValueError(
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
        raise ValueError('mission parameters produce duplicate blackboard keys')
    positive(params.get('mission_timeout_s'), 'mission mission_timeout_s')
    if 'recovery_timeout_s' in params and params['recovery_timeout_s'] < 5.0:
        raise ValueError('mission recovery_timeout_s must be at least 5 seconds')
    if 'timeout_s' in params:
        if not 1 <= params['timeout_s'] <= 600:
            raise ValueError('mission timeout_s must be between 1 and 600 seconds')
        if 'hold_s' in params and params['timeout_s'] <= params['hold_s']:
            raise ValueError('invalid mission timeout')
    data['mission'] = {
        'name': name,
        'package': package,
        'tree': definition['tree'],
        'parameters': params,
        'plugins': definition['plugins'],
    }
    data.setdefault('launch', {'package': 'reference_missions', 'file': 'demo.launch.py'})
    identifier(data['launch']['package'], 'launch package')
    launch_file = data['launch'].get('file', '')
    if '/' in launch_file or not launch_file.endswith('.launch.py'):
        raise ValueError('launch file must be a package-local .launch.py resource')
    spawn = data.setdefault('spawn_pose_enu', [0, 0, 0, 0, 0, 0])
    if (
        not isinstance(spawn, list)
        or len(spawn) != 6
        or any(isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x) for x in spawn)
    ):
        raise ValueError('invalid spawn_pose_enu')
    marker = data.setdefault('marker', {})
    if not isinstance(marker, dict):
        raise ValueError('invalid marker configuration')
    marker.setdefault('dictionary', DEFAULT_DICTIONARY)
    marker.setdefault('id', DEFAULT_MARKER_ID)
    marker.setdefault('size_m', DEFAULT_MARKER_SIZE_M)
    marker.setdefault('offset_enu_m', [0, 0, 0.001])
    marker.setdefault('yaw_rad', 0.0)
    marker_identity(marker, 'id', 'marker')
    positive(marker.get('size_m'), 'marker size_m')
    offset = marker.get('offset_enu_m')
    if (
        not isinstance(offset, list)
        or len(offset) != 3
        or any(isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x) for x in offset)
    ):
        raise ValueError('invalid marker offset_enu_m')
    yaw = marker['yaw_rad']
    if isinstance(yaw, bool) or not isinstance(yaw, (int, float)) or not math.isfinite(yaw):
        raise ValueError('invalid marker yaw_rad')
    perception = resolve_perception(data.get('perception', {'kind': 'none'}), marker)
    if perception['nodes'] and camera['kind'] == 'none':
        raise ValueError('perception requires a camera')
    data['perception'] = perception
    data['verification'] = resolve_verification(data.get('verification', {'expect_flight': True}))
    data['evaluation'] = resolve_evaluation(data.get('evaluation', {}), 'target_id' in perception)
    distractors = data.setdefault('distractors', [])
    if not isinstance(distractors, list):
        raise ValueError('distractors must be a list')
    for item in distractors:
        if not isinstance(item, dict):
            raise ValueError('invalid distractor')
        item.setdefault('dictionary', DEFAULT_DICTIONARY)
        if 'id' not in item:
            raise ValueError('distractor id is required')
        marker_identity(item, 'id', 'distractor')
        if (
            'target_id' in perception
            and item['id'] == perception['target_id']
            and item['dictionary'] == perception.get('dictionary')
        ):
            raise ValueError('distractor must not match perception target identity')
        if item['id'] == marker['id'] and item['dictionary'] == marker['dictionary']:
            raise ValueError('distractor must have a different marker identity')
        positive(item.get('size_m'), 'distractor size_m')
        xyz = item.get('offset_enu_m')
        if (
            not isinstance(xyz, list)
            or len(xyz) != 3
            or any(isinstance(x, bool) or not isinstance(x, (float, int)) or not math.isfinite(x) for x in xyz)
        ):
            raise ValueError('invalid distractor offset_enu_m')
        angle = item.get('yaw_rad', 0.0)
        if isinstance(angle, bool) or not isinstance(angle, (float, int)) or not math.isfinite(angle):
            raise ValueError('invalid distractor yaw_rad')
    cap = max_rtf if max_rtf is not None else data.get('max_rtf', 1.0)
    if isinstance(cap, bool) or not isinstance(cap, (int, float)) or not math.isfinite(cap) or not 0.25 <= cap <= 1:
        raise ValueError('max_rtf must be between 0.25 and 1.0')
    data['max_rtf'] = cap
    if 'hold_s' in params and 'timeout_s' in params and params['hold_s'] / cap >= params['timeout_s']:
        warnings.warn(
            f'mission hold_s ({params["hold_s"]}s) at max_rtf ({cap}) meets or exceeds wall-clock timeout_s ({params["timeout_s"]}s)',
            UserWarning,
            stacklevel=2,
        )
    explicit_profile = profile is not None
    scenario_graphics = data.get('graphics', {})
    if not isinstance(scenario_graphics, dict) or set(scenario_graphics) - {
        'profile',
        'camera_resolution',
        'shadows',
        'gui_size',
        'rviz',
    }:
        raise ValueError('invalid graphics fields')
    profile = profile or scenario_graphics.get('profile', 'normal')
    identifier(profile, 'graphics profile')
    profile_path = Path(__file__).resolve().parents[1] / 'profiles' / f'{profile}.yaml'
    settings = yamlio.load_unique(profile_path.read_text())
    if settings.get('schema') != 1 or settings.get('name') != profile:
        raise ValueError('invalid graphics profile')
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
        raise ValueError('invalid camera_resolution')
    if not isinstance(graphics.get('shadows'), bool) or not isinstance(graphics.get('rviz'), bool):
        raise ValueError('shadows and rviz must be booleans')
    size = graphics.get('gui_size')
    if size not in ([1280, 720], [960, 540]):
        raise ValueError('gui_size must be [1280, 720] or [960, 540]')
    data['graphics'] = graphics | {'profile': profile}
    return data


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('name', nargs='?', default='x500_down')
    parser.add_argument('--vehicle', choices=sorted(VEHICLES))
    parser.add_argument('--world', choices=sorted(WORLDS | {'edra_marker'}))
    parser.add_argument('--mission', help='Installed mission configuration name')
    parser.add_argument('--max-rtf', type=float)
    parser.add_argument('--profile', choices=['normal', 'fast'])
    parser.add_argument('--camera-resolution', choices=['stock', '720p', '360p'])
    parser.add_argument('--shadows', choices=['on', 'off'])
    parser.add_argument('--gui-size', choices=['1280x720', '960x540'])
    parser.add_argument('--no-rviz', action='store_true', default=None)
    args = parser.parse_args()
    data = load_scenario(
        args.name,
        args.vehicle,
        args.world,
        max_rtf=args.max_rtf,
        mission=args.mission,
        profile=args.profile,
        camera_resolution=args.camera_resolution,
        shadows=None if args.shadows is None else args.shadows == 'on',
        gui_size=None if args.gui_size is None else list(map(int, args.gui_size.split('x'))),
        rviz=None if args.no_rviz is None else False,
    )
    try:
        validate_perception_executables(data['perception']['nodes'])
    except ValueError as exc:
        parser.error(str(exc))
    print(json.dumps(data, sort_keys=True))
