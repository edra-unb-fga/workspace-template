#!/usr/bin/env python3
"""Resolve versioned scenario composition before starting Docker."""
import argparse
import copy
import json
import math
import warnings
from pathlib import Path
import yaml

VEHICLES = {'gz_x500', 'gz_x500_mono_cam', 'gz_x500_mono_cam_down', 'gz_x500_depth'}
WORLDS = {'marker', 'default', 'aruco', 'benchmark_yard'}
CAMERAS = {'gz_x500': 'none', 'gz_x500_mono_cam': 'mono',
           'gz_x500_mono_cam_down': 'mono', 'gz_x500_depth': 'depth'}
DICTIONARIES = {'DICT_4X4_50': 50, 'DICT_5X5_100': 100, 'DICT_6X6_250': 250}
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
    dictionary = data.get('dictionary', 'DICT_4X4_50')
    value = data.get(id_key, 7)
    if dictionary not in DICTIONARIES or isinstance(value, bool) or not isinstance(value, int) or not 0 <= value < DICTIONARIES[dictionary]:
        raise ValueError(f'invalid {label} dictionary/id')


def mission_resource(package, name):
    identifier(package, 'mission package'); identifier(name, 'mission name')
    try:
        from ament_index_python.packages import get_package_share_directory
        share = Path(get_package_share_directory(package))
    except ImportError:
        share = Path(__file__).resolve().parents[1] / 'src' / package
    path = share / 'config' / f'{name}.yaml'
    if not path.is_file():
        raise ValueError(f'mission resource unavailable: {package}/config/{name}.yaml')
    definition = yaml.safe_load(path.read_text())
    if not isinstance(definition, dict) or not isinstance(definition.get('tree'), str) or not isinstance(definition.get('parameters'), dict):
        raise ValueError('invalid mission resource')
    identifier(definition['tree'], 'tree ID')
    plugins = definition.setdefault('plugins', [])
    if not isinstance(plugins, list):
        raise ValueError('mission plugins must be package-local directories')
    for plugin in plugins:
        if not isinstance(plugin, str) or plugin.split('/') != [package, 'plugins']:
            raise ValueError('mission plugins must be package-local directories')
    return definition


def load_scenario(name, vehicle=None, world=None, root=None, max_rtf=None, mission=None,
                  profile=None, camera_resolution=None, shadows=None, gui_size=None, rviz=None):
    identifier(name, 'scenario name')
    root = Path(root or Path(__file__).resolve().parents[1] / 'scenarios')
    data = yaml.safe_load((root / f'{name}.yaml').read_text())
    if not isinstance(data, dict) or data.get('schema') not in (1, 2) or data.get('name') != name:
        raise ValueError('unsupported or mismatched scenario schema/name')
    data = copy.deepcopy(data)
    legacy = data['schema'] == 1
    if legacy:
        warnings.warn('schema 1 migrated to schema 2; update your scenario', FutureWarning)
        previous = data.get('mission', {})
        data['mission'] = {'name': 'waypoint', 'package': 'reference_missions', 'parameters': previous}
        data['schema'] = 2
    data['vehicle'] = vehicle or data.get('vehicle')
    selected_world = world or data.get('world')
    data['world'] = 'marker' if selected_world == 'edra_marker' else selected_world
    if data['vehicle'] not in VEHICLES or data['world'] not in WORLDS:
        raise ValueError('unknown vehicle or world')
    camera = data.get('camera')
    if not isinstance(camera, dict) or camera.get('kind') != CAMERAS[data['vehicle']]:
        raise ValueError('camera contract does not match vehicle; choose another scenario')
    if camera['kind'] != 'none':
        for field in ('expected_frame', 'image_topic', 'info_topic', 'gazebo_rgb_sensor'):
            if not isinstance(camera.get(field), str) or not camera[field]:
                raise ValueError(f'missing camera {field}')
        if camera['kind'] == 'depth' and not camera.get('gazebo_depth_topic', '').startswith('/'):
            raise ValueError('missing absolute gazebo_depth_topic')
        if camera['kind'] == 'depth':
            if not camera.get('gazebo_depth_info_topic', '/camera_info').startswith('/'):
                raise ValueError('missing absolute gazebo_depth_info_topic')
            camera['depth_info_topic'] = '/camera/depth/camera_info'
    if camera['kind'] != 'none':
        camera['expected_frame'] = 'camera_optical_frame'
        try:
            from ament_index_python.packages import get_package_share_directory
            camera_file = Path(get_package_share_directory('reference_missions')) / 'config/cameras.yaml'
        except ImportError:
            camera_file = Path(__file__).resolve().parents[1] / 'src/reference_missions/config/cameras.yaml'
        camera['extrinsics'] = yaml.safe_load(camera_file.read_text())[data['vehicle']]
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
        'takeoff_m', 'tolerance_m', 'hold_s', 'timeout_s', 'mission_timeout_s', 'recovery_timeout_s',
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
            if (not isinstance(value, list) or len(value) != 3
                    or any(isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x) for x in value)):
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
            raise ValueError(f'unsupported list mission parameter {key}' if isinstance(default_val, list) else f'unsupported mission parameter type for {key}')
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
    data['mission'] = {'name': name, 'package': package, 'tree': definition['tree'], 'parameters': params,
                       'plugins': definition['plugins']}
    data.setdefault('launch', {'package': 'reference_missions', 'file': 'demo.launch.py'})
    identifier(data['launch']['package'], 'launch package')
    launch_file = data['launch'].get('file', '')
    if '/' in launch_file or not launch_file.endswith('.launch.py'):
        raise ValueError('launch file must be a package-local .launch.py resource')
    spawn = data.setdefault('spawn_pose_enu', [0,0,0,0,0,0])
    if not isinstance(spawn,list) or len(spawn)!=6 or any(isinstance(x,bool) or not isinstance(x,(int,float)) or not math.isfinite(x) for x in spawn):
        raise ValueError('invalid spawn_pose_enu')
    data.setdefault('perception', {'kind': 'none'})
    if data['perception'].get('kind') not in ('none', 'aruco'):
        raise ValueError('unknown perception kind')
    if data['perception']['kind'] != 'none' and camera['kind'] == 'none':
        raise ValueError('perception requires a camera')
    if data['perception']['kind'] == 'aruco':
        marker_identity(data['perception'], 'target_id', 'perception')
        positive(data['perception'].get('marker_size_m', .5), 'perception marker_size_m')
    marker = data.setdefault('marker', {'offset_enu_m': [0,0,.001], 'yaw_rad': 0.,
                                      'id': 7, 'dictionary': 'DICT_4X4_50', 'size_m': .5})
    if not isinstance(marker, dict):
        raise ValueError('invalid marker configuration')
    marker.setdefault('dictionary', 'DICT_4X4_50')
    marker.setdefault('id', 7)
    marker.setdefault('yaw_rad', 0.)
    marker_identity(marker, 'id', 'marker')
    positive(marker.get('size_m'), 'marker size_m')
    offset = marker.get('offset_enu_m')
    if not isinstance(offset, list) or len(offset) != 3 or any(isinstance(x,bool) or not isinstance(x,(int,float)) or not math.isfinite(x) for x in offset):
        raise ValueError('invalid marker offset_enu_m')
    yaw = marker.get('yaw_rad', 0.)
    if isinstance(yaw,bool) or not isinstance(yaw,(int,float)) or not math.isfinite(yaw):
        raise ValueError('invalid marker yaw_rad')
    distractors = data.setdefault('distractors', [])
    if not isinstance(distractors, list):
        raise ValueError('distractors must be a list')
    for item in distractors:
        if not isinstance(item, dict):
            raise ValueError('invalid distractor')
        item.setdefault('dictionary', 'DICT_4X4_50')
        if 'id' not in item:
            raise ValueError('distractor id is required')
        marker_identity(item, 'id', 'distractor')
        if item['id'] == marker['id'] and item['dictionary'] == marker['dictionary']:
            raise ValueError('distractor must have a different marker identity')
        positive(item.get('size_m'), 'distractor size_m')
        xyz = item.get('offset_enu_m')
        if not isinstance(xyz, list) or len(xyz)!=3 or any(isinstance(x,bool) or not isinstance(x,(float,int)) or not math.isfinite(x) for x in xyz):
            raise ValueError('invalid distractor offset_enu_m')
        angle = item.get('yaw_rad', 0.)
        if isinstance(angle,bool) or not isinstance(angle,(float,int)) or not math.isfinite(angle):
            raise ValueError('invalid distractor yaw_rad')
    cap = max_rtf if max_rtf is not None else data.get('max_rtf', 1.)
    if isinstance(cap,bool) or not isinstance(cap,(int,float)) or not math.isfinite(cap) or not .25 <= cap <= 1:
        raise ValueError('max_rtf must be between 0.25 and 1.0')
    data['max_rtf'] = cap
    if 'hold_s' in params and 'timeout_s' in params and params['hold_s'] / cap >= params['timeout_s']:
        warnings.warn(
            f'mission hold_s ({params["hold_s"]}s) at max_rtf ({cap}) meets or exceeds wall-clock timeout_s ({params["timeout_s"]}s)',
            UserWarning,
        )
    explicit_profile = profile is not None
    scenario_graphics = data.get('graphics', {})
    if not isinstance(scenario_graphics, dict) or set(scenario_graphics)-{'profile','camera_resolution','shadows','gui_size','rviz'}:
        raise ValueError('invalid graphics fields')
    profile = profile or scenario_graphics.get('profile', 'normal')
    identifier(profile, 'graphics profile')
    profile_path = Path(__file__).resolve().parents[1] / 'profiles' / f'{profile}.yaml'
    settings = yaml.safe_load(profile_path.read_text())
    if settings.get('schema') != 1 or settings.get('name') != profile:
        raise ValueError('invalid graphics profile')
    graphics = {k: v for k, v in settings.items() if k not in ('schema', 'name')}
    graphics.update(data.get('graphics', {}))
    # An explicitly chosen profile replaces the scenario's graphics settings.
    if explicit_profile:
        graphics = {k: v for k, v in settings.items() if k not in ('schema', 'name')}
    for key, value in [('camera_resolution', camera_resolution), ('shadows', shadows),
                       ('gui_size', gui_size), ('rviz', rviz)]:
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
    print(json.dumps(load_scenario(args.name, args.vehicle, args.world, max_rtf=args.max_rtf,
        mission=args.mission, profile=args.profile, camera_resolution=args.camera_resolution,
        shadows=None if args.shadows is None else args.shadows == 'on',
        gui_size=None if args.gui_size is None else list(map(int, args.gui_size.split('x'))),
        rviz=None if args.no_rviz is None else False), sort_keys=True))
