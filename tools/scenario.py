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


def positive(value, label):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
        raise ValueError(f'invalid {label}')


def identifier(value, label):
    if not isinstance(value, str) or not value.isidentifier():
        raise ValueError(f'{label} must be an identifier')
    return value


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
    return yaml.safe_load(path.read_text())


def load_scenario(name, vehicle=None, world=None, root=None, max_rtf=None, mission=None):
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
    chosen = data.get('mission')
    if not isinstance(chosen, dict):
        raise ValueError('missing mission')
    package = chosen.get('package', 'reference_missions')
    name = mission or chosen.get('name', 'waypoint')
    definition = mission_resource(package, name)
    params = definition['parameters'] | chosen.get('parameters', {})
    for field in ('takeoff_m', 'tolerance_m', 'hold_s', 'timeout_s', 'mission_timeout_s'):
        positive(params.get(field), f'mission {field}')
    for field in ('waypoint_enu_m', 'route_waypoint_enu_m'):
        xyz = params.get(field)
        if not isinstance(xyz, list) or len(xyz) != 3 or any(isinstance(x, bool) or not isinstance(x, (int, float)) or not math.isfinite(x) for x in xyz):
            raise ValueError(f'invalid {field}')
        if xyz[2] <= 0:
            raise ValueError('invalid mission altitude')
    if params['timeout_s'] <= params['hold_s']:
        raise ValueError('invalid mission timeout')
    data['mission'] = {'name': name, 'package': package, 'tree': definition['tree'], 'parameters': params}
    data.setdefault('launch', {'package': 'reference_missions', 'file': 'demo.launch.py'})
    identifier(data['launch']['package'], 'launch package')
    launch_file = data['launch'].get('file', '')
    if '/' in launch_file or not launch_file.endswith('.launch.py'):
        raise ValueError('launch file must be a package-local .launch.py resource')
    data.setdefault('perception', {'kind': 'none'})
    if data['perception'].get('kind') not in ('none', 'aruco', 'yolo'):
        raise ValueError('unknown perception kind')
    if data['perception']['kind'] != 'none' and camera['kind'] == 'none':
        raise ValueError('perception requires a camera')
    if max_rtf is not None:
        if not math.isfinite(max_rtf) or not .25 <= max_rtf <= 1:
            raise ValueError('max_rtf must be between 0.25 and 1.0')
        data['max_rtf'] = max_rtf
    return data


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('name', nargs='?', default='x500_down')
    parser.add_argument('--vehicle', choices=sorted(VEHICLES))
    parser.add_argument('--world', choices=sorted(WORLDS | {'edra_marker'}))
    parser.add_argument('--mission', help='Installed mission configuration name')
    parser.add_argument('--max-rtf', type=float)
    args = parser.parse_args()
    print(json.dumps(load_scenario(args.name, args.vehicle, args.world, max_rtf=args.max_rtf, mission=args.mission), sort_keys=True))
