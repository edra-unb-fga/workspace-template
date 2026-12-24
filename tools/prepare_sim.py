#!/usr/bin/env python3
"""Generate run-local scene/camera variants; stock physics is never modified."""

import argparse
import json
import math
import re
import shutil
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

import cv2
import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory

import px4_settings
import yamlio


def resolve_world(data, upstream):
    package = data.get('world_package')
    filename = f'{data["world"]}.sdf'
    source = upstream / 'worlds' / filename
    resource_paths = []
    if package is not None:
        share = Path(get_package_share_directory(package)) / 'gz'
        packaged = share / 'worlds' / filename
        if package != 'reference_sim' or packaged.is_file():
            source = packaged
        resource_paths = [str(share / subdir) for subdir in ('models', 'worlds') if (share / subdir).is_dir()]
    if not source.is_file():
        raise FileNotFoundError(f'world SDF not found: {source}')
    # The world search paths precede PX4 in Gazebo. Keep stock model dependencies pinned.
    if package not in (None, 'reference_sim'):
        for directory in resource_paths:
            for asset in Path(directory).iterdir():
                if asset.is_dir() and (upstream / 'models' / asset.name).is_dir():
                    raise ValueError(f'world package shadows stock PX4 model: {asset}')
    return source, resource_paths


def validate_rviz(config):
    path = Path(get_package_share_directory(config['package'])) / 'config' / f'{config["name"]}.rviz'
    try:
        view = yamlio.load_unique(path.read_text())
    except yaml.YAMLError as exc:
        raise ValueError(f'invalid RViz configuration {path}: {exc}') from exc
    if not isinstance(view, dict):
        raise ValueError(f'invalid RViz configuration {path}: expected a mapping')


def validate_targets(world, targets, source, resource_paths, upstream):
    includes = world.findall('include')
    for target in targets:
        matches = [item for item in includes if item.findtext('name') == target]
        if len(matches) != 1:
            raise ValueError(f'expected exactly one evaluation target {target} in {source}')
        uri = (matches[0].findtext('uri') or '').strip()
        if not uri or (target == 'reference_marker' and uri != 'model://reference_marker'):
            raise ValueError(f'invalid evaluation model URI for {target} in {source}: {uri}')
        if target == 'reference_marker' or not uri.startswith('model://'):
            continue  # The reference marker is generated below.
        model = uri.removeprefix('model://')
        roots = [*map(Path, resource_paths), upstream / 'models']
        path = next((root / model for root in roots if (root / model).exists()), None)
        if path is None or not model:
            raise FileNotFoundError(f'evaluation model not found for {target}: {uri}')
        if path.is_dir():
            config = path / 'model.config'
            sdf = (ET.parse(config).findtext('sdf') or '').strip() if config.is_file() else 'model.sdf'
            path = path / sdf
        if not path.is_file():
            raise FileNotFoundError(f'evaluation model SDF not found for {target}: {path}')
        ET.parse(path)


def _contains_reference_marker(world):
    # Guard descendant includes (by name or model URI) and inline models.
    for item in world.findall('.//include'):
        name = (item.findtext('name') or '').strip()
        uri = (item.findtext('uri') or '').strip()
        if name == 'reference_marker' or uri == 'model://reference_marker':
            return True
    return any(model.get('name') == 'reference_marker' for model in world.findall('.//model'))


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


def include_pose(include):
    """World pose of a top-level <include>, as the translation and quaternion `camera.extrinsics` also uses."""
    element = include.find('pose')
    values = []
    if element is not None:
        if element.get('relative_to') not in (None, '', 'world'):
            raise ValueError('reference_marker pose must be relative to the world, not to another frame')
        values = [float(item) for item in (element.text or '').split()]
    if not values:
        return {'translation': [0.0, 0.0, 0.0], 'rotation_xyzw': [0.0, 0.0, 0.0, 1.0]}
    quaternion = element.get('rotation_format') == 'quat_xyzw'
    expected = 7 if quaternion else 6
    if len(values) != expected:
        raise ValueError(f'reference_marker pose must have {expected} values')
    if quaternion:
        norm = math.hypot(*values[3:])
        if not norm:
            raise ValueError('reference_marker pose has a zero quaternion')
        rotation = [item / norm for item in values[3:]]
    else:
        unit = math.radians(1) if element.get('degrees') in ('true', '1') else 1.0
        rotation = quaternion_from_rpy(*(angle * unit for angle in values[3:]))
    return {'translation': values[:3], 'rotation_xyzw': rotation}


def prepare(data, output=Path('/tmp/reference-assets'), upstream=Path('/opt/px4/Tools/simulation/gz')):
    source, resource_paths = resolve_world(data, upstream)
    validate_rviz(data['rviz_config'])
    name = data['world']
    tree = ET.parse(source)
    world = tree.getroot().find('world')
    if world is None:
        raise ValueError(f'missing world element in {source}')
    evaluation = data.get('evaluation', {})
    if evaluation.get('ground_truth') and not evaluation.get('expect_target') and _contains_reference_marker(world):
        raise ValueError(
            f'negative-control world {source} must not include reference_marker when expect_target is false'
        )
    reference_include = next(
        (item for item in world.findall('include') if item.findtext('name') == 'reference_marker'), None
    )
    if reference_include is None and data.get('marker', {}).get('required'):
        raise ValueError(
            f'scenarios/{data.get("name")}.yaml: marker: world {name} has no <include> named reference_marker; '
            'remove `marker` or choose a world that places one'
        )
    perception = data.get('perception', {})
    target_id = perception.get('target_id')
    target_dict = perception.get('dictionary')
    if target_id is not None and target_dict is not None:
        for distractor in data.get('distractors', []):
            if distractor.get('id') == target_id and distractor.get('dictionary') == target_dict:
                raise ValueError(f'distractor ({target_dict}, {target_id}) must not match perception target identity')
    if evaluation.get('ground_truth') and (evaluation.get('expect_target') or evaluation.get('targets')):
        targets = evaluation.get('targets')
        if not targets:
            raise ValueError('evaluation expects a target but no targets were specified')
        validate_targets(world, targets, source, resource_paths, upstream)
    output = Path(output)
    models = output / 'models'
    worlds = output / 'worlds'
    models.mkdir(parents=True, exist_ok=True)
    worlds.mkdir(parents=True, exist_ok=True)
    world.set('name', name)
    if data.get('world_package') == 'reference_sim' and name == 'benchmark_yard':
        target = models / 'benchmark_mower'
        shutil.copytree(upstream / 'models/lawnmower', target, dirs_exist_ok=True)
        mower = ET.parse(target / 'model.sdf')
        model = mower.getroot().find('model')
        model.set('name', 'benchmark_mower')
        static = model.find('static')
        if static is None:
            static = ET.SubElement(model, 'static')
        static.text = 'true'
        # Parked scenery retains visuals/collisions; no drive plugins or sensors.
        for parent in model.iter():
            for child in list(parent):
                if child.tag in ('plugin', 'sensor'):
                    parent.remove(child)
                if child.tag == 'uri' and child.text:
                    child.text = child.text.replace('model://lawnmower/', 'model://benchmark_mower/')
        mower.write(target / 'model.sdf')
    graphics = data.get('graphics', {})
    gui_configs = sorted(
        Path('/usr/share/gz').glob('gz-sim*/gui/gui.config'),
        key=lambda path: int(m.group(1)) if (m := re.search(r'gz-sim(\d+)', str(path))) else -1,
    )
    if not gui_configs:
        raise FileNotFoundError('Gazebo gui.config not found under /usr/share/gz/gz-sim*/gui/gui.config')
    gui = gui_configs[-1].read_text()
    width, height = graphics.get('gui_size', [1280, 720])
    gui = re.sub(r'<width>\d+</width>', f'<width>{width}</width>', gui, count=1)
    gui = re.sub(r'<height>\d+</height>', f'<height>{height}</height>', gui, count=1)
    gui = gui.replace('show_again="true"', 'show_again="false"')
    (output / 'gui.config').write_text(gui)
    shadows = graphics.get('shadows', True)
    scene = world.find('scene')
    if scene is not None:
        element = scene.find('shadows')
        if element is None:
            element = ET.SubElement(scene, 'shadows')
        element.text = str(shadows).lower()
    for light in world.findall('light'):
        element = light.find('cast_shadows')
        if element is not None:
            element.text = str(shadows).lower()
    physics = world.find('physics')
    if physics is not None:
        element = physics.find('real_time_factor')
        if element is None:
            element = ET.SubElement(physics, 'real_time_factor')
        element.text = str(data.get('max_rtf', 1.0))
    spawn = data.get('spawn_pose_enu', [0, 0, 0, 0, 0, 0])
    if reference_include is not None or data.get('distractors'):
        marker_model = Path(get_package_share_directory('reference_sim')) / 'gz/models/reference_marker'
    if reference_include is not None:
        marker = data['marker']
        model = models / 'reference_marker'
        shutil.copytree(marker_model, model, dirs_exist_ok=True)
        dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, marker['dictionary']))
        code = cv2.aruco.generateImageMarker(dictionary, int(marker['id']), 800)
        paper = np.full((1000, 1000), 255, dtype=np.uint8)
        paper[100:900, 100:900] = code
        cv2.imwrite(str(model / 'materials/textures/marker.png'), paper)
        model_tree = ET.parse(model / 'model.sdf')
        model_tree.getroot().find('.//plane/size').text = f'{marker["size_m"] * 1.25} {marker["size_m"] * 1.25}'
        model_tree.write(model / 'model.sdf')
        # Only a scenario that states a position or yaw moves a marker the world already placed.
        if 'offset_enu_m' in marker or 'yaw_rad' in marker:
            if 'offset_enu_m' in marker:
                position = [spawn[i] + marker['offset_enu_m'][i] for i in range(3)]
            else:
                current = include_pose(reference_include)
                if math.hypot(*current['rotation_xyzw'][:2]) > 1e-4:
                    raise ValueError(
                        f'scenarios/{data.get("name")}.yaml: marker.yaw_rad: world {name} tilts reference_marker '
                        'and yaw_rad alone would lay it flat; add offset_enu_m or remove yaw_rad'
                    )
                position = current['translation']
            element = reference_include.find('pose')
            if element is None:
                element = ET.SubElement(reference_include, 'pose')
            element.attrib.clear()
            element.text = ' '.join(map(str, [*position, 0, 0, marker.get('yaw_rad', 0.0)]))
        marker['world_pose_enu'] = include_pose(reference_include)
    for index, distractor in enumerate(data.get('distractors', [])):
        model_name = f'reference_distractor_{index}'
        target = models / model_name
        shutil.copytree(marker_model, target, dirs_exist_ok=True)
        model_tree = ET.parse(target / 'model.sdf')
        model_tree.getroot().find('model').set('name', model_name)
        model_tree.getroot().find('.//plane/size').text = f'{distractor["size_m"] * 1.25} {distractor["size_m"] * 1.25}'
        # Ogre texture resources can alias identical basenames across model paths.
        texture_name = f'{model_name}.png'
        for uri in model_tree.getroot().iter('albedo_map'):
            uri.text = f'model://{model_name}/materials/textures/{texture_name}'
        model_tree.write(target / 'model.sdf')
        dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, distractor['dictionary']))
        paper = np.full((1000, 1000), 255, dtype=np.uint8)
        paper[100:900, 100:900] = cv2.aruco.generateImageMarker(dictionary, distractor['id'], 800)
        cv2.imwrite(str(target / 'materials/textures' / texture_name), paper)
        include = ET.SubElement(world, 'include')
        ET.SubElement(include, 'uri').text = f'model://{model_name}'
        ET.SubElement(include, 'name').text = model_name
        ET.SubElement(include, 'pose').text = ' '.join(
            map(
                str,
                [spawn[i] + distractor['offset_enu_m'][i] for i in range(3)] + [0, 0, distractor.get('yaw_rad', 0.0)],
            )
        )
    resolution = graphics.get('camera_resolution', 'stock')
    if resolution != 'stock':
        width, height = {'720p': (1280, 720), '360p': (640, 360)}[resolution]
        model_name = 'OakD-Lite' if data['camera']['kind'] == 'depth' else 'mono_cam'
        if data['camera']['kind'] != 'none':
            target = models / model_name
            shutil.copytree(upstream / 'models' / model_name, target, dirs_exist_ok=True)
            model_tree = ET.parse(target / 'model.sdf')
            target_sensors = {'imager', 'camera', 'IMX214'}
            rgb_sensor = data['camera'].get('gazebo_rgb_sensor')
            if rgb_sensor:
                target_sensors.add(rgb_sensor)
            for sensor in model_tree.getroot().findall('.//sensor'):
                if sensor.get('name') not in target_sensors:
                    continue
                sensor.find('camera/image/width').text = str(width)
                sensor.find('camera/image/height').text = str(height)
            model_tree.write(target / 'model.sdf')
    # PX4 spawns the top model through an absolute file URI, so resource-path
    # precedence alone only overrides included child models.
    model_name = data['vehicle'].removeprefix('gz_')
    target = models / model_name
    shutil.copytree(upstream / 'models' / model_name, target, dirs_exist_ok=True)
    if evaluation.get('ground_truth'):
        model_tree = ET.parse(target / 'model.sdf')
        plugin = ET.SubElement(
            model_tree.getroot().find('model'),
            'plugin',
            filename='gz-sim-pose-publisher-system',
            name='gz::sim::systems::PosePublisher',
        )
        for key, value in {
            'publish_model_pose': 'true',
            'publish_link_pose': 'false',
            'publish_nested_model_pose': 'false',
            'use_pose_vector_msg': 'false',
            'update_frequency': '60',
            'topic': '/evaluation/vehicle_pose',
        }.items():
            ET.SubElement(plugin, key).text = value
        model_tree.write(target / 'model.sdf')
    destination = worlds / f'{name}.sdf'
    tree.write(destination, encoding='unicode')
    (output / 'resolved.json').write_text(
        json.dumps(
            {
                'world': str(destination),
                'models': str(models),
                'resource_paths': resource_paths,
                'scenario': data,
            },
            indent=2,
        )
    )
    return destination


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true', help='generate and validate in a temporary directory')
    parser.add_argument('scenario_json', type=Path)
    args = parser.parse_args(argv)
    try:
        data = json.loads(args.scenario_json.read_text())
        if args.check:
            px4_settings.load_vehicle()  # report a mistake here, before a running session is stopped
            with tempfile.TemporaryDirectory() as output:
                prepare(data, output)
            # tools/demo copies this into the run record; scenario.py cannot read the world.
            pose = data.get('marker', {}).get('world_pose_enu')
            if pose is not None:
                print(f'edra-marker-pose: {json.dumps(pose)}')
        else:
            print(prepare(data))
    except (OSError, ValueError, LookupError, ET.ParseError, cv2.error) as exc:
        parser.exit(1, f'Cannot prepare simulation: {exc}\n')


if __name__ == '__main__':
    main()
