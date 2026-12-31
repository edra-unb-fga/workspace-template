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
import sdformat
import yaml
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from gz.math import Pose3d, Quaterniond

import drawing
import px4_settings
import yamlio
from scenario import PAPER_SCALE, pad_sides

# SDFormat looks up experimental:params by prefix, which ElementTree would rewrite as ns0 when moving a sensor.
ET.register_namespace('experimental', 'http://sdformat.org/schemas/experimental')


def package_models(package, upstream):
    """The folders that a package adds to Gazebo's search path."""
    share = Path(get_package_share_directory(package)) / 'gz'
    folders = [share / subdir for subdir in ('models', 'worlds') if (share / subdir).is_dir()]
    # These paths precede PX4 in Gazebo. Keep stock model dependencies pinned.
    if package != 'reference_sim':
        for asset in (asset for folder in folders for asset in folder.iterdir()):
            if asset.is_dir() and (upstream / 'models' / asset.name).is_dir():
                raise ValueError(f'package {package} shadows stock PX4 model: {asset}')
    return [str(folder) for folder in folders]


def resolve_world(data, upstream):
    package = data.get('world_package')
    filename = f'{data["world"]}.sdf'
    source = upstream / 'worlds' / filename
    resource_paths = []
    if package is not None:
        packaged = Path(get_package_share_directory(package)) / 'gz/worlds' / filename
        if package != 'reference_sim' or packaged.is_file():
            source = packaged
    if not source.is_file():
        raise FileNotFoundError(f'world SDF not found: {source}')
    if package is not None:
        resource_paths = package_models(package, upstream)
    return source, resource_paths


def find_model(uri, folders):
    """The folder of an included model, or an empty string as SDFormat expects."""
    return next((str(path) for folder in folders if (path := Path(folder) / uri.removeprefix('model://')).exists()), '')


def model_file(path):
    """The SDF file of a model's folder, which model.config names."""
    config = path / 'model.config'
    named = ET.parse(config).findtext('sdf') if config.is_file() else None
    return path if path.is_file() else path / (named or 'model.sdf').strip()


def model_sensors(model, place=None, scope='', topic=''):
    """Yield every sensor as (name, Gazebo topic of its parts, sensor, pose in the vehicle's model)."""
    place = place or Pose3d()
    for index in range(model.link_count()):
        link = model.link_by_index(index)
        for number in range(link.sensor_count()):
            sensor = link.sensor_by_index(number)
            yield (
                f'{scope}{link.name()}::{sensor.name()}',
                f'{topic}/link/{link.name()}/sensor/{sensor.name()}',
                sensor,
                place * sensor.semantic_pose().resolve('__model__'),
            )
    for index in range(model.model_count()):
        child = model.model_by_index(index)
        yield from model_sensors(
            child,
            place * child.semantic_pose().resolve('__model__'),
            f'{scope}{child.name()}::',
            f'{topic}/model/{child.name()}',
        )


def fixed_joints(model, scope=''):
    """Yield the two links that each fixed joint holds together."""
    for index in range(model.joint_count()):
        joint = model.joint_by_index(index)
        if joint.type() == sdformat.JointType.FIXED:
            yield {scope + joint.resolve_parent_link(), scope + joint.resolve_child_link()}
    for index in range(model.model_count()):
        child = model.model_by_index(index)
        yield from fixed_joints(child, f'{scope}{child.name()}::')


def gazebo_topics(sensor, scoped):
    """Where Gazebo publishes a camera sensor's image and calibration."""
    default = 'depth_image' if sensor.type_str() == 'depth_camera' else 'image'
    image = '/' + (sensor.topic() or f'{scoped}/{default}').lstrip('/')
    info = sensor.camera_sensor().camera_info_topic() or f'{image.rpartition("/")[0]}/camera_info'
    return image, '/' + info.lstrip('/')


def equidistant_hfov(sensor, field):
    """Only the ideal lens scaled to the horizontal view has f = width / hfov."""
    lens = sensor.camera_sensor()
    if lens.lens_type() != 'equidistant' or not lens.lens_scale_to_hfov():
        raise ValueError(f'{field}: wideanglecamera needs lens type equidistant and scale_to_hfov=true')
    radial = lens.distortion_k1(), lens.distortion_k2(), lens.distortion_k3()
    tangential = lens.distortion_p1(), lens.distortion_p2()
    if lens.has_lens_intrinsics() or lens.has_lens_projection() or any(radial + tangential):
        raise ValueError(f'{field}: wideanglecamera needs an ideal lens without distortion, intrinsics or projection')
    hfov = lens.horizontal_fov().radian()
    if not 0 < hfov <= math.pi or not lens.image_width() or not lens.image_height():
        raise ValueError(f'{field}: wideanglecamera needs positive image dimensions and 0 < horizontal_fov <= pi')
    return hfov


def load_model(source, folders):
    config = sdformat.ParserConfig()
    config.set_unrecognized_elements_policy(sdformat.EnforcementPolicy.LOG)  # PX4's models have a few
    config.set_find_callback(lambda uri: find_model(uri, folders))
    root = sdformat.Root()
    root.load(str(source / 'model.sdf'), config)
    if root.model() is None:
        raise ValueError(f'model: {source / "model.sdf"} holds no <model>')
    return root, root.model()  # The model lives only as long as its root.


def locate_cameras(vehicle, world, source, folders, moves=None):
    """Read from the model where each camera sits and publishes, so that nobody writes it down twice.

    Return the full name of every sensor in use, and the field of the vehicle file that names it.
    On the first pass, collect link-relative poses in moves. On the final pass, verify each requested mount.
    """
    try:
        _root, model = load_model(source, folders)
        joints = list(fixed_joints(model))
        sensors = {name: rest for name, *rest in model_sensors(model, topic=f'/world/{world}/model/{model.name()}_0')}
        body = model.link_by_name('base_link')
        base = body and body.semantic_pose().resolve('__model__')
    except RuntimeError as exc:  # SDFormat's own errors, and a bare one for an empty <uri>
        first = str(exc).partition('\n')[0].rpartition('Msg: ')[2].strip()  # the others follow from it
        raise ValueError(f'model: Gazebo cannot load {vehicle["model"]}: {first}') from exc
    if model.name() != vehicle['model']:
        raise ValueError(f'model: the model in {source / "model.sdf"} must be called {vehicle["model"]}')
    if base is None:
        raise ValueError(f'model: {vehicle["model"]} has no link base_link; include PX4\'s x500 with merge="true"')

    fixed = {'base_link'}
    for _ in joints:
        fixed = fixed.union(*(pair for pair in joints if pair & fixed))
    kinds = {'camera': 'camera', 'wide_angle_camera': 'camera', 'depth_camera': 'depth_camera'}
    images = {name: sensor for name, sensor in sensors.items() if sensor[1].type_str() in kinds}
    published = {}
    for name, (scoped, sensor, _) in images.items():
        for topic in gazebo_topics(sensor, scoped):
            published.setdefault(topic, []).append(name)

    used = {}

    def find(wanted, kind, field):
        named = [name for name in sensors if f'::{name}'.endswith(f'::{wanted}')]
        choices = [name for name, sensor in images.items() if kinds[sensor[1].type_str()] == kind]
        found = [name for name in named if name in choices]
        if len(found) != 1:
            other = ', '.join(sorted({sensors[name][1].type_str() for name in named}))
            raise ValueError(
                f'{field}: {vehicle["model"]} has {"several sensors" if found else "no sensor"} {wanted} of type {kind}'
                f'{f" (it is of type {other})" if named and not found else ""}; '
                f'use one of: {", ".join(found or choices) or "none, the model has no such sensor"}'
            )
        if used.setdefault(found[0], field) != field:
            raise ValueError(f'{field}: {found[0]} is already used by {used[found[0]]}')
        link = found[0].rpartition('::')[0]
        if link not in fixed:
            raise ValueError(
                f'{field}: {link} is not fixed to base_link; connect them with joints of type fixed, '
                'because the position of a camera is read once, at the start'
            )
        scoped, sensor, pose = images[found[0]]
        topics = gazebo_topics(sensor, scoped)
        for topic in topics:
            if len(published[topic]) > 1:
                raise ValueError(
                    f'{field}: {" and ".join(published[topic])} publish on the same Gazebo topic {topic}; '
                    'give each a <topic> with a folder of its own in the model, such as front/image'
                )
        pose = base.inverse() * pose
        if 'mount' in camera:
            mount = camera['mount']
            change = pose.inverse() * Pose3d(*mount['position_m'], *map(math.radians, mount['rpy_deg']))
            if moves is not None:
                # Store the new pose relative to the sensor's own link, even inside nested models.
                moves[found[0]] = sensor.semantic_pose().resolve() * change
            elif change.pos().length() > 1e-6 or abs(change.rot().w()) < math.cos(0.5e-6):
                raise ValueError(f'cameras.{name}.mount: {found[0]} did not move to the requested pose')
        if sensor.type_str() == 'wide_angle_camera':
            camera['equidistant_hfov_rad'] = equidistant_hfov(sensor, field)
        return topics, pose

    for name, camera in vehicle['cameras'].items():
        (image, info), pose = find(camera['image_sensor'], 'camera', f'cameras.{name}.image_sensor')
        camera['gazebo'] = {'image_topic': image, 'info_topic': info}
        # A sensor looks along x, with z up. An optical frame looks along z, with y down.
        turn = pose.rot() * Quaterniond(*OPTICAL_FROM_SENSOR)
        camera['extrinsics'] = {
            'translation': [pose.x(), pose.y(), pose.z()],
            'rotation_xyzw': [turn.x(), turn.y(), turn.z(), turn.w()],
        }
        if 'depth_sensor' in camera:
            (depth, info), depth_pose = find(camera['depth_sensor'], 'depth_camera', f'cameras.{name}.depth_sensor')
            camera['gazebo'] |= {'depth_topic': depth, 'depth_info_topic': info}
            apart = pose.inverse() * depth_pose
            if apart.pos().length() > 1e-3 or abs(apart.rot().w()) < math.cos(0.5e-3):
                raise ValueError(
                    f'cameras.{name}.depth_sensor: sits elsewhere than image_sensor, but one camera has one frame; '
                    'make it a camera of its own or put both in the same place'
                )
    return used


def prepare_vehicle(data, output, upstream, world_folders):
    """Copy the vehicle's model, read its cameras and return the folders that hold its other models."""
    vehicle = data['vehicle']
    package = vehicle['model_package']
    platform = package_models('reference_sim', upstream)
    try:
        folders = package_models(package, upstream) if package else []
    except PackageNotFoundError as exc:
        raise ValueError(f'model: there is no package {package}; is it built?') from exc
    search = [folder for folder in folders if Path(folder).name == 'models']
    if package and not search:
        raise ValueError(f'model: package {package} does not install a folder gz/models')
    search = search or [upstream / 'models', *platform]
    source = next((path for f in search if (path := Path(f) / vehicle['model'] / 'model.sdf').is_file()), None)
    if source is None:
        raise ValueError(f'model: no Gazebo model {vehicle["model"]} in {" or ".join(map(str, search))}')
    source = source.parent
    airframes = px4_settings.PX4_BIN.parent / 'etc/init.d-posix/airframes'
    if not any(airframes.glob(f'{vehicle["airframe"]}_gz_*')):
        raise ValueError(f'airframe: PX4 has no airframe {vehicle["airframe"]} for Gazebo')
    parts = [*world_folders, *folders, *platform, upstream / 'models']  # in Gazebo's order
    moves = {}
    used = locate_cameras(vehicle, data['world'], source, parts, moves)
    models = output / 'models'
    target = models / vehicle['model']
    shutil.copytree(source, target, dirs_exist_ok=True)
    resolution = data.get('graphics', {}).get('camera_resolution', 'stock')
    images = {name: field for name, field in used.items() if field.endswith('.image_sensor')}
    size = {'720p': (1280, 720), '360p': (640, 360), 'stock': None}[resolution]
    if moves or size:
        edits = {name: (moves.get(name), size if name in images else None) for name in used}
        edit_cameras(target / 'model.sdf', target, target, edits, [models, *parts])
    if moves:
        locate_cameras(vehicle, data['world'], target, [models, *parts])
    if size:
        _root, model = load_model(target, [models, *parts])
        for name, _, sensor, _ in model_sensors(model):
            camera = sensor.camera_sensor()
            if name in images and (camera.image_width(), camera.image_height()) != size:
                raise ValueError(
                    f'{images[name]}: {name} stays {camera.image_width()}x{camera.image_height()} instead of '
                    f'{size[0]}x{size[1]}; use the camera resolution stock, or include its part as model://<folder>'
                )
    return folders


def edit_sensor(sensor, pose, size):
    if pose is not None:
        element = sensor.find('pose')
        if element is None:
            element = ET.SubElement(sensor, 'pose')
        element.clear()  # Replace relative_to, degrees and any old rotation format.
        q = pose.rot()
        element.set('rotation_format', 'quat_xyzw')
        element.text = ' '.join(map(str, [pose.x(), pose.y(), pose.z(), q.x(), q.y(), q.z(), q.w()]))
    if size:
        for tag, pixels in zip(('width', 'height'), size, strict=True):
            element = sensor.find(f'camera/image/{tag}')
            if element is None:
                raise ValueError(f'model: sensor {sensor.get("name")} has no <image> with a {tag} to change')
            element.text = str(pixels)


def edit_cameras(file, folder, target, edits, search):
    """Edit only run-local copies. Two instances of one part can need different sensor poses."""

    def inside(edits, part):
        prefix = f'{part}::'
        return {name.removeprefix(prefix): edit for name, edit in edits.items() if name.startswith(prefix)}

    tree = ET.parse(file)
    todo = [(tree.getroot().find('model'), edits)]
    changed = False
    for model, local in todo:
        for link in model.iterfind('link'):
            for sensor in link.iterfind('sensor'):
                name = f'{link.get("name")}::{sensor.get("name")}'
                if name in local and any(local[name]):
                    edit_sensor(sensor, *local[name])
                    changed = True
        todo += [(child, inside(local, child.get('name'))) for child in model.iterfind('model')]
        for include in model.iterfind('include'):
            uri = Path(include.findtext('uri').strip().removeprefix('model://').removeprefix('file://'))
            found = find_model(str(uri), search)
            if not found or '..' in uri.parts:
                continue  # The caller checks the resulting pose and size.
            part = Path(found)
            child = model_file(part)
            name = (include.findtext('name') or '').strip() or ET.parse(child).find('model').get('name')
            wanted = local if include.get('merge') in ('true', '1') else inside(local, name)
            if not wanted:
                continue
            # Resolution is shared. For a mount, point only this include at a private copy.
            private = any(pose is not None for pose, _ in wanted.values())
            if uri.is_absolute() and not private:
                continue  # Never resize an absolute path in place.
            if part.is_file():
                part, uri = part.parent, uri.parent
            destination = None if private else Path(search[0]) / uri
            copy = edit_cameras(child, part, destination, wanted, search)
            if copy and private:
                include.find('uri').text = f'model://{copy.relative_to(search[0])}'
                changed = True
    if not changed:
        return None
    if target is None:
        target = Path(tempfile.mkdtemp(dir=search[0], prefix='camera_'))
        beside = (folder / 'model.config').is_file()  # A model's own files, such as meshes. A loose file has none.
    else:
        beside = folder != target
    if beside:
        shutil.copytree(folder, target, dirs_exist_ok=True)
    output = target / file.relative_to(folder)
    output.parent.mkdir(parents=True, exist_ok=True)
    tree.write(output)
    return output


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
        path = model_file(path)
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


# As (w, x, y, z).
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


def marker_paper(marker):
    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, marker['dictionary']))
    paper = np.full((1000, 1000), 255, dtype=np.uint8)
    paper[100:900, 100:900] = cv2.aruco.generateImageMarker(dictionary, int(marker['id']), 800)
    return paper


# Fine enough for a camera 0.6 m away, and no side longer than what every graphics driver takes as a texture.
DRAWING_PIXELS_PER_M = 1000
DRAWING_PIXELS_MAX = 2048


def add_model(world, models, name, marker, pose, *, include_name=None, pad=None, art=None):
    """Add a generated model: a marker or a drawing, a solid pad `(width, depth, height)`, or both.

    The model's origin is the top of its pad. The width lies along the model's x, and the top of a
    drawing or marker looks along its y.
    """
    target = models / name
    shutil.copytree(
        Path(get_package_share_directory('reference_sim')) / 'gz/models/reference_marker', target, dirs_exist_ok=True
    )
    tree = ET.parse(target / 'model.sdf')
    model = tree.getroot().find('model')
    model.set('name', name)
    link = model.find('link')
    visual = link.find('visual')
    if marker is None and art is None:
        link.remove(visual)
    else:
        if marker is None:
            paper, sides = art, pad[:2]
        else:
            paper, sides = marker_paper(marker), (marker['size_m'] * PAPER_SCALE,) * 2
        visual.find('.//plane/size').text = f'{sides[0]} {sides[1]}'
        # Ogre texture resources can alias identical basenames across model paths.
        texture = f'{name}.png'
        visual.find('.//albedo_map').text = f'model://{name}/materials/textures/{texture}'
        cv2.imwrite(str(target / 'materials/textures' / texture), paper)
    if pad is not None:
        width, depth, height = pad
        if marker is not None or art is not None:
            ET.SubElement(visual, 'pose').text = '0 0 0.001 0 0 0'  # Drawn just above the pad, not inside its surface.
        body = (
            f'<pose>0 0 {-height / 2} 0 0 0</pose><geometry><box><size>{width} {depth} {height}</size></box></geometry>'
        )
        color = '<material><ambient>0.25 0.3 0.4 1</ambient><diffuse>0.25 0.3 0.4 1</diffuse></material>'
        link.append(ET.fromstring(f'<collision name="pad_collision">{body}</collision>'))
        link.append(ET.fromstring(f'<visual name="pad_visual">{body}{color}</visual>'))
    tree.write(target / 'model.sdf')
    include = ET.SubElement(world, 'include')
    ET.SubElement(include, 'uri').text = f'model://{name}'
    ET.SubElement(include, 'name').text = include_name or name
    ET.SubElement(include, 'pose').text = ' '.join(map(str, pose))


def add_arena(world, models, arena, vehicle):
    taken = {'world', f'{vehicle["model"]}_0'}  # Gazebo's own frame, and the drone PX4 adds later.
    for item in world:
        uri = (item.findtext('uri') or '').strip()
        taken.add(item.get('name') or (item.findtext('name') or '').strip() or uri.rpartition('/')[2])
    for index, item in enumerate(arena['objects']):
        if item['name'] in taken or (item['name'].startswith('__') and item['name'].endswith('__')):
            raise ValueError(
                f'scenarios/arenas/{arena["name"]}.yaml: objects[{index}].name: '
                f'{item["name"]} is reserved or already in the world'
            )
        sides, art = pad_sides(item), None
        if 'drawing' in item:
            scale = min(DRAWING_PIXELS_PER_M, DRAWING_PIXELS_MAX / max(sides))
            try:
                art = drawing.picture(drawing.find(item['drawing']['file']), sides, scale)
            except ValueError as exc:
                raise ValueError(f'scenarios/arenas/{arena["name"]}.yaml: objects[{index}].drawing: {exc}') from exc
        add_model(
            world,
            models,
            f'arena_{item["name"]}',  # Never the name of a stock model, which it would replace.
            item.get('marker'),
            [*item['position_enu_m'], item['height_m'], 0, 0, item['yaw_rad']],
            include_name=item['name'],
            pad=(*sides, item['height_m']) if sides else None,
            art=art,
        )


def prepare(data, output=Path('/tmp/reference-assets'), upstream=Path('/opt/px4/Tools/simulation/gz')):
    source, resource_paths = resolve_world(data, upstream)
    validate_rviz(data['rviz_config'])
    name = data['world']
    tree = ET.parse(source)
    world = tree.getroot().find('world')
    if world is None:
        raise ValueError(f'missing world element in {source}')
    if 'arena' in data and _contains_reference_marker(world):
        raise ValueError(
            f'scenarios/arenas/{data["arena"]["name"]}.yaml: world: {name} brings its own reference_marker; '
            'use a world without one, such as default, and list every marker under objects'
        )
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
    if reference_include is not None:
        marker = data['marker']
        model = models / 'reference_marker'
        marker_model = Path(get_package_share_directory('reference_sim')) / 'gz/models/reference_marker'
        shutil.copytree(marker_model, model, dirs_exist_ok=True)
        cv2.imwrite(str(model / 'materials/textures/marker.png'), marker_paper(marker))
        model_tree = ET.parse(model / 'model.sdf')
        model_tree.getroot().find(
            './/plane/size'
        ).text = f'{marker["size_m"] * PAPER_SCALE} {marker["size_m"] * PAPER_SCALE}'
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
        position = [spawn[i] + distractor['offset_enu_m'][i] for i in range(3)]
        add_model(
            world,
            models,
            f'reference_distractor_{index}',
            distractor,
            [*position, 0, 0, distractor.get('yaw_rad', 0.0)],
        )
    if 'arena' in data:
        add_arena(world, models, data['arena'], data['vehicle'])
    # PX4 spawns the top model through an absolute file URI, so resource-path
    # precedence alone only overrides included child models.
    try:
        vehicle_paths = prepare_vehicle(data, output, upstream, resource_paths)
    except (OSError, ValueError, ET.ParseError) as exc:
        raise ValueError(f'vehicles/{data["vehicle"]["name"]}.yaml: {exc}') from exc
    if evaluation.get('ground_truth'):
        target = models / data['vehicle']['model']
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
                'resource_paths': list(dict.fromkeys([*resource_paths, *vehicle_paths])),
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
        if 'arena' in data and 'objects' not in data['arena']:
            # tools/demo keeps where things are out of the run record that the missions' container reads.
            data['arena'] = json.loads((args.scenario_json.parent / 'evaluation/arena.json').read_text())
        if args.check:
            with tempfile.TemporaryDirectory() as output:
                prepare(data, output)
            # Only this container can read the world and the vehicle's model. tools/demo puts this into the run record.
            print(f'edra-record: {json.dumps(data, sort_keys=True)}')
        else:
            print(prepare(data))
    except (OSError, ValueError, LookupError, ET.ParseError, cv2.error) as exc:
        parser.exit(1, f'Cannot prepare simulation: {exc}\n')


if __name__ == '__main__':
    main()
