"""Compare ROS-free simulator mirrors with the named core camera constants."""

import ast
import re
import shlex

from edra_lint.files import argument, literal

CAMERA = 'src/camera_tools/camera_tools/topics.py'
PX4 = 'src/px4_flight_adapter/px4_flight_adapter/topics.py'
FIELDS = {
    'image_topic': 'CAMERA_IMAGE_TOPIC',
    'info_topic': 'CAMERA_INFO_TOPIC',
    'depth_topic': 'DEPTH_IMAGE_TOPIC',
    'depth_info_topic': 'DEPTH_INFO_TOPIC',
    'expected_frame': 'OPTICAL_FRAME',
}
BRIDGE = {'rgb': 'image_topic', 'info': 'info_topic', 'depth': 'depth_topic', 'depth_info': 'depth_info_topic'}
MIRRORS = {
    'tools/bridge.py': set(FIELDS),
    'tools/scenario.py': set(FIELDS),
    'tools/benchmark_sim_sample.py': {'image_topic'},
    'docker/entrypoint-sim.sh': set(FIELDS),
}


def _python_mirrors(source):
    for node in source.nodes:
        if source.name == 'tools/scenario.py' and isinstance(node, ast.Assign):
            if source.symbol(node.targets[0]) == 'CAMERA_FIELDS' and isinstance(node.value, ast.Dict):
                for key, value in zip(node.value.keys, node.value.values, strict=True):
                    if literal(key) in FIELDS:
                        yield literal(key), value
            for target in node.targets:
                if (
                    isinstance(target, ast.Subscript)
                    and source.symbol(target.value) == 'camera'
                    and literal(target.slice) in FIELDS
                ):
                    yield literal(target.slice), node.value
        elif source.name == 'tools/bridge.py':
            if isinstance(node, ast.Tuple) and len(node.elts) >= 2:
                stream, topic = node.elts[:2]
                if isinstance(stream, ast.Subscript) and source.symbol(stream.value) in BRIDGE:
                    yield BRIDGE[source.symbol(stream.value)], topic
            if isinstance(node, ast.Call) and node.args and literal(node.args[0]) == '--frame':
                yield 'expected_frame', argument(node, 1, 'default')
        elif (
            source.name == 'tools/benchmark_sim_sample.py'
            and isinstance(node, ast.Compare)
            and isinstance(node.left, ast.Call)
            and node.left.args
            and literal(node.left.args[0]) == 'ros_topic_name'
            and isinstance(node.ops[0], ast.Eq)
        ):
            yield 'image_topic', node.comparators[0]


def _shell_mirrors(source):
    pairs = iter([('image_topic', 'info_topic'), ('depth_topic', 'depth_info_topic')])
    for number, line in enumerate(source.text.splitlines(), 1):
        if match := re.search(r'^\s*required_topics\+=\((.*)\)', line):
            for field, value in zip(next(pairs, ()), shlex.split(match[1]), strict=False):
                yield field, value, (number, 1)
        if match := re.search(r'^\s*bridge_args=\(.*?--frame\s+(\S+)', line):
            yield 'expected_frame', match[1].strip('"\''), (number, 1)


def _camera_constants(files, report):
    constants = {}
    if CAMERA in files:
        for stmt in files[CAMERA].tree.body:
            if isinstance(stmt, ast.Assign) and isinstance(stmt.targets[0], ast.Name):
                constants[stmt.targets[0].id] = literal(stmt.value)
        for symbol in FIELDS.values():
            if not isinstance(constants.get(symbol), str):
                report(files[CAMERA], (1, 1), f'Define {symbol} as a string constant')
    return constants


def topics(files, report):
    """Use camera_tools.topics and px4_flight_adapter.topics. Version every PX4 topic and keep each named scenario, simulator, bridge and RViz field aligned with its camera constant."""
    constants = _camera_constants(files, report)

    def check(source, field, value, pos):
        symbol = FIELDS[field]
        if symbol not in constants or value != constants[symbol]:
            report(source, pos, f'{field} must match {symbol} ({constants.get(symbol)!r})')

    for source in files.values():
        if source.path.parent.as_posix() == 'scenarios' and source.suffix == '.yaml':
            for doc in source.documents:
                camera = doc.get('camera') if isinstance(doc, dict) else None
                if not isinstance(camera, dict):
                    continue
                for field in FIELDS:
                    required = camera.get('kind') == 'depth' or (
                        camera.get('kind') == 'mono' and not field.startswith('depth_')
                    )
                    if required or field in camera:
                        offset = source.text.find(field + ':')
                        check(source, field, camera.get(field), source.location(max(0, offset)))
            continue
        if not source.name.startswith(('src/', 'tools/')) and source.name not in MIRRORS:
            continue
        permitted = set()
        if source.name in MIRRORS:
            missing = MIRRORS[source.name].copy()
            if source.suffix == '.py':
                for field, expr in _python_mirrors(source):
                    missing.discard(field)
                    check(source, field, literal(expr), expr or (1, 1))
                    permitted.add(expr)
            else:
                for field, value, pos in _shell_mirrors(source):
                    missing.discard(field)
                    check(source, field, value, pos)
            for field in sorted(missing):
                report(source, (1, 1), f'Missing simulator mirror for {field}')
            if source.suffix != '.py':
                continue
        if source.suffix == '.py':
            for node in source.nodes:
                if (
                    isinstance(node, ast.FunctionDef | ast.AsyncFunctionDef)
                    and node.name == 'versioned_px4_topic'
                    and source.name != PX4
                ):
                    report(source, node, 'Define versioned_px4_topic only in px4_flight_adapter.topics')
                if (
                    source.name == PX4
                    and isinstance(node, ast.Call)
                    and source.symbol(node.func) == 'versioned_px4_topic'
                ):
                    topic = argument(node, 0, 'base_topic')
                    if re.match(r'^/fmu/', str(literal(topic))):
                        permitted.add(topic)
                if (
                    source.name == CAMERA
                    and isinstance(node, ast.Assign)
                    and source.symbol(node.targets[0]) in FIELDS.values()
                    and re.match(r'^/camera/', str(literal(node.value)))
                ):
                    permitted.add(node.value)
        for value, pos in source.strings():
            if source.name == 'src/reference_bringup/config/camera.rviz' and re.match(r'^/camera(?:/|$)', value):
                check(source, 'image_topic', value, pos)
            elif re.match(r'^/(?:camera(?:/|$)|fmu/)', value) and pos not in permitted:
                report(
                    source,
                    pos,
                    f'Raw topic {value!r}',
                    'Import the camera constant or use versioned_px4_topic in the adapter topic module',
                )
