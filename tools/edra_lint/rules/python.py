"""ROS API and callback checks using Python syntax, without importing ROS."""

import ast
import re

from edra_lint.files import CPP, argument

FUNCTIONS = (ast.FunctionDef, ast.AsyncFunctionDef)
MESSAGES = {'Image', 'CameraInfo', 'CompressedImage'}


def _callback(source, call):
    callback = argument(call, 2, 'callback')
    if isinstance(callback, ast.Lambda):
        return callback
    if isinstance(callback, ast.Name | ast.Attribute):
        name = callback.id if isinstance(callback, ast.Name) else callback.attr
        scope = call
        while scope in source.parents:
            scope = source.parents[scope]
            if isinstance(scope, (ast.Module, ast.ClassDef, *FUNCTIONS)):
                for node in scope.body:
                    if isinstance(node, FUNCTIONS) and node.name == name:
                        return node
    return None


def _classes(source, names):
    """Names of the classes in this file that are built on one of these, however it is imported."""
    return {
        node.name
        for node in source.nodes
        if isinstance(node, ast.ClassDef) and any(source.symbol(b).split('.')[-1] in names for b in node.bases)
    }


def _detector_classes(files):
    """Names of DetectorNode and of every class that is built on it, in any file."""
    sources = [source for source in files.values() if source.suffix == '.py']
    detectors, size = {'DetectorNode'}, 0
    while len(detectors) > size:
        size = len(detectors)
        detectors = detectors.union(*(_classes(source, detectors) for source in sources))
    return detectors


def observers(files, report):
    """Camera observers use shared topics, sensor QoS, LatestSlot and evaluate_freshness. camera_tools.detector.DetectorNode does all of that. Keep OpenCV work outside image callbacks and flight control outside observers."""
    detectors = _detector_classes(files)
    for source in files.values():
        if not source.name.startswith('src/') or source.suffix != '.py':
            continue
        # The other camera tools are probes. The shared detector is an observer like any other.
        if source.name.startswith('src/camera_tools/') and source.path.name != 'detector.py':
            continue
        subscriptions = [
            node
            for node in source.nodes
            if isinstance(node, ast.Call)
            and source.symbol(node.func).split('.')[-1] == 'create_subscription'
            and source.symbol(argument(node, 0, 'msg_type')).split('.')[-1] in MESSAGES
        ]
        imported = any(name.split('.')[-1] in detectors for name in source.imports.values())
        if subscriptions or imported or _classes(source, detectors):
            _no_flight_control(source, report)
        if not subscriptions:
            continue
        callbacks = set()
        for call in subscriptions:
            qos = argument(call, 3, 'qos_profile')
            if source.symbol(qos) != 'rclpy.qos.qos_profile_sensor_data':
                report(source, qos or call, 'Use qos_profile_sensor_data as the fourth argument or qos_profile keyword')
            topic = argument(call, 1, 'topic')
            if not source.symbol(topic).startswith('camera_tools.topics.'):
                report(source, topic or call, 'Use a topic imported from camera_tools.topics')
            if source.symbol(argument(call, 0, 'msg_type')).endswith('CameraInfo'):
                continue
            if body := _callback(source, call):
                callbacks.add(body)
        for body in callbacks:
            for node in ast.walk(body):
                if isinstance(node, ast.Call):
                    fn = source.symbol(node.func)
                    if fn.startswith('cv2.') or fn.split('.')[-1] == 'imgmsg_to_cv2':
                        report(source, node, 'Move OpenCV work out of the image callback')
        referenced_symbols = {
            source.symbol(node) for node in source.nodes if isinstance(node, ast.Name | ast.Attribute)
        }
        for name in ('LatestSlot', 'evaluate_freshness'):
            qualified = f'camera_tools.perception.{name}'
            if qualified not in source.imports.values() and qualified not in referenced_symbols:
                report(source, subscriptions[0], f'Import {name} from camera_tools.perception')


def _no_flight_control(source, report):
    for node in source.nodes:
        if isinstance(node, ast.Import | ast.ImportFrom):
            prefix = f'{node.module}.' if isinstance(node, ast.ImportFrom) else ''
            if any(
                re.match(r'flight_interfaces(_next)?\.(action|srv)(\.|$)', prefix + item.name) for item in node.names
            ):
                report(source, node, 'Camera observers must not import flight actions or services')
        if isinstance(node, ast.Call) and source.symbol(node.func).split('.')[-1] == 'ActionClient':
            report(source, node, 'Camera observers must not create an ActionClient')


def callbacks(files, report):
    """Keep sleeps and blocking spins out of Node methods and nested callbacks. Top-level main loops and bounded C++ future or condition-variable waits are allowed."""
    for source in files.values():
        if not source.name.startswith('src/') or {'test', 'tests'}.intersection(source.path.parts):
            continue
        if source.suffix in CPP:
            for match in re.finditer(
                r'\b(?:std::this_thread::sleep_(?:for|until)|rclcpp::spin_until_future_complete)\s*\(', source.cpp_code
            ):
                report(
                    source,
                    source.location(match.start()),
                    'Blocking C++ sleep or spin',
                    'Use a timer or asynchronous continuation',
                )
        elif source.suffix == '.py':
            for call in source.nodes:
                if not isinstance(call, ast.Call):
                    continue
                fn = source.symbol(call.func)
                if (
                    fn == 'time.sleep'
                    or fn.startswith('rclpy.spin')
                    or fn.split('.')[-1] == 'spin_until_future_complete'
                ) and _inside_callback(source, call):
                    report(source, call, f'Blocking call to {fn}', 'Use a timer or asynchronous continuation')


def _inside_callback(source, node):
    in_function = False
    while node in source.parents:
        node = source.parents[node]
        if isinstance(node, ast.ClassDef) and any(source.symbol(b).split('.')[-1] == 'Node' for b in node.bases):
            return in_function
        if isinstance(node, FUNCTIONS) and node.name == 'main' and source.parents[node] is source.tree:
            return in_function
        if isinstance(node, (*FUNCTIONS, ast.Lambda)):
            in_function = True
    return False


def launch(files, report):
    """Scope OnProcessExit, OnProcessStart and OnProcessIO handlers to a non-None target_action so an observer failure cannot shut down unrelated nodes."""
    for source in files.values():
        if source.name.endswith('.launch.py'):
            for call in source.nodes:
                if isinstance(call, ast.Call) and source.symbol(call.func).split('.')[-1] in {
                    'OnProcessExit',
                    'OnProcessStart',
                    'OnProcessIO',
                }:
                    target = next((kw.value for kw in call.keywords if kw.arg == 'target_action'), None)
                    if target is None or (isinstance(target, ast.Constant) and target.value is None):
                        report(source, call, 'Specify a non-None target_action keyword')
