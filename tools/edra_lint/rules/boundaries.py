"""The simulator and PX4 must remain outside application code."""

import ast
import re

from edra_lint.files import CPP, argument

TELEMETRY = {
    'tools/failsafe.py': {'VehicleStatus', 'VehicleLocalPosition', 'VehicleLandDetected'},
    'tools/benchmark_sample.py': {'VehicleCommand', 'VehicleCommandAck'},
}
# The failsafe test is its own mission program, and the flight node lands without this.
SIGN_OF_LIFE = {'tools/failsafe.py': 'flight_interfaces.msg.MissionProgress'}


def _publishes(source, node, message):
    """node.create_publisher(message, ...)"""
    return (
        message is not None
        and isinstance(node, ast.Call)
        and source.symbol(node.func).endswith('.create_publisher')
        and source.symbol(argument(node, 0, 'msg_type')) == message
    )


def px4(files, report):
    """Only px4_flight_adapter imports or depends on px4_msgs or owns PX4 inputs. The failsafe and benchmark probes may subscribe to their specific telemetry types only, and publish nothing but the failsafe test's MissionProgress."""
    for source in files.values():
        if not source.name.startswith(('src/', 'tools/')) or source.name.startswith('src/px4_flight_adapter/'):
            continue
        allowed = TELEMETRY.get(source.name, set())
        command_subscriptions = set()
        if source.suffix == '.py':
            subscriptions = set()
            life = {
                target.id
                for node in source.nodes
                if isinstance(node, ast.Assign) and _publishes(source, node.value, SIGN_OF_LIFE.get(source.name))
                for target in node.targets
                if isinstance(target, ast.Name)
            }
            for call in source.nodes:
                if isinstance(call, ast.Call):
                    method = source.symbol(call.func).split('.')[-1]
                    if method == 'create_subscription':
                        message = source.symbol(argument(call, 0, 'msg_type'))
                        subscriptions.add(message)
                        if 'VehicleCommand' in allowed and message == 'px4_msgs.msg.VehicleCommand':
                            command_subscriptions.add(argument(call, 1, 'topic'))
                    elif allowed and method in {'create_publisher', 'publish'}:
                        sign = SIGN_OF_LIFE.get(source.name)
                        by = call.func.value if isinstance(call.func, ast.Attribute) else None
                        if not (_publishes(source, call, sign) or (isinstance(by, ast.Name) and by.id in life)):
                            report(source, call, 'Telemetry probes must remain read-only')
            for node in source.nodes:
                if not isinstance(node, ast.Import | ast.ImportFrom):
                    continue
                for item in node.names:
                    name = f'{node.module}.{item.name}' if isinstance(node, ast.ImportFrom) else item.name
                    if name.split('.')[0] == 'px4_msgs' and not (
                        name == f'px4_msgs.msg.{item.name}' and item.name in allowed and name in subscriptions
                    ):
                        report(source, node, f'PX4 import outside the adapter: {name}')
        elif source.path.name == 'package.xml':
            if error := source.xml.error:
                report(source, (error.lineno, error.offset + 1), f'Invalid package manifest: {error}')
            for tag, value, pos in source.xml.content:
                if tag.endswith('depend') and value == 'px4_msgs':
                    report(source, pos, 'PX4 package dependency outside the adapter')
        elif source.path.name == 'CMakeLists.txt' or source.suffix == '.cmake':
            code = re.sub(r'#[^\n]*', lambda m: ' ' * len(m[0]), source.text)
            for match in re.finditer(r'\bfind_package\s*\(\s*"?px4_msgs\b', code, re.I):
                report(source, source.location(match.start()), 'PX4 build dependency outside the adapter')
        elif source.suffix in CPP:
            for match in re.finditer(r'^[ \t]*(#)\s*include\s*[<"]px4_msgs/', source.cpp_no_comments, re.M):
                if source.cpp_code[match.start(1)] == '#':
                    report(source, source.location(match.start(1)), 'PX4 include outside the adapter')
        for value, pos in source.strings():
            if pos in command_subscriptions and re.fullmatch(r'^/fmu/in/vehicle_command(?:_v\d+)?', value):
                continue
            if re.search(r'(?:^|:=|\s)/fmu/in/', value):
                report(source, pos, 'PX4 input topic outside the adapter')


def truth(files, report):
    """Keep /evaluation and its descendants, /run/reference/evaluation and scenarios/arenas out of src, including launch remaps, XML and YAML. Only external evaluation tools may consume ground truth."""
    for source in files.values():
        if source.name.startswith('src/'):
            for value, pos in source.strings():
                if re.search(
                    r'(?:^|:=|\s|/run/reference)/evaluation(?:/|$|:=|\s)|\bevaluation/arena\.json|scenarios/arenas\b',
                    value,
                ):
                    report(source, pos, 'Ground truth is reserved for external evaluation')
