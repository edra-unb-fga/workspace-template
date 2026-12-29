"""ROS settings read once, before the node starts work."""

from rcl_interfaces.msg import ParameterDescriptor

# demo.launch.py gives this to every perception node, also to one that has no use for it.
GIVEN_TO_ALL = 'optical_frame'


def fixed(node, name, default):
    return node.declare_parameter(name, default, ParameterDescriptor(read_only=True)).value


def check_parameters(node, *, label='unknown parameter'):
    # rclpy silently keeps undeclared overrides. QoS overrides belong to ROS endpoints.
    unknown = sorted(
        name
        for name in node._parameter_overrides
        if not node.has_parameter(name) and name != GIVEN_TO_ALL and not name.startswith('qos_overrides.')
    )
    if unknown:
        raise ValueError(f'{label}: {", ".join(unknown)}')
