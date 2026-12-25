"""PX4 speaks north/east/down and forward/right/down, ROS east/north/up and forward/left/up."""

import math


def swap(vector):
    """North/east/down to east/north/up, or back. A value that is not known (NaN) stays unknown."""
    x, y, z = vector
    return float(y), float(x), -float(z)


def swap_heading(angle):
    """Clockwise from north to anticlockwise from east, or back."""
    return math.remainder(math.pi / 2 - angle, 2 * math.pi)


def attitude(q):
    """PX4's quaternion (w x y z, forward/right/down in north/east/down) as ROS has it (x y z w, flu in enu)."""
    w, x, y, z = map(float, q)
    k = math.sqrt(0.5)
    return k * (x + y), k * (x - y), k * (w - z), k * (w + z)


def yaw(q):
    """The heading of a ROS quaternion (x y z w), anticlockwise from x."""
    x, y, z, w = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
