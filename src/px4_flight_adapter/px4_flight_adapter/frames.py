"""The public flight API uses local ENU; PX4 uORB uses local NED."""

import math


def enu_to_ned(east, north, up):
    values = (east, north, up)
    if not all(math.isfinite(v) for v in values):
        raise ValueError('position must be finite')
    return north, east, -up


def ned_to_enu(north, east, down):
    values = (north, east, down)
    if not all(math.isfinite(v) for v in values):
        raise ValueError('position must be finite')
    return east, north, -down


def distance_enu(a, b):
    return math.dist(a, b)


# ---- for flight_node: PX4 speaks north/east/down and forward/right/down, ROS east/north/up and forward/left/up ----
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
