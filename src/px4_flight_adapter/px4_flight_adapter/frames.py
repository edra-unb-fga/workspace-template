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
