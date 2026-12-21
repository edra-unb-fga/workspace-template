"""Input contract shared by ROS action callbacks and unit tests."""

import math


def valid_timeout(seconds):
    return math.isfinite(seconds) and 1 <= seconds <= 600


def valid_takeoff(altitude_m, timeout_s, armed):
    return not armed and math.isfinite(altitude_m) and altitude_m > 0 and valid_timeout(timeout_s)


def valid_goto(xyz, tolerance_m, hold_s, timeout_s, armed):
    return (
        armed
        and len(xyz) == 3
        and all(math.isfinite(v) for v in xyz)
        and math.isfinite(tolerance_m)
        and tolerance_m > 0
        and math.isfinite(hold_s)
        and hold_s > 0
        and valid_timeout(timeout_s)
    )


def valid_land(timeout_s, armed):
    return armed and valid_timeout(timeout_s)
