"""From a vehicle file to the numbers that the flight node and the mission program use. No ROS.

A vehicle here is what tools/scenario.py makes of vehicles/<name>.yaml and writes into the run record. PX4's part of
it is in tools/px4_settings.py. docs/vehicles.md explains every entry.
"""

import math

from .flight_core import FlightCore
from .flight_types import Numbers

# These blocks also serve PX4 or the reader, so their entries have names of their own.
NAMES = {
    'limits': {
        'sideways_speed_m_s': 'max_horizontal_speed',
        'climb_speed_m_s': 'max_climb_speed',
        'descent_speed_m_s': 'max_descent_speed',
        'turn_speed_deg_s': 'max_yaw_rate',
    },
    'braking': {'divisor_m_s2': 'brake_divisor', 'lead_s': 'brake_lead'},
    'allowed_space': {
        'radius_m': 'max_radius',
        'min_height_m': 'min_height',
        'max_height_m': 'max_height',
        'low_height_m': 'low_height',
        'low_sideways_m': 'low_sideways',
        'low_speed_m_s': 'low_speed',
    },
}
# In the block `flight`, an entry has the node's own name and its unit.
UNITS = {
    'm_s': ('default_horizontal_speed', 'default_vertical_speed', 'slow'),
    'deg_s': ('default_yaw_rate',),
    'deg': ('heading_tolerance',),
    'm': (
        'tolerance',
        'max_tolerance',
        'min_takeoff_height',
        'face_min_distance',
        'small_jump_sideways',
        'small_jump_height',
    ),
    's': (
        'settle_time',
        'timeout_extra',
        'brake_limit',
        'mission_dead_after',
        'hover_limit',
        'hover_warning',
        'position_max_age',
        'status_max_age',
        'status_max_age_to_land',
        'landed_max_age',
        'clock_stopped_after',
        'stamp_max_lead',
        'body_level_max_age',
        'heartbeat_before_offboard',
        'prepare_limit',
        'command_answer',
        'disarm_every',
        'quiet_after_start',
        'land_mode_limit',
        'land_log_after',
    ),
}
NAMES['flight'] = {f'{field}_{unit}': field for unit, names in UNITS.items() for field in names}
NAMES['flight']['timeout_factor'] = 'timeout_factor'
# In the same block, but for the mission program, whose parameter has the same name.
MISSION_PROGRAM = ('adapter_silence_s',)


def flight_parameters(vehicle):
    """The parameters of flight_node: each field of Numbers, in the node's own units."""
    known = {*NAMES['flight'], *MISSION_PROGRAM}
    for wrong, problem in (
        (vehicle['flight'].keys() - known, 'unknown'),
        (known - vehicle['flight'].keys(), 'missing'),
    ):
        if wrong:
            raise ValueError(f'flight.{min(wrong)}: {problem}')
    parameters = {'supervisor': vehicle['supervisor']}
    for block, names in NAMES.items():
        for name, field in names.items():
            value = float(vehicle[block][name])
            parameters[field] = math.radians(value) if name.endswith(('_deg', '_deg_s')) else value
    return parameters


def mission_parameters(vehicle):
    """What the mission program needs to know about the vehicle."""
    numbers = flight_parameters(vehicle)
    return {name: float(vehicle['flight'][name]) for name in MISSION_PROGRAM} | {
        'takeoff_limits': [numbers['min_takeoff_height'], numbers['min_height'], numbers['max_height']],
        'low_height': numbers['low_height'],
        'low_speed': numbers['low_speed'],
    }


def check(vehicle):
    """Raise ValueError if the flight node would refuse this vehicle."""
    FlightCore(Numbers.of(flight_parameters(vehicle)))
