"""What RViz cannot draw by itself, as markers on `view/markers`: the targets of the map and the drone's state in words.

It commands nothing and remembers nothing: each message becomes its markers, and markers that nobody repeats vanish
after LIFETIME_S. docs/rviz.md explains the picture.
"""

import math
import textwrap

from flight_interfaces.msg import FlightCode, VehicleState
from rclpy.duration import Duration
from rclpy.node import Node
from std_msgs.msg import ColorRGBA
from target_interfaces.msg import Target, TargetList
from visualization_msgs.msg import Marker, MarkerArray

from node_tools.qos import FLIGHT, OBSERVATIONS
from node_tools.runtime import run

LIFETIME_S = 1.0  # `targets` and `flight/state` come at least five times a second
FADED_S = 30.0  # a target that was last seen this long ago is as pale as it gets
PALEST = 0.25
THINNEST_M = 0.02
LINE = 34  # characters. RViz draws wide gaps between words
WHITE, GREEN, ORANGE, GREY = (1.0, 1.0, 1.0), (0.2, 0.9, 0.3), (1.0, 0.6, 0.1), (0.6, 0.6, 0.6)
MARKS = {Target.MARK_VISITED: 'visited', Target.MARK_SKIPPED: 'skipped'}


def names(message, prefix=''):
    """The constants of a message in words: {4: 'moving'}."""
    found = (name for name in dir(message) if name.isupper() and name.startswith(prefix))
    return {getattr(message, name): name.removeprefix(prefix).lower().replace('_', ' ') for name in found}


PHASES, CONTROLS = names(VehicleState, 'PHASE_'), names(VehicleState, 'CONTROL_')
BATTERIES, CODES = names(VehicleState, 'BATTERY_'), names(FlightCode)


def seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9


def marker(frame, space, number, kind, place, size, color, alpha=1.0, text='', lifetime=LIFETIME_S):
    """Without a time stamp, RViz puts it where the frame is now, and moves it along with the frame."""
    out = Marker(ns=space, id=number, type=kind, action=Marker.ADD, text=text, frame_locked=True)
    out.header.frame_id = frame
    out.pose.position.x, out.pose.position.y, out.pose.position.z = place
    out.scale.x, out.scale.y, out.scale.z = size
    out.color = ColorRGBA(r=color[0], g=color[1], b=color[2], a=alpha)
    out.lifetime = Duration(seconds=lifetime).to_msg()
    return out


def target_markers(targets):
    """Each target: a dot, a disc as wide and high as 95 % of its errors, and its number, class, age and permission."""
    out = []
    for target in targets.targets:
        shown = LIFETIME_S
        p, age = target.place, max(0.0, seconds(targets.header.stamp) - seconds(target.last_seen))
        if target.may_land:
            color, verdict = GREEN, 'may land now'
            left = seconds(target.may_land_until) - seconds(targets.header.stamp)
            shown = min(shown, max(0.05, left))  # a yes disappears when it ends. 0 would mean for ever
        elif target.mark in MARKS:
            color, verdict = GREY, MARKS[target.mark]
        else:
            color, verdict = ORANGE, textwrap.fill(f'no landing: {target.reason}', LINE)
        alpha = max(PALEST, 1.0 - age / FADED_S)
        text = f'{target.id}: {target.class_id}\n{verdict}\nseen {age:.0f} s ago'
        wide, high = 2 * target.sideways_m, max(THINNEST_M, 2 * target.height_m)
        for space, kind, up, size, strength, words in (
            ('target', Marker.SPHERE, 0.0, (0.12, 0.12, 0.12), alpha, ''),
            ('target error', Marker.CYLINDER, 0.0, (wide, wide, high), 0.4 * alpha, ''),
            ('target text', Marker.TEXT_VIEW_FACING, 0.7, (0.0, 0.0, 0.18), alpha, text),
        ):
            out.append(
                marker(
                    targets.header.frame_id,
                    space,
                    target.id,
                    kind,
                    (p.x, p.y, p.z + up),
                    size,
                    color,
                    strength,
                    words,
                    shown,
                )
            )
    return out


def state_text(state):
    """What the drone does, why, and its battery. Only what matters now gets a line."""
    not_ready = '' if state.armed else state.not_ready_reason
    phase = PHASES.get(state.phase, state.phase)
    lines = [phase if state.detail == phase or state.detail in not_ready else f'{phase}: {state.detail}']
    if state.control in (VehicleState.CONTROL_PILOT, VehicleState.CONTROL_PX4):
        lines.append(f'flown by {CONTROLS[state.control]}')
    if state.mission_ending:
        lines.append(f'mission ends: {CODES.get(state.mission_ending_code, state.mission_ending_code)}')
    elif not state.mission_id and state.last_mission_id:
        lines.append(f'last mission: {CODES.get(state.last_mission_code, state.last_mission_code)}')
    if not_ready:
        lines.append(f'not ready: {not_ready}')
    left = '' if math.isnan(state.battery_remaining) else f' {state.battery_remaining:.0%}'
    lines.append(f'battery{left} {BATTERIES.get(state.battery, state.battery)}')
    return '\n'.join(textwrap.fill(line, LINE) for line in lines)


def state_marker(state):
    """Above the drone, or at the origin of `map` while nobody knows where the drone is."""
    battery_low = state.battery in (VehicleState.BATTERY_LOW, VehicleState.BATTERY_CRITICAL)
    color = ORANGE if battery_low or state.phase == VehicleState.PHASE_HANDED_OVER else WHITE
    frame = 'body_level' if state.position_valid else 'map'
    place, size = (0.0, 0.0, 1.2), (0.0, 0.0, 0.2)
    return marker(frame, 'state', 0, Marker.TEXT_VIEW_FACING, place, size, color, text=state_text(state))


class MissionView(Node):
    def __init__(self):
        super().__init__('mission_view')
        self.markers = self.create_publisher(MarkerArray, 'view/markers', OBSERVATIONS)
        self.create_subscription(TargetList, 'targets', self.on_targets, OBSERVATIONS)
        self.create_subscription(VehicleState, 'flight/state', self.on_state, FLIGHT)

    def on_targets(self, msg):
        self.markers.publish(MarkerArray(markers=target_markers(msg)))

    def on_state(self, msg):
        self.markers.publish(MarkerArray(markers=[state_marker(msg)]))


def main():
    run(MissionView)


if __name__ == '__main__':
    main()
