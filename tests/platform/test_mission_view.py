"""What `mission_view` makes of a target list and of flight/state, and that it can do nothing else."""

import math
import sys

import rclpy
from builtin_interfaces.msg import Time
from flight_interfaces.msg import FlightCode, VehicleState
from target_interfaces.msg import Target, TargetList
from visualization_msgs.msg import Marker

import edra_pytest

sys.path.insert(0, str(edra_pytest.repo_root() / 'src/target_map'))
from target_map import mission_view as view


def target(number=3, **values):
    out = Target(id=number, class_id='DICT_4X4_50:7', sideways_m=0.1, height_m=0.05, reason='not watched', **values)
    out.place.x, out.place.y, out.place.z = 1.0, 2.0, 0.5
    out.last_seen.sec = 100
    return out


def drawn(*targets, now=100):
    """The markers of one list, by what they show and which target they belong to."""
    msg = TargetList(targets=list(targets))
    msg.header.frame_id, msg.header.stamp.sec = 'mission', now
    return {(m.ns, m.id): m for m in view.target_markers(msg)}


def test_a_target_shows_where_how_sure_and_whether_to_land():
    markers = drawn(target(), target(4, may_land=True, may_land_until=Time(sec=100, nanosec=400_000_000)))
    assert len(markers) == 6
    dot, error, text = (markers[kind, 3] for kind in ('target', 'target error', 'target text'))
    assert (dot.pose.position.x, dot.pose.position.y, dot.pose.position.z) == (1.0, 2.0, 0.5)
    assert [round(v, 3) for v in (error.scale.x, error.scale.y, error.scale.z)] == [0.2, 0.2, 0.1]
    assert text.text == '3: DICT_4X4_50:7\nno landing: not watched\nseen 0 s ago'
    assert 'may land now' in markers['target text', 4].text
    assert markers['target', 4].color.g > markers['target', 4].color.r and dot.color.r > dot.color.g
    for marker in markers.values():
        # Drawn where the frame is now, and gone soon after the last message.
        assert marker.header.frame_id == 'mission' and marker.header.stamp.sec == marker.header.stamp.nanosec == 0
        assert marker.frame_locked and marker.action == Marker.ADD
    assert dot.lifetime.sec == 1
    assert 0.39 < markers['target', 4].lifetime.nanosec / 1e9 < 0.41  # a yes disappears when it ends
    ended = drawn(target(may_land=True, may_land_until=Time(sec=90)))['target', 3].lifetime
    assert ended.sec == 0 and 0 < ended.nanosec < 1e8


def test_a_target_fades_with_its_age_but_never_disappears():
    alpha = [drawn(target(), now=now)['target', 3].color.a for now in (100, 115, 130, 1000)]
    assert alpha == [1.0, 0.5, view.PALEST, view.PALEST]
    assert 'seen 15 s ago' in drawn(target(), now=115)['target text', 3].text


def test_a_mark_replaces_the_reason():
    assert 'visited' in drawn(target(mark=Target.MARK_VISITED))['target text', 3].text
    assert 'skipped' in drawn(target(mark=Target.MARK_SKIPPED))['target text', 3].text


def test_the_state_is_words_above_the_drone():
    state = VehicleState(
        mission_id='m1',
        phase=VehicleState.PHASE_MOVING,
        control=VehicleState.CONTROL_ADAPTER,
        armed=True,
        position_valid=True,
        detail='goal 3',
        not_ready_reason='in the air',
        battery=VehicleState.BATTERY_OK,
        battery_remaining=0.83,
    )
    marker = view.state_marker(state)
    assert marker.header.frame_id == 'body_level' and marker.text == 'moving: goal 3\nbattery 83% ok'
    calm = marker.color
    state.detail = 'moving'
    assert view.state_marker(state).text.startswith('moving\n')
    state.control, state.mission_ending = VehicleState.CONTROL_PILOT, True
    state.phase = VehicleState.PHASE_HANDED_OVER
    state.mission_ending_code = FlightCode.PILOT_TOOK_OVER
    marker = view.state_marker(state)
    assert 'flown by pilot\nmission ends: pilot took over' in marker.text and marker.color != calm


def test_without_a_position_the_reason_still_shows():
    state = VehicleState(
        not_ready_reason='silent: no data', detail='no data', battery_remaining=math.nan, last_mission_id='m0'
    )
    marker = view.state_marker(state)
    assert marker.header.frame_id == 'map'
    assert marker.text.splitlines() == ['idle', 'last mission: ok', 'not ready: silent: no data', 'battery unknown']


def test_it_only_publishes_markers():
    rclpy.init(domain_id=178)
    try:
        node = view.MissionView()
        own = {'/rosout', '/parameter_events'}
        topics = {name for name, _ in node.get_publisher_names_and_types_by_node('mission_view', '/')}
        assert topics - own == {'/view/markers'}
        assert not list(node.clients) and not node.get_client_names_and_types_by_node('mission_view', '/')
        node.on_targets(TargetList())
        node.on_state(VehicleState())
        node.destroy_node()
    finally:
        rclpy.shutdown()
