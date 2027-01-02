import itertools
import math
import sys
from types import SimpleNamespace

import pytest
from px4_msgs.msg import VehicleLocalPosition

from flight_report import ROUTES, body_position, judge, report, streams_ready, trial_route


def trial(case='leg'):
    data = {
        'case': case,
        'takeoff': 1,
        'goto': 5,
        'land': 13,
        'end': 17,
        'height': 3,
        'target': [12, 0, 3],
        'heading_deg': 0,
        'truth': [],
        'estimate': [],
        'status': [],
        'landed': [],
        'commands': [{'kind': k, 't': 2} for k in ('command', 'heartbeat', 'setpoint')],
    }
    data['commands'].extend({'kind': 'heartbeat', 't': t} for t in range(3, 13))
    data['commands'].append({'kind': 'command', 'code': 21, 't': 13})
    if case != 'leg':
        data['cancel'] = 7
    for i in range(171):
        t = i / 10
        air = 2 <= t < 16
        armed = 1.5 <= t < 16.5
        moving = 5 < t <= (11 if case == 'leg' else 7)
        speed = (2 if case == 'leg' else 3) if moving else 0
        pos = min(max(0, t - 5) * 2, 12) if case == 'leg' else min(max(0, t - 5) * 3, 6)
        z = max(0, min(3, t - 1, 16 - t))
        data['truth'].append({'t': t, 'p': [pos, 0, z], 'q': [0, 0, 0, 1], 'v': [speed, 0, -1 if 13 < t <= 16 else 0]})
        data['estimate'].append(
            {'t': t, 'heading': 360, 'speed': speed, 'vz': data['truth'][-1]['v'][2], 'valid': True}
        )
        data['status'].append(
            {'t': t, 'seen': t, 'armed': armed, 'offboard': armed and t < 13, 'landing': t >= 13, 'failsafe': False}
        )
        data['landed'].append({'t': t, 'value': not air})
    return data


def sloped(case, error):
    data = trial(case)
    height, target = trial_route(case)
    data.update(height=height, target=target)
    for row in data['truth']:
        x, _, z = row['p']
        row['p'][2] = z / 3 * (height + x / 12 * (target[2] - height))
        if 5 < row['t'] <= 7:
            row['v'][2] = (target[2] - height) / 4
    data['truth'][60]['p'][1] = error
    return data


def to_its_end(case):
    data = trial()
    height, target = trial_route(case)
    data.update(case=case, height=height, target=target)
    for row, estimate in zip(data['truth'], data['estimate'], strict=True):
        x, _, z = row['p']
        row['p'][2] = z / 3 * (height + x / 12 * (target[2] - height))
        if 5 < row['t'] <= 11:
            row['v'][2] = estimate['vz'] = (target[2] - height) / 6
    return data


@pytest.mark.parametrize('case', ['leg', 'cancel', 'climb', 'descend'])
def test_pass(case):
    assert judge(sloped(case, 0) if case in ('climb', 'descend') else trial(case))[1] == []


@pytest.mark.parametrize(
    ('failure', 'stream', 'i', 'change'),
    [
        ('level_leg_m', 'truth', 80, {'p': [6, 1, 3]}),
        ('speed_m_s', 'truth', 80, {'v': [2.41, 0, 0]}),
        ('tilt_deg', 'truth', 80, {'q': [0.5, 0, 0, math.sqrt(0.75)]}),
        ('heading_deg', 'estimate', 125, {'heading': 368}),
        ('heading_wrong_deg', 'estimate', 80, {'heading': 371}),
        ('arrival_m', 'truth', 125, {'p': [11, 0, 3]}),
        ('settle_m_s', 'truth', 130, {'v': [0, 0, 0.3]}),
        ('touchdown_down_m_s', 'truth', 160, {'v': [0, 0, -1.01]}),
        ('touchdown_side_m_s', 'truth', 160, {'v': [0.31, 0, 0]}),
        ('stop_m', 'truth', 80, {'p': [11.1, 0, 3]}),
        ('rise_m_s', 'estimate', 75, {'speed': 3.21}),
        ('stay airborne', 'status', 80, {'landing': True, 'offboard': False}),
        ('vertical_m_s', 'truth', 80, {'v': [2, 0, -1.21]}),
        ('vertical_m_s', 'estimate', 80, {'vz': 1.21}),
    ],
)
def test_bad_measurement(failure, stream, i, change):
    data = trial('cancel' if failure in ('stop_m', 'rise_m_s', 'stay airborne') else 'leg')
    data[stream][i].update(change)
    extra = {'stop_m': ['hold_m'], 'stay airborne': ['lost control', 'commands_after_takeover']}
    assert sorted(judge(data)[1]) == sorted([failure, *extra.get(failure, [])])


@pytest.mark.parametrize('kind', ['command', 'setpoint', 'heartbeat', 'goto'])
def test_takeover_latches(kind):
    data = trial()
    data['status'][80].update(offboard=False, seen=8.1)
    data['commands'].extend([{'t': 8.05, 'kind': kind}, {'t': 9, 'kind': kind}])
    metrics, failures = judge(data)
    assert failures == ['lost control', 'commands_after_takeover']
    assert metrics['commands_after_takeover'] == 6


@pytest.mark.parametrize('stream', ['truth', 'estimate', 'status', 'landed', 'commands'])
def test_interruption(stream):
    data = trial()
    del data[stream][1:60]
    assert report(data) == 1


def test_tilt_about_body_does_not_move_body():
    q = [0, math.sin(0.2), 0, math.cos(0.2)]
    for height in (0.24, 1.0):
        origin = [-height * math.sin(0.4), 0, -height * math.cos(0.4)]
        assert body_position(origin, q, height) == pytest.approx([0, 0, 0])


def test_only_the_moment_of_arrival_has_to_be_slow():
    data = trial()
    data['truth'][125]['v'] = [0.39, 0, 0]
    assert judge(data)[1] == []


@pytest.mark.parametrize('case', ['climb', 'descend'])
def test_a_sloped_leg_has_its_own_limit(case):
    assert judge(sloped(case, 0.49))[1] == []
    assert judge(sloped(case, 0.51))[1] == ['sloped_leg_m']
    data = trial('cancel')
    data['truth'][60]['p'][1] = 0.41
    assert judge(data)[1] == ['level_leg_m']


@pytest.mark.parametrize('steady', [True, False])
def test_the_report_says_which_cancel_it_saw(steady, capsys):
    data = trial('cancel')
    data['estimate'][75]['speed'] = 3.3
    if not steady:
        for i in range(66, 71):
            data['estimate'][i]['speed'] = 3.4 - 0.2 * (70 - i)
    assert judge(data)[1] == (['rise_m_s'] if steady else [])
    assert report(data) == (1 if steady else 0)
    data['estimate'][75]['speed'] = 3.7
    assert ('speeding_up_rise_m_s' in judge(data)[1]) == (not steady)
    said = capsys.readouterr().out
    assert ('at steady speed' in said, 'still speeding up' in said) == (steady, not steady)
    data['truth'][80]['p'] = [11.1, 0, 3]
    assert 'stop_m' in judge(data)[1]  # in both


def test_outputs_without_a_stamp_of_their_own():
    """Then the time is that of the recorder, and the last heartbeat can arrive just after Land."""
    data = trial()
    data['commands'][-1].update(seen=13, on_arrival=True)
    data['commands'].append({'t': 13.004, 'seen': 13.004, 'on_arrival': True, 'kind': 'heartbeat'})
    assert judge(data)[1] == []
    data['commands'][-1].update(t=13.06, seen=13.06)  # a heartbeat later, it is one too many
    assert judge(data)[1] == ['commands_after_land']


def test_land_twice_without_a_stamp():
    data = trial()
    land = data['commands'][-1]
    assert land['code'] == 21
    land.update(seen=13, on_arrival=True)
    data['commands'].append({**land, 't': 13.004, 'seen': 13.004})
    assert judge(data)[1] == ['commands_after_land']


def test_no_stop():
    data = trial('cancel')
    for r in data['truth'][71:131]:
        r['v'] = [0, 0, 0.3]
    assert judge(data)[1] == ['braking limit']


@pytest.mark.parametrize('case', ['climb', 'descend'])
def test_wrong_vertical_direction(case):
    data = sloped(case, 0.0)
    data['truth'][70]['v'][2] *= -1
    assert judge(data)[1] == ['vertical direction']


def test_incomplete():
    data = trial()
    del data['end']
    assert report(data) == 1
    assert report({}) == 1


@pytest.mark.parametrize('stream', ['truth', 'estimate', 'status', 'landed'])
def test_startup_requires_advancing_samples(stream):
    data = trial()
    assert streams_ready(data, 17)
    data[stream][-1]['t'] = data[stream][-2]['t']
    assert not streams_ready(data, 17)
    data[stream].clear()
    assert not streams_ready(data, 17)


def test_adapter_initiated_landing_is_not_pilot_takeover():
    data = trial('cancel')
    del data['land']
    data['commands'].extend([{'kind': 'command', 'code': 21, 't': 7}, {'kind': 'command', 'code': 21, 't': 9}])
    for row in data['status'][71:]:
        row.update(landing=True, offboard=False)
    failures = judge(data)[1]
    assert failures == ['hold_m', 'height_excursion_m', 'stay airborne', 'lost control', 'commands_after_land']


def test_takeover_before_land_request():
    data = trial()
    data['status'][80].update(landing=True, offboard=False)
    data['commands'].append({'kind': 'command', 'code': 21, 't': 9})
    assert judge(data)[1] == ['lost control', 'commands_after_takeover', 'commands_after_land', 'landing_error_m']


def test_repeated_status_preserves_first_observation():
    data = trial()
    data['status'].insert(81, dict(data['status'][80], seen=8.05))
    assert judge(data)[1] == []


@pytest.mark.parametrize('jump', [False, True])
def test_goto_with_optional_jump(jump):
    data = trial()
    data['commands'][2]['kind'] = 'goto'
    if jump:
        data['commands'].append({'kind': 'setpoint', 't': 7})
    assert judge(data)[1] == []


@pytest.mark.parametrize(
    ('name', 'stream', 'index', 'change'),
    [
        ('hold_m', 'truth', 100, {'p': [4, 0, 3]}),
        ('brake_heading_deg', 'estimate', 80, {'heading': 90}),
        ('height_excursion_m', 'truth', 80, {'p': [6, 0, 4]}),
        ('level_leg_m', 'truth', 60, {'p': [3, 1, 3]}),
        ('landing_error_m', 'truth', 160, {'p': [8, 0, 0]}),
        ('final_tilt_deg', 'truth', 170, {'q': [1, 0, 0, 0]}),
    ],
)
def test_cancel_checks(name, stream, index, change):
    data = trial('cancel')
    data[stream][index].update(change)
    assert name in judge(data)[1]


@pytest.mark.parametrize('kind', ['command', 'heartbeat', 'goto', 'setpoint'])
def test_no_output_after_land(kind):
    data = trial()
    data['commands'].append({'t': 14, 'kind': kind, 'code': 21 if kind == 'command' else None})
    assert 'commands_after_land' in judge(data)[1]


def test_silent_takeover_and_old_land():
    data = trial()
    data['commands'][-1]['t'] = 0.5
    data['status'][80].update(offboard=False, landing=True)
    data['commands'] = [r for r in data['commands'] if r['t'] < 8]
    assert 'lost control' in judge(data)[1]


def test_late_receipt():
    data = trial()
    data['status'][80].update(offboard=False)
    data['commands'].append({'t': 7, 'seen': 9, 'kind': 'goto'})
    assert judge(data)[0]['commands_after_takeover'] == 6


def test_missing_heartbeats():
    data = trial()
    data['commands'] = [r for r in data['commands'] if r['kind'] != 'heartbeat' or r['t'] <= 3]
    assert 'heartbeat_gap_s' in judge(data)[1]


@pytest.mark.parametrize('stream', ['truth', 'estimate'])
def test_two_messages_may_have_the_same_time_but_not_three(stream):
    data = trial()
    data[stream].insert(70, dict(data[stream][70]))
    assert judge(data)[1] == []
    data[stream].insert(70, dict(data[stream][70]))
    with pytest.raises(ValueError, match=f'repeated {stream}'):
        judge(data)


@pytest.mark.parametrize('stream', ['truth', 'estimate'])
@pytest.mark.parametrize('fault', ['goes back', 'stands still'])
def test_a_time_that_goes_back_or_stands_still_is_a_fault(stream, fault):
    data = trial()
    rows = data[stream]
    if fault == 'goes back':
        rows[70], rows[71] = rows[71], rows[70]
    else:
        for row in rows[70:77]:
            row['t'] = rows[70]['t']
    with pytest.raises(ValueError, match=f'(missing or interrupted|repeated) {stream}'):
        judge(data)


def test_truth_gap():
    data = trial()
    del data['truth'][80]
    assert report(data) == 1


def test_preflight_gap():
    data = trial()
    del data['truth'][1:9]
    assert judge(data)[1] == []


def test_old_clock():
    from record_flight import wait_until

    times = iter([0, 150, 151])
    ready = iter([False, True])
    wait_until(lambda: next(times), lambda: None, lambda: next(ready), 90)


@pytest.mark.parametrize(('case', 'limit'), [('climb', 2), ('descend', 1.5)])
def test_vertical_speed_margin(case, limit):
    height, target = trial_route(case)
    assert 0 < abs(target[2] - height) * 3 / target[0] < limit


def test_initial_clock_watchdog(monkeypatch):
    import record_flight

    ticks = iter([0, 11])
    monkeypatch.setattr(record_flight.time, 'monotonic', lambda: next(ticks))
    with pytest.raises(RuntimeError, match='clock stopped'):
        record_flight.wait_until(lambda: 0, lambda: None, lambda: True, 90)


def test_missing_one_command():
    data = trial()
    del data['commands'][5]
    assert judge(data)[1] == ['heartbeat_gap_s']


def test_hold_until_land():
    data = trial('cancel')
    # Stretch the hover to 11 s and drift after the braking deadline.
    for key in ('truth', 'estimate', 'status', 'landed'):
        rows = data[key]
        for row in rows[120:]:
            row['t'] += 6
            if 'seen' in row:
                row['seen'] += 6
        rows[120:120] = [dict(rows[119], t=i / 10) for i in range(120, 180)]
    data['land'] += 6
    data['end'] += 6
    data['commands'][-1]['t'] += 6
    data['commands'].extend({'kind': 'heartbeat', 't': t} for t in range(13, 19))
    data['truth'][185]['p'] = [6, 0.5, 3]
    assert judge(data)[1] == ['hold_m']


def test_takeoff_leaves_route_then_returns():
    data = trial()
    data['truth'][30]['p'][1] = 8
    assert judge(data)[1] == ['takeoff_drift_m']


def test_tied_land_commands():
    data = trial()
    data['commands'].extend({'t': 13, 'kind': kind} for kind in ('heartbeat', 'goto'))
    assert judge(data)[1] == []
    data['commands'].append({'t': 13, 'kind': 'command', 'code': 21})
    assert judge(data)[0]['commands_after_land'] == 1


@pytest.mark.parametrize('axis', [0, 2])
def test_moves_before_land_command(axis):
    data = trial()
    data['commands'][-1]['t'] = 13.2
    data['commands'].append({'t': 13, 'kind': 'heartbeat'})
    for row in data['status'][130:132]:
        row.update(offboard=True, landing=False)
    data['truth'][131]['p'][axis] += 10
    assert 'landing_error_m' in judge(data)[1]


@pytest.mark.parametrize(('case', 'sign'), [('climb', 1), ('descend', -1)])
def test_returns_to_cancel_height(case, sign):
    data = sloped(case, 0.0)
    data['truth'][71]['p'][2] += sign * 0.7
    assert judge(data)[1] == []
    data['truth'][80]['p'][2] -= sign * 0.41
    assert judge(data)[1] == ['hold_m']


@pytest.mark.parametrize(('case', 'sign'), [('climb', 1), ('descend', -1)])
def test_vertical_cancel_neither_drifts_nor_goes_on(case, sign):
    data = sloped(case, 0.0)
    data['truth'][100]['p'][1] += 0.41
    assert judge(data)[1] == ['hold_m']
    data['truth'][100]['p'][1] -= 0.41
    for row in data['truth'][71:131]:
        row['p'][2] += sign * 1.51
    assert judge(data)[1] == ['height_excursion_m']


def test_land_status_ahead_of_clock():
    data = trial('cancel')
    data['status'][130]['seen'] = 12.996
    assert judge(data)[1] == []


def test_stuck_stamp_after_land():
    data = trial()
    data['commands'][-1]['seen'] = 13.1
    data['commands'].extend({'t': stamp, 'seen': t, 'kind': 'goto'} for stamp, t in [(12.9, 13.6), (0, 13.61)])
    assert judge(data)[0]['commands_after_land'] == 1


def test_slide_after_touchdown():
    data = trial()
    data['truth'][-1]['p'][0] += 8
    assert judge(data)[1] == ['landing_error_m']


@pytest.mark.parametrize('offset', [0.6, 1.1])
def test_actual_route_start(offset):
    data = trial()
    for row in data['truth'][50:111]:
        row['p'][2] -= offset * (1 - row['p'][0] / 12)
    assert judge(data)[1] == (['takeoff_height_m'] if offset > 1 else [])


def test_brake_heading_has_own_limit(monkeypatch):
    import flight_report

    monkeypatch.setattr(flight_report, 'REQUESTED_HEADING', 12)
    data = trial('cancel')
    data['estimate'][72]['heading'] = 7
    assert judge(data)[1] == ['brake_heading_deg']


def test_missing_land_command():
    data = trial()
    data['commands'].pop()
    assert 'missing Land' in judge(data)[1]


def test_land_before_takeoff_is_ignored():
    data = trial()
    data['commands'].insert(0, {'t': 0.5, 'kind': 'command', 'code': 21})
    data['commands'].insert(1, {'t': 1, 'kind': 'command', 'code': 21})
    assert judge(data)[1] == []


@pytest.mark.parametrize('spoiled', ['one low sample', 'first and last', 'one missing', 'most missing', 'slowing down'])
def test_only_steady_evidence_excuses_a_rise_in_speed(spoiled):
    data = trial('cancel')
    rows = data['estimate']
    rows[75]['speed'] = 3.7
    match spoiled:
        case 'one low sample':
            rows[69]['speed'] = 2.96
        case 'first and last':
            rows[66]['speed'], rows[70]['speed'] = 2.96, 3.04
        case 'one missing':
            rows[66]['speed'] = 1.0
            del rows[69]
        case 'most missing':
            rows[66]['speed'] = rows[67]['speed'] = 1.0
            del rows[68:70]
        case 'slowing down':
            for i in range(66, 70):
                rows[i]['speed'] = 3 + 0.1 * (70 - i)
    assert 'rise_m_s' in judge(data)[1]


def test_one_odd_sample_does_not_decide_how_fast_it_was():
    data = trial('cancel')
    data['estimate'][70]['speed'] = 2.5
    assert judge(data)[1] == []
    data['estimate'][70]['speed'], data['estimate'][75]['speed'] = 3.1, 3.25
    assert judge(data)[1] == ['rise_m_s']
    data = trial('cancel')
    for i in range(51, 70):
        data['estimate'][i]['speed'] = 2.0
    assert 'cancel at speed' in judge(data)[1]


@pytest.mark.parametrize('case, at_most', [('climb', 1.68), ('descend', 1.68), ('up', 1.2), ('down', 1.2)])
def test_a_slope_has_a_limit_for_its_vertical_speed(case, at_most):
    data = sloped(case, 0.0)
    if case in ('up', 'down'):
        data = to_its_end(case)
    data['truth'][65]['v'][2] = math.copysign(at_most - 0.01, data['truth'][65]['v'][2])
    assert judge(data)[1] == []
    data['truth'][65]['v'][2] *= (at_most + 0.01) / (at_most - 0.01)
    assert judge(data)[1] == ['vertical_m_s']


@pytest.mark.parametrize('case', ['climb', 'descend', 'up', 'down', 'flat', 'steep'])
def test_a_slope_that_was_flown_level_is_another_route(case):
    """In both heights that it knows."""
    height, target = trial_route(case)
    for level in (height, target[2]):
        data = trial('leg' if case in ('up', 'down', 'flat', 'steep') else 'cancel')
        data.update(case=case, height=level, target=[target[0], 0.0, level])
        with pytest.raises(ValueError, match='route'):
            judge(data)


def test_the_recorder_wants_every_speed_to_be_valid(monkeypatch):
    import record_flight

    heard, data = {}, {'estimate': []}
    node = SimpleNamespace(create_subscription=lambda kind, topic, callback, qos: heard.update({kind: callback}))
    monkeypatch.setitem(sys.modules, 'flight_trial', SimpleNamespace(fly=lambda *args: None))
    node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=0))
    record_flight.record(node, data, 0.24)
    names = ('xy_valid', 'z_valid', 'v_xy_valid', 'v_z_valid')
    for wrong in (None, *names):
        heard[VehicleLocalPosition](VehicleLocalPosition(**{name: name != wrong for name in names}))
        assert data['estimate'][-1]['valid'] == (wrong is None)
    heard[VehicleLocalPosition](VehicleLocalPosition(x=1.0, y=2.0, z=-3.0))
    assert data['estimate'][-1]['p'] == [2, 1, 3]  # east, north, up


@pytest.mark.parametrize('i', [69, 75])
def test_a_speed_that_is_not_a_number_is_no_recording(i, capsys):
    data = trial('cancel')
    data['estimate'][i]['speed'] = math.nan
    with pytest.raises(ValueError, match='invalid estimate'):
        judge(data)


@pytest.mark.parametrize('change', [{'speed': 0.31}, {'vz': -0.31}, {'speed': 0.22, 'vz': 0.22}])
def test_px4_has_to_think_it_is_slow_for_the_whole_settle_second(change):
    data = trial()
    data['estimate'][127].update(change)
    assert judge(data)[1] == ['settle_estimate_m_s']


@pytest.mark.parametrize('code', [21, 176, 400])
def test_no_command_at_all_after_land(code):
    """They share a topic with it, so the order in which they arrive is the order in which they were sent."""
    data = trial()
    data['commands'][-1].update(seen=13, on_arrival=True)
    data['commands'].append({'t': 13.004, 'seen': 13.004, 'on_arrival': True, 'kind': 'command', 'code': code})
    assert judge(data)[1] == ['commands_after_land']


@pytest.mark.parametrize('case', ['up', 'down'])
def test_a_sloped_leg_to_its_end(case):
    data = to_its_end(case)
    assert judge(data)[1] == []
    data['truth'][80]['p'][1] = 0.51
    assert judge(data)[1] == ['sloped_leg_m']


def test_only_the_routes_of_the_trials():
    for case in ROUTES:
        (low, near), (high, far) = trial_route(case), trial_route(case, long=True)
        assert (far[2] - high) * near[0] == pytest.approx((near[2] - low) * far[0])  # the same slope
        assert max(low, high, near[2], far[2]) <= 20 and min(low, high, near[2], far[2]) >= 1
    data = trial('cancel')
    data['target'] = [24, 0, 3]
    assert judge(data)[1] == []
    data['target'] = [23, 0, 3]
    with pytest.raises(ValueError, match='route'):
        judge(data)


def test_report_command_subscriptions(monkeypatch):
    from unittest.mock import Mock

    import flight_trial
    import record_flight
    from px4_flight_adapter import topics

    node = Mock()
    node.get_clock.return_value.now.return_value.nanoseconds = 1
    monkeypatch.setattr(flight_trial, 'fly', Mock())
    record_flight.record(node, {}, 0.24)
    subscribed = {call.args[1] for call in node.create_subscription.call_args_list}
    assert {
        topics.GOTO_SETPOINT_TOPIC,
        topics.TRAJECTORY_SETPOINT_TOPIC,
        topics.OFFBOARD_CONTROL_MODE_TOPIC,
        topics.VEHICLE_COMMAND_TOPIC,
    } <= subscribed


@pytest.mark.parametrize('clock, sample', [(7, 7.004), (7.004, 7)])
def test_cancel_stamp_includes_trigger(clock, sample):
    from unittest.mock import Mock

    import flight_trial

    trial = object.__new__(flight_trial.Trial)
    trial.data = {'estimate': [{'t': sample, 'speed': flight_trial.CANCEL_SPEED}] * 10}
    trial.now = lambda: clock
    trial.wait = lambda done, seconds: done() or pytest.fail('no cancel')
    handle, result = Mock(), Mock()
    result.result.return_value.result.code = flight_trial.FlightCode.CANCELLED
    assert trial.cancel_at_speed((handle, result)) == 7.004


def tour():
    """A good one: the leg, the turn, the hold, back at 3 m/s until the cancel, a stop within 3 m, and home."""
    data = {'takeoff': 0, 'goto': 5, 'turn': 13, 'hold': 17, 'second': 22, 'cancel': 24, 'third': 34, 'land': 38}
    data.update(heading_deg=10, truth=[], estimate=[], status=[], landed=[], commands=[], end=42)
    way = [(0, 0), (5, 0), (12, 12), (22, 12), (24, 6), (26, 3), (34, 3), (37, 0), (42, 0)]
    for i in range(421):
        t = i / 10
        (t0, x0), (t1, x1) = next((a, b) for a, b in itertools.pairwise(way) if t <= b[0])
        speed = (x1 - x0) / (t1 - t0)
        place = [1 + x0 + speed * (t - t0), 2, 0.2 + max(0, min(t, 3, 41 - t))]
        data['truth'].append({'t': t, 'p': place, 'v': [speed, 0, 0], 'q': [0, 0, 0, 1]})
        data['estimate'].append({'t': t, 'heading': 10 if t < 14 else 100, 'valid': True, 'speed': abs(speed), 'vz': 0})
        data['status'].append(
            {'t': t, 'seen': t, 'armed': 0.1 <= t < 41.5, 'offboard': t < 38, 'landing': t >= 38, 'failsafe': False}
        )
        data['landed'].append({'t': t, 'value': not 0.2 <= t < 41})
        if t < 38:
            data['commands'].extend({'kind': kind, 't': t} for kind in ('heartbeat', 'goto'))
    data['commands'].append({'kind': 'command', 'code': 21, 't': 38})
    return data


@pytest.mark.parametrize(
    'problem, expected',
    [
        ('short', 'Hold'),
        ('sparse', 'truth'),
        ('status', 'status'),
        ('landed', 'landed'),
        ('commands', 'commands'),
        ('offboard', 'lost control'),
        ('disarm', 'landing evidence'),
        ('impact', 'touchdown_down'),
        ('slow cancel', 'cancel at speed'),
    ],
)
def test_tour_needs_the_whole_recording(problem, expected):
    from flight_trial import judge_tour

    data = tour()
    if problem == 'short':
        data['second'] = data['hold'] + 0.01
    elif problem == 'sparse':
        del data['truth'][60:90]
    elif problem == 'offboard':
        data['status'][60]['offboard'] = False
    elif problem == 'disarm':
        data['status'][-1]['armed'] = True
    elif problem == 'impact':
        data['truth'][410]['v'][2] = -2
    elif problem == 'slow cancel':
        for row in data['estimate']:
            row['speed'] = 0
    else:
        del data[problem]
    with pytest.raises((RuntimeError, ValueError), match=expected):
        judge_tour(data)


@pytest.mark.parametrize(
    'failure, stream, t, change',
    [
        (None, 'truth', 0, {}),
        ('leg_peak_m_s', 'truth', 8, {'v': [2.41, 0, 0]}),
        ('leg_line_m', 'truth', 8, {'p': [6, 2.5, 3.2]}),
        ('leg_arrival_m', 'truth', 12.5, {'p': [12.5, 2, 3.2]}),
        ('leg_heading_deg', 'estimate', 8, {'heading': 17}),
        ('turn_arrival_m', 'truth', 16.5, {'p': [13, 2.5, 3.2]}),
        ('turned_heading_deg', 'estimate', 30, {'heading': 93}),
        ('hold_drift_m', 'truth', 19, {'p': [13, 2.5, 3.2]}),
        ('stop_m', 'truth', 28, {'p': [1.9, 2, 3.2]}),
        ('last_arrival_m', 'truth', 37.5, {'p': [1.5, 2, 3.2]}),
    ],
)
def test_the_tour_judges_the_whole_way(failure, stream, t, change):
    from flight_trial import judge_tour

    data = tour()
    data[stream][round(t * 10)].update(change)
    if failure is None:
        judge_tour(data)
        return
    with pytest.raises(RuntimeError, match=f'outside the limits: {failure}$'):
        judge_tour(data)


@pytest.mark.parametrize('stream, change', [('truth', {'p': [6, 2, math.nan]}), ('estimate', {'heading': math.nan})])
def test_a_tour_with_a_number_missing_is_no_recording(stream, change):
    from flight_trial import judge_tour

    data = tour()
    data[stream][80].update(change)
    with pytest.raises(ValueError, match='not JSON compliant'):
        judge_tour(data)


def _with_vision(data):
    import px4_settings

    data['localization'] = 'vision'
    for row in data['estimate']:
        row.update(dict.fromkeys(px4_settings.VISION_FORBIDDEN_LOCAL, False))
    times = [row['t'] for row in data['estimate']]
    data['estimator'] = [
        {
            't': t,
            **dict.fromkeys(px4_settings.VISION_REQUIRED_ESTIMATOR, True),
            **dict.fromkeys(px4_settings.VISION_FORBIDDEN_ESTIMATOR, False),
        }
        for t in times
    ]
    data['failsafe_flags'] = [{'t': t, **dict.fromkeys(px4_settings.VISION_REQUIRED_FAILSAFE, True)} for t in times]
    return data


def test_vision_flight_report_passes_and_catches_gps_gaps_or_missing_vision():
    from flight_trial import judge_tour

    good = _with_vision(trial('leg'))
    assert judge(good)[1] == []
    judge_tour(_with_vision(tour()))

    for stream, patch, expected in (
        ('estimator', {'cs_ev_pos': False}, 'vision aiding'),
        ('estimator', {'cs_gnss_pos': True}, 'no GPS'),
        ('estimate', {'xy_global': True}, 'no global position'),
        ('failsafe_flags', {'global_position_invalid': False}, 'no global position'),
    ):
        bad = _with_vision(trial('leg'))
        bad[stream][80].update(patch)
        assert expected in judge(bad)[1]
        bad_tour = _with_vision(tour())
        bad_tour[stream][80].update(patch)
        with pytest.raises(RuntimeError, match=expected):
            judge_tour(bad_tour)

    # A single sample, or a gap of more than 3.5 s at start, middle or end, must fail.
    for slice_fn in (
        lambda rows: [rows[80]],
        lambda rows: [r for r in rows if r['t'] >= 5.0],
        lambda rows: [r for r in rows if not (6.0 < r['t'] < 10.0)],
        lambda rows: [r for r in rows if r['t'] <= 13.0],
    ):
        gapped = _with_vision(trial('leg'))
        gapped['estimator'] = slice_fn(gapped['estimator'])
        assert any('estimator_status_flags' in f for f in judge(gapped)[1])

    missing = _with_vision(trial('leg'))
    missing['estimator'] = []
    assert report(missing) == 1


def test_translation_trap_saved_flight_logs_support_old_and_new_position_format():
    new_good = _with_vision(trial('leg'))
    del new_good['localization']
    new_good['position_sources'] = ['sim_truth']
    assert judge(new_good)[1] == []

    new_bad = _with_vision(trial('leg'))
    del new_bad['localization']
    new_bad['position_sources'] = ['sim_truth']
    new_bad['estimator'][80]['cs_gnss_pos'] = True
    assert 'no GPS' in judge(new_bad)[1]

    old_bad = _with_vision(trial('leg'))
    assert 'position_sources' not in old_bad and old_bad['localization'] == 'vision'
    old_bad['estimator'][80]['cs_gnss_pos'] = True
    assert 'no GPS' in judge(old_bad)[1]


@pytest.mark.parametrize('case', ['leg', 'tour', 'replace', 'takeover', 'killed'])
@pytest.mark.parametrize('problem', [None, 'gnss', 'gap'])
def test_recorder_main_writes_localization_and_enforces_vision_check(monkeypatch, tmp_path, case, problem):
    import json
    from pathlib import Path

    import rclpy

    import flight_trial
    import record_flight
    from px4_flight_adapter import topics

    (tmp_path / 'scenario.json').write_text(
        json.dumps(
            {
                'evaluation': {'ground_truth': True},
                'vehicle': {'position': {'sources': ['sim_truth']}, 'shape': {'body_height_m': 0.24}},
            }
        )
    )

    def mapped_path(raw):
        text = str(raw)
        if text == '/run/reference/scenario.json':
            return tmp_path / 'scenario.json'
        if text.startswith('/artifacts/'):
            return tmp_path / Path(text).name
        return Path(raw)

    monkeypatch.setattr(record_flight, 'Path', mapped_path)
    monkeypatch.setattr(sys, 'argv', ['record_flight.py', case])
    monkeypatch.setattr(rclpy, 'init', lambda: None)
    monkeypatch.setattr(rclpy, 'try_shutdown', lambda: None)

    callbacks = {}
    sim_now = [17.0]

    class FakeNode:
        def __init__(self, *_args, **_kwargs):
            pass

        def create_subscription(self, _kind, topic, callback, _qos):
            callbacks[topic] = callback

        def get_clock(self):
            return SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=round(sim_now[0] * 1e9)))

        def destroy_node(self):
            pass

    monkeypatch.setattr('rclpy.node.Node', FakeNode)

    def fake_fly(_node, data, _now, _wait, _ready):
        sample = tour() if case == 'tour' else trial('leg')
        if case == 'tour':
            sim_now[0] = sample['end']
            data.update({key: sample[key] for key in ('turn', 'hold', 'second', 'cancel', 'third')})
        data.update(
            takeoff=sample['takeoff'],
            goto=sample['goto'],
            land=sample['land'],
            height=sample.get('height'),
            target=sample.get('target'),
            heading_deg=sample['heading_deg'],
            truth=sample['truth'],
            status=sample['status'],
            landed=sample['landed'],
            commands=sample['commands'],
        )
        for i, row in enumerate(sample['estimate']):
            t = row['t']
            stamp = round(t * 1e6)
            callbacks[topics.VEHICLE_LOCAL_POSITION_TOPIC](
                SimpleNamespace(
                    timestamp=stamp,
                    x=0.0,
                    y=0.0,
                    z=0.0,
                    vx=0.0,
                    vy=row['speed'],
                    vz=-row['vz'],
                    heading=math.radians(90 - row['heading']),
                    xy_valid=True,
                    z_valid=True,
                    v_xy_valid=True,
                    v_z_valid=True,
                    xy_global=False,
                    z_global=False,
                )
            )
            if not (problem == 'gap' and t > 10.0):
                callbacks[topics.ESTIMATOR_STATUS_FLAGS_TOPIC](
                    SimpleNamespace(
                        timestamp=stamp,
                        cs_ev_pos=True,
                        cs_ev_hgt=True,
                        cs_ev_vel=True,
                        cs_ev_yaw=True,
                        cs_gnss_pos=(problem == 'gnss' and i == 80),
                        cs_gnss_vel=False,
                        cs_gps_hgt=False,
                        cs_gnss_yaw=False,
                        cs_aux_gpos=False,
                    )
                )
            callbacks[topics.FAILSAFE_FLAGS_TOPIC](
                SimpleNamespace(
                    timestamp=stamp,
                    global_position_invalid=True,
                    global_position_invalid_relaxed=True,
                )
            )

    monkeypatch.setattr(flight_trial, 'fly', fake_fly)
    rc = record_flight.main()
    saved = json.loads((tmp_path / f'flight-{case}.json').read_text())
    assert saved['position_sources'] == ['sim_truth']
    assert 'localization' not in saved
    assert saved['estimator'] and saved['failsafe_flags']
    assert rc == (0 if problem is None else 1)


def test_passive_recorder_waits_for_ground_and_never_flies(monkeypatch, capsys):
    import record_flight

    data = trial()
    data['case'] = 'round-trip'
    del data['end']
    waits = []

    def wait(predicate, timeout):
        waits.append(timeout)
        if len(waits) == 1:
            data['status'][-1]['armed'] = True
            assert not predicate()
            data['status'][-1]['armed'] = False
        assert predicate()

    monkeypatch.setattr('select.select', lambda *args: ([sys.stdin], [], []))
    record_flight.observe(data, lambda: 17.0, wait)
    assert data['start'] == 17.0 and len(waits) == 2
    assert 'Ready' in capsys.readouterr().out


@pytest.mark.parametrize('code', [21, 176, 400])
@pytest.mark.parametrize('case', ['takeover', 'killed'])
def test_silence_includes_vehicle_commands_from_the_start(case, code):
    from flight_trial import sent_after

    stray = {'kind': 'command', 'code': code, 't': 5.01, 'seen': 5.01}
    trial = SimpleNamespace(data={'case': case, 'commands': [stray]})
    assert sent_after(trial, 5) == [stray]


def test_takeover_exempts_only_the_two_mode_requests_it_sent():
    from unittest.mock import Mock

    import flight_trial
    from record_flight import command_fields

    data = {'commands': [], 'silent_index': 1}
    trial = SimpleNamespace(data=data, command=Mock(), now=iter([4, 10]).__next__)
    for mode in (flight_trial.LOITER, flight_trial.LAND):
        flight_trial.select(trial, mode)
        msg = trial.command.publish.call_args.args[0]
        data['commands'].append({'kind': 'command', 't': msg.timestamp / 1e6, 'seen': 5, **command_fields(msg)})
    assert flight_trial.sent_after(trial, 5) == []
    first, last = data['commands']
    wrong_sender = dict(last, source_component=1)
    wrong_mode = dict(last, mode=[1, 6, 0])
    data['commands'] = [first, first, wrong_sender, wrong_mode, last, last]
    assert flight_trial.sent_after(trial, 5) == [first, wrong_sender, wrong_mode, last]


def test_a_stream_message_from_just_before_is_not_a_sender_that_lives():
    from flight_trial import sent_after

    def rows(kind, at):
        return SimpleNamespace(data={'commands': [{'kind': kind, 't': at, 'seen': at}], 'silent_index': 0})

    for kind in ('heartbeat', 'goto'):
        assert sent_after(rows(kind, 5.1), 5) == []
        assert len(sent_after(rows(kind, 5.3), 5)) == 1
    assert len(sent_after(rows('command', 4.9), 5)) == 1


@pytest.mark.parametrize('case', ['leg', 'tour'])
def test_arming_must_be_seen_before_the_first_move(case):
    """Otherwise a recording without most of its statuses passes with one good moment just before Land."""
    from flight_report import check_control

    data = tour() if case == 'tour' else trial(case)
    check_control(data, lambda *_: None, [])
    for row in data['status']:
        if row['t'] < data['land'] - 0.1:
            row['armed'] = False
    data['commands'] = [r for r in data['commands'] if r['kind'] != 'heartbeat' or r['t'] >= data['land'] - 0.1]
    with pytest.raises(ValueError, match='lost control'):
        check_control(data, lambda *_: None, [])
