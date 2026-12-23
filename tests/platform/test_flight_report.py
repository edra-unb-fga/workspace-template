import math

import pytest

from flight_report import body_position, judge, report, streams_ready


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
        'command_count': 4,
    }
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
        data['estimate'].append({'t': t, 'heading': 360, 'speed': speed, 'valid': True})
        data['status'].append(
            {'t': t, 'seen': t, 'armed': armed, 'offboard': armed and t < 13, 'landing': t >= 13, 'failsafe': False}
        )
        data['landed'].append({'t': t, 'value': not air})
    return data


@pytest.mark.parametrize('case', ['leg', 'cancel', 'climb', 'descend'])
def test_pass(case):
    data = trial(case)
    data['truth'][70]['v'][2] = {'climb': 1, 'descend': -1}.get(case, 0)
    assert judge(data)[1] == []


@pytest.mark.parametrize(
    ('failure', 'stream', 'i', 'change'),
    [
        ('route_m', 'truth', 80, {'p': [6, 1, 3]}),
        ('speed_m_s', 'truth', 80, {'v': [2.41, 0, 0]}),
        ('tilt_deg', 'truth', 80, {'q': [0.5, 0, 0, math.sqrt(0.75)]}),
        ('heading_deg', 'estimate', 125, {'heading': 90}),
        ('arrival_m', 'truth', 125, {'p': [11, 0, 3]}),
        ('settle_m_s', 'truth', 125, {'v': [0, 0, 0.3]}),
        ('touchdown_down_m_s', 'truth', 160, {'v': [0, 0, -1.01]}),
        ('touchdown_side_m_s', 'truth', 160, {'v': [0.31, 0, 0]}),
        ('stop_m', 'truth', 80, {'p': [11.1, 0, 3]}),
        ('rise_m_s', 'estimate', 75, {'speed': 3.21}),
        ('stay airborne', 'status', 80, {'landing': True}),
        ('cancel at speed', 'estimate', 70, {'speed': 2.5}),
    ],
)
def test_bad_measurement(failure, stream, i, change):
    data = trial('cancel' if failure in ('stop_m', 'rise_m_s', 'stay airborne', 'cancel at speed') else 'leg')
    data[stream][i].update(change)
    assert judge(data)[1] == [failure]


@pytest.mark.parametrize('kind', ['command', 'setpoint', 'heartbeat'])
def test_takeover_latches(kind):
    data = trial()
    data['status'][80].update(offboard=False, seen=8.1)
    data['commands'].extend([{'t': 8.05, 'kind': kind}, {'t': 9, 'kind': kind}])
    data['command_count'] += 2
    metrics, failures = judge(data)
    assert failures == ['commands_after_takeover']
    assert metrics['commands_after_takeover'] == 2


@pytest.mark.parametrize('stream', ['truth', 'estimate', 'status', 'landed', 'commands'])
def test_interruption(stream):
    data = trial()
    del data[stream][1:60]
    assert report(data) == 1


def test_tilt_about_body_does_not_move_body():
    q = [0, math.sin(0.2), 0, math.cos(0.2)]
    assert body_position([-0.24 * math.sin(0.4), 0, -0.24 * math.cos(0.4)], q) == pytest.approx([0, 0, 0])


def test_no_stop():
    data = trial('cancel')
    for r in data['truth'][71:131]:
        r['v'] = [0, 0, 0.3]
    assert judge(data)[1] == ['braking limit']


@pytest.mark.parametrize('case', ['climb', 'descend'])
def test_wrong_vertical_direction(case):
    assert judge(trial(case))[1] == ['vertical direction']


def test_incomplete():
    data = trial()
    del data['end']
    assert report(data) == 1
    assert report({}) == 1


def test_missing_one_command():
    data = trial()
    data['command_count'] += 1
    assert report(data) == 1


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
    data['command_count'] += 2
    for row in data['status'][71:]:
        row.update(landing=True, offboard=False)
    assert judge(data)[1] == ['stay airborne']


def test_takeover_before_land_request():
    data = trial()
    data['status'][80].update(landing=True, offboard=False)
    data['commands'].append({'kind': 'command', 'code': 21, 't': 9})
    data['command_count'] += 1
    assert judge(data)[1] == ['commands_after_takeover']


def test_repeated_status_preserves_first_observation():
    data = trial()
    data['status'].insert(81, dict(data['status'][80], seen=8.05))
    assert judge(data)[1] == []
