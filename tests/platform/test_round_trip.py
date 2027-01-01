"""Synthetic Gazebo and PX4 samples. No mission results or target map required."""

import math

import pytest

from round_trip import report


def recording(pad=(3, 0), home=(0, 0), second=True):
    data = {
        'arena': {
            'takeoff': {'height_m': 0},
            'landing_pad': 'east',
            'objects': [
                {
                    'name': name,
                    'position_enu_m': xy,
                    'pad_size_m': 1.2,
                    'yaw_rad': 0,
                    'height_m': 0.02,
                    'marker': {'id': 7},
                }
                for name, xy in [('east', [3, 0]), ('north', [0, 3])]
            ],
        },
        'feet_m': 0.2,
        'start': 0.5,
        'end': 18 if second else 9,
        'truth': [],
        'estimate': [],
        'status': [],
        'landed': [],
        'commands': [],
    }
    for i in range(data['end'] * 10 + 1):
        t = i / 10
        u = t if t < 9 or not second else t - 9
        start, end = ((0, 0), pad) if t < 9 or not second else (pad, home)
        fraction = min(1, max(0, (u - 3) / 2))
        xy = [a + fraction * (b - a) for a, b in zip(start, end, strict=True)]
        height = max(0, min(1, u - 1.5, 7 - u))
        if math.dist(xy, (3, 0)) <= 0.6 or math.dist(xy, (0, 3)) <= 0.6:
            height += 0.02
        data['truth'].append({'t': t, 'p': [*xy, height + 0.23], 'q': [0, 0, 0, 1], 'v': [0, 0, 0]})
        data['estimate'].append({'t': t, 'valid': True, 'speed': 0, 'vz': 0, 'heading': 0})
        data['landed'].append({'t': t, 'value': not 1.5 <= u < 7.3})
        data['status'].append(
            {'t': t, 'seen': t, 'armed': 1 <= u < 8, 'offboard': u < 6, 'landing': u >= 6, 'failsafe': False}
        )
        if 0.8 <= u < 6:
            data['commands'].extend({'kind': k, 't': t, 'seen': t} for k in ('heartbeat', 'goto'))
        if u == 6:
            data['commands'].append({'kind': 'command', 'code': 21, 't': t, 'seen': t})
    return data


def test_round_trip(capsys):
    assert report(recording()) == 0
    out = capsys.readouterr().out
    assert 'first touchdown' in out and 'second takeoff' in out and 'home disarmed' in out
    assert 'flight 1 touchdown_down_m_s' in out and 'flight 2 touchdown_down_m_s' in out


def test_missing_second_takeoff(capsys):
    assert report(recording(second=False)) == 1
    out = capsys.readouterr().out
    assert 'missing second takeoff' in out and 'home touchdown' not in out


def test_no_pad_return_is_distinct(capsys):
    data = recording(pad=(0.2, 0), second=False)
    data['arena']['objects'] = []
    data['arena'].pop('landing_pad')
    assert report(data) == 2
    assert 'came home safely, no pad visited' in capsys.readouterr().out
    data['status'][-1]['armed'] = True
    assert report(data) == 1


@pytest.mark.parametrize('second', [True, False])
def test_the_recording_may_end_right_after_the_disarm(second):
    data = recording(second=True) if second else recording(pad=(0.2, 0), second=False)
    disarm = 17 if second else 8
    data['truth'] = [r for r in data['truth'] if r['t'] < disarm]  # the last position came just before it
    for stream in ('status', 'landed', 'estimate', 'commands'):
        data[stream] = [r for r in data[stream] if r['t'] <= disarm]
    data['truth'].append(data['truth'][-1] | {'t': disarm - 0.05})
    data['end'] = disarm + 0.01
    assert report(data) == (0 if second else 2)


def from_a_pad(size=1.2, **places):
    """The drone starts on a pad of its own, 0.5 m high."""
    data = recording(**places)
    data['arena']['takeoff']['height_m'] = 0.5
    data['arena']['objects'].append(
        {'name': 'base', 'position_enu_m': [0, 0], 'pad_size_m': size, 'yaw_rad': 0, 'height_m': 0.5}
    )
    for r in data['truth']:
        if math.dist(r['p'][:2], (0, 0)) <= size / 2:
            r['p'][2] += 0.5
    return data


def test_home_can_be_a_raised_pad(capsys):
    assert report(from_a_pad()) == 0
    assert report(from_a_pad(pad=(0.2, 0), second=False)) == 2
    assert report(from_a_pad(size=0.6, home=(0.4, 0))) == 1  # beside it, on the ground
    assert 'FAIL home touchdown height' in capsys.readouterr().out


def test_first_contact_beside_pad_then_hop(capsys):
    data = recording()
    for r in data['truth'][70:74]:
        r['p'] = [2, 0, 0.23]
    data['truth'][74]['p'][2] += 0.25
    assert report(data) == 1
    assert 'FAIL first touchdown' in capsys.readouterr().out


def test_wrong_pad(capsys):
    data = recording(pad=(0, 3))
    data.update(visited=True, verified=True)
    assert report(data) == 1
    assert 'FAIL right pad' in capsys.readouterr().out


def test_feet_and_rotated_edges(capsys):
    data = recording(pad=(3.25, 0))
    pad = data['arena']['objects'][0]
    pad.update(pad_size_m=0.8, yaw_rad=math.pi / 4)
    assert report(data) == 0
    pad.update(yaw_rad=0)
    assert report(data) == 1
    assert 'FAIL feet' in capsys.readouterr().out


@pytest.mark.parametrize(
    ('pad', 'home', 'reason'),
    [
        ((3.31, 0), (0, 0), 'first touchdown'),
        ((3, 0), (1, 0), 'home touchdown'),
    ],
)
def test_distance_limits(capsys, pad, home, reason):
    assert report(recording(pad, home)) == 1
    assert 'FAIL ' + reason in capsys.readouterr().out


@pytest.mark.parametrize(('start', 'reason'), [(80, 'first disarmed'), (170, 'home disarmed')])
def test_disarm_before_leaving(capsys, start, reason):
    data = recording()
    for row in data['status'][start : start + 20]:
        row['armed'] = True
    assert report(data) == 1
    assert 'missing ' + reason in capsys.readouterr().out


@pytest.mark.parametrize(('start', 'reason'), [(73, 'first landed'), (163, 'home landed')])
def test_landed_at_contact(capsys, start, reason):
    data = recording()
    for row in data['landed'][start : start + 32]:
        row['value'] = False
    assert report(data) == 1
    assert 'missing ' + reason in capsys.readouterr().out


def test_armed_again_but_still_on_pad(capsys):
    data = recording()
    for r in data['truth'][90:]:
        r['p'] = [3, 0, 0.25]
    assert report(data) == 1
    assert 'missing second takeoff' in capsys.readouterr().out


def test_leaves_without_rearming(capsys):
    data = recording()
    for r in data['status'][90:]:
        r['armed'] = False
    assert report(data) == 1
    assert 'missing second arm' in capsys.readouterr().out


def test_ended_in_air(capsys):
    data = recording()
    data['end'] = 14
    for key in ('status', 'landed', 'truth', 'estimate', 'commands'):
        data[key] = [r for r in data[key] if r['t'] <= 14]
    assert report(data) == 1
    assert 'missing home touchdown' in capsys.readouterr().out


def test_truth_gap(capsys):
    data = recording()
    del data['truth'][70:76]
    assert report(data) == 1
    assert 'interrupted truth' in capsys.readouterr().out


@pytest.mark.parametrize('flight', [1, 2])
@pytest.mark.parametrize(
    ('stream', 'i', 'patch', 'reason'),
    [
        ('truth', 70, {'v': [0, 0, -1.01]}, 'touchdown_down_m_s'),
        ('truth', 70, {'v': [0.31, 0, 0]}, 'touchdown_side_m_s'),
        ('truth', 40, {'v': [2.41, 0, 0]}, 'speed_m_s'),
        ('truth', 40, {'q': [0.5, 0, 0, math.sqrt(0.75)]}, 'tilt_deg'),
        ('status', 40, {'offboard': False}, 'lost control'),
    ],
)
def test_flight_report_on_both_flights(capsys, flight, stream, i, patch, reason):
    data = recording()
    data[stream][i + 90 * (flight - 1)].update(patch)
    assert report(data) == 1
    assert f'FAIL flight {flight} {reason}' in capsys.readouterr().out


def test_landing_below_the_pad_surface(capsys):
    data = recording()
    for row in data['truth'][70:106]:
        row['p'][2] = 0.23
    assert report(data) == 1
    assert 'FAIL feet top' in capsys.readouterr().out


def test_cannot_lose_landed_before_disarm(capsys):
    data = recording()
    data['landed'][76]['value'] = False
    assert report(data) == 1
    assert 'lost first landed' in capsys.readouterr().out


def test_cannot_rise_again_outside_the_pad(capsys):
    data = recording()
    for row in data['truth'][87:108]:
        row['p'][0] = 3.5
    assert report(data) == 1
    assert 'FAIL second takeoff feet' in capsys.readouterr().out


def test_observe_the_whole_contact_even_on_an_early_second_arm(capsys):
    data = recording()
    data['status'][78]['armed'] = False
    assert report(data) == 1
    assert 'unexpected rearm' in capsys.readouterr().out


@pytest.mark.parametrize('flight', [1, 2])
@pytest.mark.parametrize(
    ('stream', 'i', 'patch', 'reason'),
    [
        ('truth', 40, {'p': [1.5, 1, 1.23]}, 'level_leg_m'),
        ('truth', 40, {'v': [1, 0, 1.21]}, 'vertical_m_s'),
        ('truth', 54, {'p': [1.5, 0, 1.23]}, 'arrival_m'),
        ('truth', 60, {'v': [0.3, 0, 0]}, 'settle_m_s'),
        ('estimate', 54, {'speed': 0.31}, 'settle_estimate_m_s'),
        ('estimate', 58, {'heading': 7}, 'heading_deg'),
    ],
)
def test_fixed_waypoint_checks(capsys, flight, stream, i, patch, reason):
    data = recording()
    data['multi_flight'] = {'takeoff_m': 1, 'waypoint_enu_m': [3, 0, 1]}
    for r in data['truth']:
        if 3 < r['t'] % 9 < 5:
            r['v'][0] = 1.5 if r['t'] < 9 else -1.5
    assert report(data) == 0
    data[stream][i + 90 * (flight - 1)].update(patch)
    assert report(data) == 1
    assert f'FAIL flight {flight} {reason}' in capsys.readouterr().out


def test_report_includes_gap_values_and_limits(capsys):
    assert report(recording()) == 0
    assert 'truth gap_s 0.1000 <= 0.1' in capsys.readouterr().out


def test_missing_end_is_explicit(capsys):
    data = recording()
    del data['end']
    assert report(data) == 1
    assert 'missing end' in capsys.readouterr().out


def test_reject_home_landed_flicker(capsys):
    data = recording()
    data['landed'][175]['value'] = False
    assert report(data) == 1
    assert 'did not stay landed' in capsys.readouterr().out


def test_stale_armed_status_is_not_another_arm(capsys):
    data = recording()
    data['status'][100]['t'] = 7.9
    assert report(data) == 1
    assert 'interrupted status' in capsys.readouterr().out


def test_a_distractor_is_not_the_expected_marker(capsys):
    data = recording()
    del data['arena']['landing_pad']
    del data['arena']['objects'][1]
    data['arena']['objects'][0]['marker'] = {'dictionary': 'DICT_4X4_50', 'id': 8}
    data['target_marker'] = {'dictionary': 'DICT_4X4_50', 'id': 7}
    assert report(data) == 1
    assert 'FAIL right pad' in capsys.readouterr().out


def test_departure_height_counts_from_rest_not_the_last_millimetres_of_contact():
    data = recording()
    data['truth'][105]['p'][2] += 0.004
    for row in data['truth'][106:160]:
        row['p'][2] = min(row['p'][2], 0.75)
    assert report(data) == 0


def test_first_sustained_contact_in_a_gazebo_descent():
    import json
    from pathlib import Path

    from round_trip import contacts

    sample = Path(__file__).parent / 'fixtures/pad_touchdown.jsonl'
    poses = [{'q': [0, 0, 0, 1], **json.loads(line)} for line in sample.read_text().splitlines()]
    pad = {'position_enu_m': [3.266, -1.978], 'yaw_rad': 1.004, 'height_m': 0.02, 'pad_size_m': 1.2}
    # Model origin at rest is 13 mm below its feet. Keep the first impact, before settling.
    (landing,) = contacts(poses, [pad], ground=-0.013, feet=0.2)
    assert landing[0]['t'] == 78.644


@pytest.mark.parametrize('arm', [1, 10])
def test_offboard_required_from_the_first_armed_status(arm, capsys):
    data = recording()
    for row in data['status']:
        if arm <= row['t'] < arm + 4.5:
            row['offboard'] = False
    assert report(data) == 1
    assert 'lost control' in capsys.readouterr().out


@pytest.mark.parametrize('arm', [1, 10])
def test_one_heartbeat_just_before_land_is_not_enough(arm, capsys):
    data = recording()
    data['commands'] = [
        row for row in data['commands'] if row['kind'] != 'heartbeat' or not arm - 0.2 <= row['t'] < arm + 4.9
    ]
    assert report(data) == 1
    assert 'heartbeat_gap_s' in capsys.readouterr().out


@pytest.mark.parametrize(('pad', 'result'), [((3.25, 0), 0), ((3, 0.15), 1)])
def test_a_drawn_pad_is_judged_by_its_own_sides(capsys, pad, result):
    data = recording(pad=pad)
    drawn = data['arena']['objects'][0]
    del drawn['marker'], drawn['pad_size_m']
    drawn['drawing'] = {'file': 'ref_pad_base.svg', 'size_m': [1.5, 0.6]}
    assert report(data) == result
    assert ('FAIL feet beyond the edge_m' in capsys.readouterr().out) == bool(result)


def several(*places):
    """One second per contact, including a takeoff and a disarm between stops."""
    data = recording()
    data.update(start=0, truth=[], landed=[], status=[])
    for x, y in [(0, 0), *places]:
        for i in range(20):
            t = len(data['truth']) / 20
            airborne = t >= 1 and i < 8
            on_pad = any(math.dist([x, y], p['position_enu_m']) <= 0.6 for p in data['arena']['objects'])
            height = 3 if airborne else 0.02 if on_pad else 0
            data['truth'].append({'t': t, 'p': [x, y, height], 'q': [0, 0, 0, 1], 'v': [0, 0, 0]})
            data['status'].append({'t': t, 'armed': t >= 1 and i < 15, 'failsafe': False})
            data['landed'].append({'t': t, 'value': not airborne})
    data['end'] = t
    return data


def test_many_landings(capsys):
    data = several((3, 0), (0, 3), (0, 0))
    assert report(data, many=True) == 0
    out = capsys.readouterr().out
    assert out.index('pad east') < out.index('pad north') < out.index('home')
    assert report(data, many=True, expected=['north', 'east']) == 1
    assert 'wrong-pad' in capsys.readouterr().out
    assert report(from_a_pad(), many=True, expected=['east']) == 0
    assert report(several((0, 0)), many=True) == 2


@pytest.mark.parametrize(
    ('places', 'reason'),
    [
        ([(3, 0), (3, 0), (0, 0)], 'repeat'),
        ([(3.4, 0), (0, 0)], 'edge'),
        ([(2, 0), (0, 0)], 'off'),
        ([(3, 0), (0, 3)], 'no-home'),
        ([(3, 0), (0.51, 0)], 'no-home'),
    ],
)
def test_bad_contacts(places, reason, capsys):
    assert report(several(*places), many=True) == 1
    assert reason in capsys.readouterr().out


def test_many_needs_evidence(capsys):
    data = several((3.2, 0), (0, 0))
    data['feet_m'] = 0.41
    assert report(data, many=True) == 1
    assert 'edge' in capsys.readouterr().out
    data['feet_m'] = 0.2
    del data['truth'][21:25]
    assert report(data, many=True) == 1
    assert 'truth-gap' in capsys.readouterr().out
    data = several((3, 0), (0, 0))
    for row in data['landed']:
        if 1 <= row['t'] < 2:
            row['value'] = False
    assert report(data, many=True) == 1
    assert 'no-landed' in capsys.readouterr().out
    data = several((3, 0), (0, 0))
    data['status'][-1]['armed'] = True
    assert report(data, many=True) == 1
    assert 'arm-count' in capsys.readouterr().out


def test_many_rejects_incomplete_final_evidence(capsys):
    data = several((3, 0), (0, 0))
    data['truth'] = data['truth'][:-4]
    assert report(data, many=True) == 1
    assert 'truth-gap' in capsys.readouterr().out
    data = several((3, 0), (0, 0))
    data['landed'][-2]['value'] = False
    assert report(data, many=True) == 1
    assert 'no-home' in capsys.readouterr().out


def test_many_requires_a_takeoff_between_contacts(capsys):
    data = several((3, 0), (0, 0))
    for r in data['truth']:
        if 2 <= r['t'] < 2.4:
            r['p'][2] = 0.5  # Only 0.48 m above the pad
    assert report(data, many=True) == 1
    assert 'takeoff' in capsys.readouterr().out


@pytest.mark.parametrize('index', [8, 33, 35, 53, 55])
def test_many_merges_ground_jitter_and_hops(index, capsys):
    data = several((3, 0), (0, 0))
    data['truth'][index]['p'][2] += 0.02
    assert report(data, many=True) == 0
    out = capsys.readouterr().out
    assert out.count('Touchdown') == 2
    assert 'Touchdown at 1.400 s: pad east' in out and 'Touchdown at 2.400 s: home' in out


@pytest.mark.parametrize(('stop', 'end', 'reason'), [((3, 0), (4.2, 0), 'left-pad'), ((0, 0), (0.6, 0), 'no-home')])
def test_many_rejects_a_hop_that_ends_beside_the_place(stop, end, reason, capsys):
    data = several((3, 0), (0, 0))
    after = 2 if stop == (3, 0) else 3
    down = [r for r in data['truth'] if after - 0.6 <= r['t'] < after]
    down[6]['p'][2] += 0.02
    for row in down[7:]:
        row['p'] = [*end, 0]
    assert report(data, many=True) == 1
    assert reason in capsys.readouterr().out


@pytest.mark.parametrize(
    ('stop', 'touched', 'reason'),
    [
        ((3, 0), (4.2, 0, 0), 'left-pad'),
        ((3, 0), (0, 3, 0.02), 'left-pad'),
        ((3, 0), (3.35, 0, 0.02), 'left-pad'),
        ((0, 0), (0.6, 0, 0), 'no-home'),
    ],
    ids=['ground', 'other pad', 'rim', 'beside home'],
)
def test_many_rejects_a_touch_elsewhere_even_when_it_comes_back(stop, touched, reason, capsys):
    data = several((3, 0), (0, 0))
    after = 2 if stop == (3, 0) else 3
    down = [r for r in data['truth'] if after - 0.6 <= r['t'] < after]
    down[6]['p'][2] += 0.2
    down[7]['p'] = list(touched)
    down[8]['p'][2] += 0.2
    assert report(data, many=True) == 1
    assert reason in capsys.readouterr().out


def test_many_rejects_a_slide_to_the_rim(capsys):
    data = several((3, 0), (0, 0))
    for i, row in enumerate(r for r in data['truth'] if 1.4 <= r['t'] < 2):
        row['p'][0] += 0.05 * i
    assert report(data, many=True) == 1
    assert 'left-pad' in capsys.readouterr().out


def stand(data, start, end, height, tilt=0.0, moving=0.0, rocking=0.0):
    """Between the times the drone stands at (1.5, 0), or moves there by that many metres a second, or rocks."""
    for i, row in enumerate(data['truth']):
        if start <= row['t'] <= end:
            row['p'] = [1.5 + moving * (row['t'] - start), 0, height]
            half, sign = (tilt + rocking * (i % 2)) / 2, (-1) ** i  # q and -q are the same attitude
            row['q'] = [sign * math.sin(half), 0, 0, sign * math.cos(half)]


def long_flight():
    """Three seconds more in the air on the way to the pad."""
    data = several((3, 0), (0, 0))
    for stream in ('truth', 'status', 'landed'):
        extra = [data[stream][24] | {'t': 1.2 + i / 20} for i in range(60)]
        later = [r | {'t': r['t'] + 3} for r in data[stream][24:]]
        data[stream] = data[stream][:24] + extra + later
    for i, row in enumerate(data['truth'][24:84]):
        row['p'] = [1.5, 0.001 * i, 3]
    data['end'] += 3
    return data


@pytest.mark.parametrize(('height', 'tilt'), [(0.01, 0.05), (0.5, 0)], ids=['pad edge', 'box'])
def test_many_sees_a_rest_on_something_that_is_no_pad(height, tilt, capsys):
    data = long_flight()
    assert report(data, many=True) == 0
    stand(data, 1.5, 3.5, height, tilt)
    assert report(data, many=True) == 1
    assert 'FAIL off' in capsys.readouterr().out


@pytest.mark.parametrize('hover', [{'moving': 0.0006}, {'rocking': math.radians(0.1)}])
def test_a_calm_hover_is_no_rest(hover):
    data = long_flight()
    stand(data, 1.5, 3.5, 3, **hover)
    assert report(data, many=True) == 0


def test_round_trip_sees_a_rest_on_a_box(capsys):
    data = recording()
    stand(data, 3, 5, 0.7)
    assert report(data) == 1
    assert 'FAIL first touchdown' in capsys.readouterr().out


@pytest.mark.parametrize(
    ('stream', 'at', 'change', 'reason'),
    [
        ('truth', 28, {'v': [0, 0, -1.01]}, 'hard-impact'),
        ('truth', 28, {'v': [0.31, 0, 0]}, 'hard-impact'),
        ('truth', 39, {'q': [1, 0, 0, 0]}, 'tipped'),
        ('status', 25, {'failsafe': True}, 'failsafe'),
        ('estimate', 12, {'valid': False}, 'estimate'),
        ('estimate', 12, {'heading': 11}, 'heading'),
    ],
)
def test_many_rejects_a_bad_flight(stream, at, change, reason, capsys):
    data = several((3, 0), (0, 0))
    data[stream][at].update(change)
    assert report(data, many=True) == 1
    assert f'FAIL {reason}\n' in capsys.readouterr().out


def test_many_judges_the_first_impact_and_not_the_one_after_a_bounce(capsys):
    data = several((3, 0), (0, 0))
    data['truth'][27].update(p=[3, 0, 0.03], v=[0, 0, -2])
    data['truth'][28].update(p=[3, 0, 0.2])
    assert report(data, many=True) == 1
    assert 'FAIL hard-impact' in capsys.readouterr().out


@pytest.mark.parametrize(('impact', 'code'), [([0, 0, -0.9], 0), ([3, 0, -6], 1)])
def test_many_judges_the_impact_on_a_raised_pad_after_a_low_flight(impact, code, capsys):
    data = from_a_pad()
    for i, row in enumerate(data['truth'][90:]):
        row['p'][2] = min(
            row['p'][2], 1.18 + 0.001 * (i % 2)
        )  # 0.93 m above the pad it leaves, 0.45 m above the one it lands on
    data['truth'][160]['v'] = impact
    assert report(data, many=True) == code
    assert ('FAIL hard-impact' in capsys.readouterr().out) == bool(code)


def test_many_ignores_the_speed_beside_a_raised_pad_before_the_landing(capsys):
    data = several((3, 0), (0, 0))
    data['arena']['objects'][0]['height_m'] = 1.5
    for row in data['truth']:
        if row['p'] == [3, 0, 0.02]:
            row['p'] = [3, 0, 1.5]
    data['truth'][26].update(p=[1.5, 0, 1.54], v=[0.5, 0, 0])
    data['truth'][27].update(p=[3, 0, 1.6])
    assert report(data, many=True) == 0
    data['truth'][28].update(v=[0.5, 0, 0])
    assert report(data, many=True) == 1
    assert 'FAIL hard-impact' in capsys.readouterr().out


@pytest.mark.parametrize('many', [False, True])
def test_the_time_on_the_ground_is_no_time_of_wrong_vertical_speed(many, capsys):
    data = recording()
    for i in (72, 105):  # the last one in the air of the first flight, and the first one of the second
        assert not data['landed'][i]['value']
        data['estimate'][i]['vz'] = 0.5
    assert report(data, many=many) == 0
    assert 'vertical_speed_wrong_s 0.0000' in capsys.readouterr().out


@pytest.mark.parametrize('many', [False, True])
def test_px4_must_notice_that_it_sinks(many, capsys):
    data = recording()
    for row in data['truth']:
        row['v'] = [0, 0, -0.5 if 2 <= row['t'] <= 7 else 0]
    assert report(data, many=many) == 0
    assert 'vertical_speed_wrong_s 5.0' in capsys.readouterr().out
    data['truth'][19]['v'] = [0, 0, -0.5]
    assert report(data, many=many) == 1
    assert 'FAIL vertical' in capsys.readouterr().out


def test_height_error_is_reported_from_the_start(capsys):
    data = recording()
    for true, row in zip(data['truth'], data['estimate'], strict=True):
        row['p'] = [*true['p'][:2], true['p'][2] - 7 + (0.4 if 3 < row['t'] < 4 else 0)]
    assert report(data) == 0
    assert report(data, many=True) == 0
    assert capsys.readouterr().out.count('height_wrong_m 0.4000') == 2


def test_heading_is_compared_with_the_truth(capsys):
    data = recording()
    turned = math.radians(11)
    for row in data['truth']:
        row['q'] = [0, 0, math.sin(turned / 2), math.cos(turned / 2)]
    assert report(data) == 1
    assert 'FAIL heading_wrong_deg 11.0' in capsys.readouterr().out
