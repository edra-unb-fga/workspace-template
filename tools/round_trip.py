"""Replay an arena mission using only Gazebo truth, PX4 telemetry and commands."""

import argparse
import itertools
import json
import math
from pathlib import Path
from typing import NamedTuple

import flight_report as flight
from scenario import pad_offset

PAD_M = 0.3
HOME_M = 0.5
CONTACT_M = 0.005
CONTACT_S = 0.2
TAKEOFF_M = 0.5
# Standing on something that is neither ground nor pad: the body neither moves nor tilts. In 307 recordings with 7 h of
# flight no hover was this calm, and none would be with limits 2.5 times as wide.
REST_S = 1.5
REST_M = 0.0003
REST_DEG = 0.03


def resting(truth):
    """The times at which the drone stood still, whatever it stood on. Rests shorter than REST_S are not found."""
    still, i = set(), 0
    turn = math.radians(REST_DEG) / 2
    while i < len(truth):
        p, q = truth[i]['p'], truth[i]['q']
        opposite = [-v for v in q]  # the same attitude
        j = i + 1
        while (
            j < len(truth)
            and math.dist(p, truth[j]['p']) <= REST_M
            and min(math.dist(q, truth[j]['q']), math.dist(opposite, truth[j]['q'])) <= turn
        ):
            j += 1
        if truth[j - 1]['t'] - truth[i]['t'] >= REST_S - 1e-9:
            still.update(r['t'] for r in truth[i:j])
            i = j
        else:
            i += 1
    return still


def contacts(truth, pads, ground, feet, *, merge_hops=False):
    """Keep the *start* of each sustained contact, including contacts outside the target."""
    still = resting(truth)

    def grounded(row):
        x, y, z = row['p']
        height = z - ground
        return (
            abs(height) <= CONTACT_M
            or any(
                abs(height - pad['height_m']) <= CONTACT_M and pad_offset(pad, (x, y)) <= pad['pad_size_m'] / 2 + feet
                for pad in pads
            )
            or row['t'] in still
        )

    contact = []
    for on_ground, rows in itertools.groupby(truth, grounded):
        if on_ground:
            run = list(rows)
            if contact or run[-1]['t'] - run[0]['t'] >= CONTACT_S - 1e-9:
                contact.extend(run)
        elif contact and (not merge_hops or any(r['p'][2] - contact[-1]['p'][2] >= TAKEOFF_M for r in rows)):
            yield contact
            contact = []
    if contact:
        yield contact


def pad_under(place, pads, ground):
    x, y, z = place
    for pad in pads:
        if pad_offset(pad, (x, y)) <= pad['pad_size_m'] / 2 and abs(z - ground - pad['height_m']) <= CONTACT_M:
            return pad['name']
    return None


def required(rows, name):
    row = next(rows, None)
    if row is None:
        raise ValueError(f'missing {name}')
    return row


def expected_pad(data, pads):
    """Only a marked pad can be the answer. The detector configuration can exclude distractors."""
    name = data['arena'].get('landing_pad')
    marker = data.get('target_marker', {})
    choices = [
        pad
        for pad in pads
        if 'marker' in pad
        and (name is None or pad['name'] == name)
        and all(pad['marker'].get(k) == v for k, v in marker.items())
    ]
    if len(choices) != 1:
        raise ValueError(f'right pad: expected one matching marked pad, found {len(choices)}')
    return choices[0]


def check_flight(data, number, start, end, takeoff, touchdown, home, check):
    """Slice at disarm, before the next preparation starts sending heartbeats."""
    prefix = f'flight {number} '

    def metric(name, value, limit):
        check(prefix + name, value, limit)

    commands = [r for r in data['commands'] if start <= r['t'] <= end]
    command = flight.first_land(commands, start)
    if command is None:
        raise ValueError(f'missing {prefix}Land')
    land = command['t']
    if not takeoff['t'] < land < touchdown['t']:
        raise ValueError(prefix + 'Land outside flight')
    part = dict(data, takeoff=start, end=end, land=land, commands=commands)
    truth = flight.window(data['truth'], start, end)
    failures = []
    sent = flight.check_control(part, metric, failures)
    failures.extend(flight.check_localization(part, start, end))
    for reason in failures:
        check(prefix + reason, True, False, '==')
    leg = flight.window(truth, takeoff['t'], land)
    flight.check_motion(flight.motion(leg), metric)
    go = takeoff['t']
    if 'multi_flight' in data:
        # MultiFlight flies one straight waypoint per flight. Infer the start of travel from truth.
        route = data['multi_flight']
        departure = required((r for r in leg if math.hypot(*r['v'][:2]) >= flight.SLOW), prefix + 'travel')
        go = departure['t']
        metric(
            'takeoff_height_m', abs(departure['p'][2] - truth[0]['p'][2] - route['takeoff_m']), flight.TAKEOFF_HEIGHT_M
        )
        dx, dy, dz = route['waypoint_enu_m']
        if number == 2:
            dx, dy = 0, 0
        target = [home[0] + dx, home[1] + dy, home[2] + dz]
        leg = flight.window(leg, go, land)
        estimate = flight.window(data['estimate'], start, land)
        flight.check_route(leg, estimate, go, land, departure['p'], target, dz != route['takeoff_m'], False, metric)
        flight.check_arrival(leg, estimate, go, land, target, estimate[0]['heading'], metric)
    flight.check_takeoff(truth, start, go, truth[0]['p'], metric)
    # Use #87's approach band for impact speed. At rest even a hard landing has zero speed.
    flight.check_landing(part, truth, sent, land, touchdown['p'][2], metric)


def flights(data, check):
    """Find the actual flight intervals from position and PX4 state before checking how each was flown."""
    start, end = data['start'], data['end']
    truth = flight.window(data['truth'], start, end)
    status = flight.window(data['status'], start, end)
    landed = flight.window(data['landed'], start, end)
    initial_status = next(s for s in reversed(data['status']) if s['t'] <= start)
    initial_landed = next(r for r in reversed(data['landed']) if r['t'] <= start)
    if initial_status['armed'] or not initial_landed['value']:
        raise ValueError('missing initial landed and disarmed state')
    arena, feet = data['arena'], data['feet_m']
    pads = [obj for obj in arena['objects'] if 'pad_size_m' in obj]
    arm = required((s for s in status if s['armed']), 'first arm')['t']
    home = next(r['p'] for r in reversed(truth) if r['t'] <= arm)
    ground = home[2] - arena['takeoff']['height_m']
    print(f'Contact within {CONTACT_M} m for >= {CONTACT_S} s.')
    runs = contacts(truth, pads, ground, feet)
    origin = home
    for number, name in enumerate(('first', 'second'), 1):
        up = required((r for r in truth if r['t'] >= arm and r['p'][2] - origin[2] >= TAKEOFF_M), name + ' takeoff')
        check(name + ' takeoff height_m', up['p'][2] - origin[2], TAKEOFF_M, '>=')
        run = required(
            (run for run in runs if run[0]['t'] > up['t']), ('first' if number == 1 else 'home') + ' touchdown'
        )
        touch = run[0]
        at, until = touch['t'], run[-1]['t']
        xy = touch['p'][:2]
        print(f'Touchdown at {at:.3f} s, contact {until - at:.3f} s')
        if not any(not r['value'] and arm <= r['t'] < at for r in landed):
            raise ValueError(f'missing {name} airborne evidence')
        if any(not r['armed'] and arm <= r['t'] < at for r in status):
            raise ValueError(f'{name} disarmed before touchdown')
        actual = pad_under(touch['p'], pads, ground)
        distance = math.dist(home[:2], xy)
        last = until == truth[-1]['t']
        # The drone may have started on a pad, so coming back to that one is no landing on a pad either.
        no_pad = number == 1 and distance <= HOME_M and actual in (None, pad_under(home, pads, ground)) and last
        final = number == 2 or no_pad
        label = 'home' if final else 'first'
        if final:
            check('home touchdown distance_m', distance, HOME_M)
            check('home touchdown height error_m', abs(touch['p'][2] - home[2]), CONTACT_M)
        else:
            pad = expected_pad(data, pads)
            check('first touchdown distance_m', math.dist(pad['position_enu_m'], xy), PAD_M)
            check('feet extent_m', pad_offset(pad, xy) + feet, pad['pad_size_m'] / 2)
            check('feet top error_m', abs(touch['p'][2] - ground - pad['height_m']), CONTACT_M)
            check('right pad', actual, pad['name'], '==')

        if last:  # PX4's report can come after the last position, and still belongs to this contact
            until = end
        down = required((r for r in landed if at <= r['t'] <= until and r['value']), label + ' landed')
        print(f'PASS {label} landed at {down["t"]:.3f} s')
        disarm = required((s for s in status if at <= s['t'] <= until and not s['armed']), label + ' disarmed')
        print(f'PASS {label} disarmed at {disarm["t"]:.3f} s')
        if disarm['t'] < down['t']:
            raise ValueError(label + ' disarmed before landed')
        if any(not r['value'] and down['t'] <= r['t'] <= disarm['t'] for r in landed):
            raise ValueError(f'lost {label} landed before disarm')
        yield number, start, end if final else disarm['t'], up, touch, home
        if final:
            if (
                not last
                or any(s['armed'] for s in status if s['t'] > disarm['t'])
                or any(not r['value'] for r in landed if r['t'] > disarm['t'])
            ):
                raise ValueError('did not stay landed and disarmed at home')
            return

        start = disarm['t']
        if last:
            raise ValueError('missing second takeoff')
        arm = required((s for s in status if start < s['t'] <= until and s['armed']), 'second arm')['t']
        print(f'PASS second arm at {arm:.3f} s')
        if any(not s['armed'] and arm <= s['t'] <= until for s in status):
            raise ValueError('unexpected rearm and disarm before second takeoff')
        origin = next(r['p'] for r in reversed(run) if r['t'] <= arm)
        stood = run[-1]['p']
        check('second takeoff feet extent_m', pad_offset(pad, stood[:2]) + feet, pad['pad_size_m'] / 2)
        check('second takeoff feet top error_m', abs(stood[2] - ground - pad['height_m']), CONTACT_M)


def show(metrics):
    for name, value in metrics.items():
        print(name, f'{value:.4f}')


def judge(data):
    failed = False

    def check(name, value, limit, op='<='):
        nonlocal failed
        ok = value <= limit if op == '<=' else value >= limit if op == '>=' else value == limit
        failed |= not ok
        if op == '<=' and limit in (math.nextafter(90, 0), math.nextafter(flight.SLOW, 0)):
            op, limit = '<', math.nextafter(limit, math.inf)
        print('PASS' if ok else 'FAIL', name, f'{value:.4f}' if isinstance(value, float) else value, op, limit)

    flight.check_streams(data, data['start'], data['end'], data['start'], check)
    show(flight.check_estimate(data, data['start'], data['end'], check))
    for number, start, end, takeoff, touchdown, home in flights(data, check):
        check_flight(data, number, start, end, takeoff, touchdown, home, check)
    if failed:
        return 1
    return 2 if number == 1 else 0


class Touchdown(NamedTuple):
    time: float
    pad: str | None
    home: bool
    distance_m: float
    xy: list[float]


MANY_ERRORS = {
    'touchdown_down_m_s': 'hard-impact',
    'touchdown_side_m_s': 'hard-impact',
    'final_tilt_deg': 'tipped',
    'vertical_speed_wrong_s': 'vertical-speed',
    'heading_wrong_deg': 'heading',
}


def many_landings(data, expected=None):
    """Identify every sustained contact after launch, independently of the mission's claims."""
    start, end = data['start'], data['end']
    truth = flight.window(data['truth'], start, end)
    status = flight.window(data['status'], start, end)
    landed = flight.window(data['landed'], start, end)
    arena, feet = data['arena'], data['feet_m']
    pads = [p for p in arena['objects'] if 'pad_size_m' in p]
    origin = truth[0]['p']
    ground = origin[2] - arena['takeoff']['height_m']
    home = arena['takeoff'].get('position_enu_m', origin[:2])
    base = pad_under(origin, pads, ground)
    runs = list(contacts(truth, pads, ground, feet, merge_hops=True))
    if not runs or runs[0][0] != truth[0] or status[0]['armed'] or not landed[0]['value']:
        raise ValueError('missing initial landed and disarmed state')

    errors, hits = [], []
    estimate = flight.window(data['estimate'], start, end)
    for stream, rows in [('truth', truth), ('status', status), ('landed', landed), ('estimate', estimate)]:
        stamps = [start, *(r['t'] for r in rows), end]
        if any(not 0 <= b - a <= flight.GAPS[stream] + 1e-9 for a, b in itertools.pairwise(stamps)):
            errors.append(stream + '-gap')
    if any(r['failsafe'] for r in status):
        errors.append('failsafe')

    def check(name, value, limit):
        if not value <= limit:
            errors.append(MANY_ERRORS[name])

    in_flight = [r for r in estimate if flight.flying(data, r)]
    if not in_flight or not all(map(flight.usable, in_flight)):
        errors.append('estimate')
    else:
        flight.check_estimate(data, start, end, check)
    edges = [b['t'] for a, b in itertools.pairwise(status) if a['armed'] != b['armed']]
    if len(edges) != 2 * (len(runs) - 1) or status[-1]['armed']:
        errors.append('arm-count')
        if len(edges) // 2 > len(runs) - 1:
            errors.append('takeoff')  # An arm and disarm without a full rise.

    def site(place):
        """Which pad this is, if it is home, how far from the middle, and what is wrong with it."""
        xy, name = place[:2], pad_under(place, pads, ground)
        pad = next((p for p in pads if p['name'] == name), None)
        distance = math.dist(xy, home)
        at_home = name == base and distance <= HOME_M and abs(place[2] - origin[2]) <= CONTACT_M
        if pad and not at_home:
            distance = math.dist(xy, pad['position_enu_m'])
        if pad and ((not at_home and distance > PAD_M) or pad_offset(pad, xy) + feet > pad['pad_size_m'] / 2):
            return name, at_home, distance, 'edge'
        return name, at_home, distance, None if pad or at_home else 'off'

    def approach(way, height, name):
        """When the drone last could not touch the place: half a metre above it, or beside a pad that is higher than the
        ground. Every impact after that counts, so a bounce cannot hide the first one."""
        pad = next((p for p in pads if p['name'] == name and p['height_m'] > flight.TOUCHDOWN_BAND_M), None)
        away = [
            r['t']
            for r in way
            if r['p'][2] - height >= TAKEOFF_M or (pad and pad_offset(pad, r['p'][:2]) > pad['pad_size_m'] / 2 + feet)
        ]
        return away[-1] if away else max(way, key=lambda r: r['p'][2])['t']

    for i, (previous, run) in enumerate(itertools.pairwise(runs)):
        at, xy = run[0]['t'], run[0]['p'][:2]
        touches = [site(row['p']) for row in run]
        name, at_home, distance, fault = touches[0]
        if fault:
            errors.append(fault)
        # A hop or a slide belongs to the same landing only as long as every touch is as good as the first.
        elif any((pad, at_base, wrong) != (name, at_home, None) for pad, at_base, _, wrong in touches):
            errors.append('no-home' if at_home else 'left-pad')
        whole = [r for r in truth if r['t'] <= run[-1]['t']]
        above = approach([r for r in truth if previous[-1]['t'] < r['t'] < at], run[0]['p'][2], name)
        flight.check_landing(data, whole, math.inf, above, run[0]['p'][2], check)
        hits.append(Touchdown(at, None if at_home else name, at_home, distance, xy))

        if len(edges) < 2 * i + 2:
            continue
        arm, disarm = edges[2 * i : 2 * i + 2]
        until = end if run[-1] == truth[-1] else run[-1]['t']
        if not previous[0]['t'] <= arm < at <= disarm <= until:
            errors.append('disarm')
        if not any(arm <= r['t'] < at and r['p'][2] - previous[-1]['p'][2] >= TAKEOFF_M for r in truth):
            errors.append('takeoff')
        if not any(not r['value'] and arm <= r['t'] < at for r in landed):
            errors.append('no-airborne')
        down = [r['value'] for r in landed if at <= r['t'] <= disarm]
        if not any(down) or not all(down[down.index(True) :]):
            errors.append('no-landed')

    names = [hit.pad for hit in hits if hit.pad is not None]
    if expected is not None and names != list(expected):
        errors.append('wrong-pad')
    if len(names) != len(set(names)) or sum(hit.home for hit in hits) > 1:
        errors.append('repeat')
    left_after_disarm = edges and any(not r['value'] and r['t'] > edges[-1] for r in landed)
    if not hits or not hits[-1].home or runs[-1][-1] != truth[-1] or left_after_disarm:
        errors.append('no-home')
    return hits, errors


def judge_many(data, expected):
    hits, errors = many_landings(data, expected)
    for hit in hits:
        site = 'home' if hit.home else f'pad {hit.pad}' if hit.pad is not None else 'off pad'
        print(f'Touchdown at {hit.time:.3f} s: {site}, distance {hit.distance_m:.3f} m')
    if 'estimate' not in errors:
        found = {}
        height = flight.check_estimate(
            data, data['start'], data['end'], lambda name, value, _: found.update({name: value})
        )
        show(found | height)
    for error in errors:
        print('FAIL', error)
    if errors:
        return 1
    print('PASS landings' if len(hits) > 1 else 'came home safely, no pad visited')
    return 0 if len(hits) > 1 else 2


def report(data, *, many=False, expected=None):
    try:
        json.dumps(data, allow_nan=False)
        if many:
            return judge_many(data, expected)
        result = judge(data)
    except KeyError as exc:
        print('FAIL recording: missing', exc.args[0])
        return 1
    except (ValueError, TypeError, AttributeError, IndexError, StopIteration, OverflowError, ZeroDivisionError) as exc:
        print('FAIL', exc)
        return 1
    print(('PASS round trip', 'FAIL round trip', 'came home safely, no pad visited')[result])
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('recording', type=Path)
    parser.add_argument('--many', action='store_true', help='check contacts and disarms for any number of landings')
    parser.add_argument('--expect', nargs='+', metavar='PAD', help='expected pad names before home, in order')
    args = parser.parse_args()
    if args.expect and not args.many:
        parser.error('--expect needs --many')
    try:
        raise SystemExit(report(json.loads(args.recording.read_text()), many=args.many, expected=args.expect))
    except (OSError, ValueError) as exc:
        raise SystemExit(f'FAIL recording: {exc}') from exc
