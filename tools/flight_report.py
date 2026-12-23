"""Replay an x500 trial using only the Python standard library."""

import argparse
import itertools
import json
import math
from pathlib import Path

# Flight behaviour §§3, 7. All durations except the clock watchdog are simulated.
DEFAULT_SPEED = 2.0
TEST_LEG_PEAK = 2.4
TEST_LEG_TILT = 20
ARRIVAL = 0.4
SLOW = 0.3
SETTLE = 1.0
REQUESTED_HEADING = 6
CANCEL_SPEED = 3.0
STOP_DISTANCE = 5
SPEED_RISE = 0.2
BRAKING_LIMIT = 10
TOUCHDOWN_DOWN = 1
TOUCHDOWN_SIDEWAYS = 0.3
CLOCK_STOPPED = 10
GAPS = {'truth': 0.5, 'estimate': 0.5, 'status': 2.5, 'landed': 3.5}


def body_position(p, q):
    # x500_base model origin is below base_link. Rotate the offset before differencing.
    x, y, z, w = q
    up = (2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y))
    return [a + 0.24 * b for a, b in zip(p, up, strict=True)]


def window(rows, start, end):
    result = [r for r in rows if start <= r['t'] <= end]
    if not result:
        raise ValueError(f'empty interval {start}..{end}')
    return result


def streams_ready(data, now):
    return (
        all(
            len(data[k]) >= 2 and 0 < data[k][-1]['t'] - data[k][-2]['t'] <= gap and abs(now - data[k][-1]['t']) <= gap
            for k, gap in GAPS.items()
        )
        and data['estimate'][-1]['valid']
    )


def judge(data):
    failures = []
    metrics = {}

    def check(name, value, limit):
        metrics[name] = value
        if not value <= limit:
            failures.append(name)

    start, go, end = data['takeoff'], data['goto'], data['end']
    case = data['case']
    cancel = case != 'leg'
    cut = data['cancel'] if cancel else data['land']
    if not start < go < cut < end or case not in ('leg', 'cancel', 'climb', 'descend'):
        raise ValueError('invalid trial')
    for name, gap in GAPS.items():
        rows = data[name]
        # PX4 can resend an unchanged status. Receipt time never refreshes its source stamp.
        stamps = [r['t'] for r in rows]
        if name == 'status':
            stamps = [stamp for stamp, _ in itertools.groupby(stamps)]
        if (
            not stamps
            or stamps[0] > start
            or abs(end - stamps[-1]) > gap
            or any(not 0 < b - a <= gap for a, b in itertools.pairwise(stamps))
        ):
            raise ValueError(f'missing or interrupted {name}')
    if len(data['commands']) != data['command_count']:
        raise ValueError('interrupted command log')
    truth = data['truth']
    estimate = data['estimate']
    if not all(r['valid'] for r in window(estimate, go, data.get('land', end))):
        raise ValueError('invalid estimate')
    for r in truth[1:]:
        if (
            len(r['p']) != 3
            or len(r['v']) != 3
            or len(r['q']) != 4
            or not math.isclose(math.hypot(*r['q']), 1, abs_tol=1e-4)
        ):
            raise ValueError('invalid pose')
    origin = next(r['p'] for r in reversed(truth) if r['t'] <= start)
    leg = window(truth, go, cut)
    x, y, z = origin
    dx, dy, dz = data['target']
    if (dx, dy) != (12, 0) or data['heading_deg'] != 0:
        raise ValueError('expected 12 m east trial')

    def route_error(r):
        a, b, c = r['p']
        return math.dist((a, b, c), (x + min(dx, max(0, a - x)), y, z + dz))

    metrics['speed_m_s'] = max(math.hypot(*r['v'][:2]) for r in leg)
    metrics['tilt_deg'] = max(math.degrees(2 * math.asin(min(1, math.hypot(*r['q'][:2])))) for r in leg)
    if not cancel:
        if cut - go < SETTLE:
            raise ValueError('short leg')
        check('speed_m_s', metrics['speed_m_s'], TEST_LEG_PEAK)
        check('tilt_deg', metrics['tilt_deg'], TEST_LEG_TILT)
        check('route_m', max(map(route_error, leg)), ARRIVAL)
        settled = window(leg, cut - SETTLE, cut)
        check('arrival_m', max(math.dist(r['p'], (x + dx, y + dy, z + dz)) for r in settled), ARRIVAL)
        check('settle_m_s', max(math.hypot(*r['v']) for r in settled), math.nextafter(SLOW, 0))
        check(
            'heading_deg',
            max(
                abs(math.remainder(r['heading'] - data['heading_deg'], 360))
                for r in window(estimate, cut - SETTLE, cut)
            ),
            REQUESTED_HEADING,
        )
    else:
        brake_end = min(end, data.get('land', end), cut + BRAKING_LIMIT)
        brake = window(truth, cut, brake_end)
        before = leg[-1]
        metrics['cancel_vz_m_s'] = vz = before['v'][2]
        if (case == 'climb' and vz <= 0) or (case == 'descend' and vz >= 0):
            failures.append('vertical direction')
        slow = next((r['t'] for r in brake if math.hypot(*r['v']) < SLOW), None)
        if slow is None:
            failures.append('braking limit')
        else:
            metrics['slow_s'] = slow - cut
        check('stop_m', max(math.dist(before['p'][:2], r['p'][:2]) for r in brake), STOP_DISTANCE)
        metrics['height_excursion_m'] = max(abs(r['p'][2] - before['p'][2]) for r in brake)
        speed = window(estimate, go, cut)[-1]['speed']
        metrics['cancel_m_s'] = speed
        if speed < CANCEL_SPEED:
            failures.append('cancel at speed')
        check('rise_m_s', max(r['speed'] for r in window(estimate, cut, brake_end)) - speed, SPEED_RISE)
        if (
            'land' not in data
            or any(r['value'] for r in window(data['landed'], cut, brake_end))
            or any(
                (r['landing'] or not r['armed']) and r['seen'] < data['land']
                for r in window(data['status'], cut, brake_end)
            )
        ):
            failures.append('stay airborne')

    commands = data['commands']
    if not {'heartbeat', 'command', 'setpoint'} <= {r['kind'] for r in commands if start <= r['t'] <= cut}:
        raise ValueError('missing commands')
    # MAV_CMD_NAV_LAND can also be sent by the adapter during recovery.
    land_sent = min((r['t'] for r in commands if r.get('code') == 21), default=math.inf)
    controlled = False
    late = 0
    for r in window(data['status'], start, end):
        controlled |= r['offboard'] and r['armed']
        expected = (r['landing'] or not r['armed']) and r['seen'] >= land_sent
        if controlled and not expected and (r['failsafe'] or not r['offboard'] or not r['armed']):
            late = sum(c['t'] > r['seen'] for c in commands)
            break
    check('commands_after_takeover', late, 0)
    if (
        not controlled
        or data['status'][-1]['armed']
        or not data['landed'][-1]['value']
        or not any(not r['value'] for r in window(data['landed'], go, end))
    ):
        raise ValueError('missing flight or landing evidence')
    touch = next((i for i, r in enumerate(truth) if r['t'] > cut and r['p'][2] <= z + 0.05), None)
    if touch is None:
        raise ValueError('missing touchdown')
    impact = truth[touch]['v']
    check('touchdown_down_m_s', -impact[2], TOUCHDOWN_DOWN)
    check('touchdown_side_m_s', math.hypot(*impact[:2]), TOUCHDOWN_SIDEWAYS)
    return metrics, failures


def report(data):
    try:
        json.dumps(data, allow_nan=False)
        metrics, failures = judge(data)
    except (ValueError, TypeError, KeyError, IndexError, StopIteration, OverflowError) as exc:
        print('FAIL recording:', exc)
        return 1
    print(' '.join(f'{k}={v:.3f}' for k, v in metrics.items()))
    print('FAIL' if failures else 'PASS', *failures)
    return int(bool(failures))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('recording', type=Path)
    try:
        raise SystemExit(report(json.loads(parser.parse_args().recording.read_text())))
    except (OSError, ValueError) as exc:
        raise SystemExit(f'FAIL recording: {exc}') from exc
