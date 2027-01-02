"""Replay an x500 trial using only the Python standard library."""

import argparse
import bisect
import itertools
import json
import math
import statistics
from pathlib import Path

from px4_settings import check_vision_flight

# Flight behaviour §§3, 7. All durations except the clock watchdog are simulated.
TEST_LEG_PEAK = 2.4
TEST_LEG_TILT = 20
# What each trial asks for. As sideways, where 2.4 is the limit for 2 m/s, it may be a fifth faster now and then.
DEFAULT_VERTICAL, CANCEL_VERTICAL, FASTER = 1.0, 1.4, 1.2
ARRIVAL = 0.4
SLOW = 0.3
SETTLE = 1.0
REQUESTED_HEADING = 6
CANCEL_SPEED = 3.0
STOP_DISTANCE = 5
SPEED_RISE = 0.2  # For a cancel at steady speed.
LEVEL_LEG_M = 0.4
SLOPED_LEG_M = 0.5  # A leg that climbs or descends on its way.
BRAKING_LIMIT = 10
TOUCHDOWN_BAND_M = 0.05
TOUCHDOWN_DOWN = 1
TOUCHDOWN_SIDEWAYS = 0.3
CLOCK_STOPPED = 10

# Proposed report tolerances, pending approval. These are not contract limits.
TAKEOFF_DRIFT_M = HOLD_M = LEVEL_HEIGHT_M = LANDING_M = 0.4
TAKEOFF_HEIGHT_M = 1.0
VERTICAL_BRAKE_M = 1.5  # Loose until braking in a climb or descent has been measured.
BRAKE_HEADING = 6
LAND_RECEIPT_GRACE = 0.5
# PX4's estimate against the simulator's truth, in flight. An error in vertical speed that lasts means that PX4 lets the
# drone sink or climb without noticing. Recordings stay below 1.1 s and 7.3°. On three processors, too few for the
# simulator, PX4 misses samples and was wrong for up to 3.8 s.
VERTICAL_WRONG = 0.4
VERTICAL_WRONG_S = 5.0
HEADING_WRONG = 10
HEARTBEAT = 0.05  # Two topics may arrive in the other order, but not more than one heartbeat apart.
HEARTBEAT_GAP = 1.0
TRUTH_GAP = 0.1

# Still speeding up: in the last 0.4 s before the cancel, PX4's estimated speed grew by more than 0.3 m/s². The two
# halves of that time are compared by their medians, 0.2 s apart, so one odd sample proves nothing.
SPEEDING_UP = 0.06
SPEEDING_UP_RISE = 0.6  # PX4 needs a moment to stop that. Twice what was measured at 3 m/s
LOOK_BACK = 0.4
SAMPLES = 5

GAPS = {'truth': TRUTH_GAP, 'estimate': 0.5, 'status': 2.5, 'landed': 3.5}


# The height of the takeoff, how far to go, and at what height to end. The last four fly to the end, at default speeds.
# 5 m over 12 m at 3 m/s needs 1.25 m/s up or down.
ROUTES = {
    'leg': (3.0, 12.0, 3.0),
    'cancel': (3.0, 12.0, 3.0),
    'climb': (3.0, 12.0, 8.0),
    'descend': (8.0, 12.0, 3.0),
    'up': (3.0, 12.0, 8.0),
    'down': (8.0, 12.0, 3.0),
    'flat': (3.0, 40.0, 8.0),
    'steep': (3.0, 4.0, 11.0),
}
CANCELLED = ('cancel', 'climb', 'descend')


def trial_route(case, long=False):
    """long: twice as far with the same slope, for a cancel that waits until the speed is steady."""
    height, distance, end = ROUTES[case]
    if long and case in CANCELLED:
        low = min(height, end)
        height, distance, end = 2 * height - low, 2 * distance, 2 * end - low
    return height, [distance, 0.0, end]


def body_position(p, q, height):
    # The model's origin is below base_link, by the vehicle's body_height_m. Rotate that before differencing.
    x, y, z, w = q
    up = (2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y))
    return [a + height * b for a, b in zip(p, up, strict=True)]


def window(rows, start, end):
    result = [r for r in rows if start <= r['t'] <= end]
    if not result:
        raise ValueError(f'empty interval {start}..{end}')
    return result


def streams_ready(data, now):
    return (
        all(
            len(data[k]) >= 2
            and 0 < data[k][-1]['t'] - data[k][-2]['t'] <= gap + 1e-9
            and abs(now - data[k][-1]['t']) <= gap
            for k, gap in GAPS.items()
        )
        and data['estimate'][-1]['valid']
    )


def speed_now(estimate):
    """The median of the last few samples, about 0.1 s of them: one odd sample must not decide."""
    return statistics.median(r['speed'] for r in estimate[-SAMPLES:])


def was_speeding_up(estimate, at):
    """Whether the samples prove it. Without enough of them the answer is no."""
    speeds = [r['speed'] for r in estimate if at - LOOK_BACK <= r['t'] <= at]
    half = len(speeds) // 2
    return len(speeds) >= SAMPLES and statistics.median(speeds[-half:]) - statistics.median(speeds[:half]) > SPEEDING_UP


def tilt(row):
    return math.degrees(2 * math.asin(min(1, math.hypot(*row['q'][:2]))))


def true_heading(row):
    x, y, z, w = row['q']
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def latest(rows, t):
    return rows[max(0, bisect.bisect_right(rows, t, key=lambda r: r['t']) - 1)]


def flying(data, row):
    """Whether PX4 reports at that time that it is not on the ground."""
    return not latest(data['landed'], row['t'])['value']


def usable(estimate):
    return estimate['valid'] and math.isfinite(estimate['speed']) and math.isfinite(estimate['vz'])


def check_estimate(data, start, end, check):
    """How far PX4's own idea of height, vertical speed and heading was from the truth. Returns the height error since
    the start, which has no limit: PX4 may correct its height in flight."""
    truth = data['truth']
    rows, longest, since = [], 0.0, None
    for r in window(data['estimate'], start, end):
        if not flying(data, r):
            since = None
            continue
        rows.append(r)
        if abs(r['vz'] - latest(truth, r['t'])['v'][2]) <= VERTICAL_WRONG:
            since = None
        else:
            since = r['t'] if since is None else since
            longest = max(longest, r['t'] - since)
    if not rows:
        raise ValueError('no estimate in flight')
    check('vertical_speed_wrong_s', longest, VERTICAL_WRONG_S)
    turned = max(abs(math.remainder(r['heading'] - true_heading(latest(truth, r['t'])), 360)) for r in rows)
    check('heading_wrong_deg', turned, HEADING_WRONG)
    if not all('p' in r for r in rows):  # An older recording
        return {}

    def height_error(r):
        return r['p'][2] - latest(truth, r['t'])['p'][2]

    before = height_error(latest(data['estimate'], start))
    return {'height_wrong_m': max(abs(height_error(r) - before) for r in rows)}


def from_line(place, start, end):
    """The distance to the line between the two places."""
    way = [b - a for a, b in zip(start, end, strict=True)]
    offset = [b - a for a, b in zip(start, place, strict=True)]
    fraction = sum(a * b for a, b in zip(offset, way, strict=True)) / sum(v * v for v in way)
    u = min(1, max(0, fraction))
    return math.dist(offset, [u * v for v in way])


def hold_error(rows, cancel_height=None):
    first = rows[0]['p']
    if cancel_height is None:
        return max(math.dist(first, r['p']) for r in rows)
    # During vertical braking, returning to the cancellation height is allowed.
    low, high = sorted((first[2], cancel_height))
    return max(max(math.dist(first[:2], r['p'][:2]), low - r['p'][2], r['p'][2] - high) for r in rows)


def first_land(commands, start):
    # MAV_CMD_NAV_LAND can also be sent by the adapter during recovery.
    return min(
        (r for r in commands if r['kind'] == 'command' and r.get('code') == 21 and r['t'] > start),
        key=lambda r: r['t'],
        default=None,
    )


def check_control(data, check, failures):
    start, end = data['takeoff'], data['end']
    commands = [r for r in data['commands'] if r['t'] >= start]
    if not any(
        r['kind'] in ('goto', 'setpoint') and r['t'] <= data.get('cancel', data.get('land', end)) for r in commands
    ):
        raise ValueError('missing movement commands')
    land = first_land(commands, start)
    sent = land['t'] if land else math.inf
    planned = data.get('land', math.inf)
    armed_at = None
    takeover = math.inf
    for r in window(data['status'], start, end):
        if armed_at is None and r['armed']:
            armed_at = r['t']
            # Nobody can leave the ground unarmed: a later arming means that the statuses before it are missing or wrong.
            if not r['offboard'] or r['failsafe'] or armed_at >= data.get('goto', planned):
                raise ValueError('lost control: expected armed Offboard before the first move from the first arm')
        observed = max(r['t'], r['seen'])
        expected = (r['landing'] or not r['armed']) and observed >= sent
        if armed_at is not None and (r['failsafe'] or not r['offboard'] or not r['armed']):
            if observed < planned and 'lost control' not in failures:
                failures.append('lost control')
            if not expected:
                takeover = r['seen']
                break
    if armed_at is None:
        raise ValueError('no armed Offboard status')
    check('commands_after_takeover', sum(max(c['t'], c.get('seen', c['t'])) > takeover for c in data['commands']), 0)
    if not land:
        failures.append('missing Land')
    else:
        # Cross-topic callback order says nothing about sends on the same tick.
        deadline = land.get('seen', math.inf) + LAND_RECEIPT_GRACE
        # Land and all other commands share one topic, so there the order is known and nothing may follow.
        at = next(i for i, c in enumerate(data['commands']) if c is land)
        late = sum(
            c['t'] > sent + (HEARTBEAT if c.get('on_arrival') and c['kind'] != 'command' else 0)
            or (c['t'] == sent and i > at and c['kind'] == 'command')
            or c.get('seen', 0) > deadline
            for i, c in enumerate(data['commands'])
            if c is not land
        )
        check('commands_after_land', late, 0)
    until = min(sent, takeover, end)
    beats = sorted(c['t'] for c in commands if c['kind'] == 'heartbeat' and c['t'] <= until)
    if not beats:
        raise ValueError('missing heartbeats')
    span = [min(armed_at, beats[0]), *beats, until]
    check('heartbeat_gap_s', max(b - a for a, b in itertools.pairwise(span)), HEARTBEAT_GAP)
    return sent


def check_localization(data, start, end):
    """For a sim_truth vehicle, verify PX4 reported vision aiding, no GPS and no global position throughout."""
    sources = data.get('position_sources')
    is_sim_truth = 'sim_truth' in sources if sources is not None else data.get('localization') == 'vision'
    if not is_sim_truth:
        return []
    return check_vision_flight(data['estimator'], data['estimate'], data['failsafe_flags'], start, end)


def check_streams(data, start, end, estimate_start, check=None):
    for name, gap in GAPS.items():
        rows = data[name]
        # PX4 can resend an unchanged status, and publish two positions in one step of the simulator, never more.
        # Receipt time never refreshes a stamp: one that stands still is a gap.
        stamps = [r['t'] for r in rows if start < r['t'] <= end]
        if rows and rows[0]['t'] <= start:
            stamps.insert(0, start)
        if not stamps or stamps[0] > start or any(b < a for a, b in itertools.pairwise(stamps)):
            raise ValueError(f'missing or interrupted {name}')
        if name != 'status' and any(a == c for a, c in zip(stamps, stamps[2:], strict=False)):
            raise ValueError(f'repeated {name}')
        longest = max(b - a for a, b in itertools.pairwise([*stamps, end]))
        if check:
            check(name + ' gap_s', round(longest, 9), gap)
        if longest > gap + 1e-9:
            raise ValueError(f'missing or interrupted {name}')
    truth = data['truth']
    estimate = data['estimate']
    if not all(map(usable, window(estimate, estimate_start, data.get('land', end)))):
        raise ValueError('invalid estimate')
    for r in window(truth, start, end):
        if (
            len(r['p']) != 3
            or len(r['v']) != 3
            or len(r['q']) != 4
            or not math.isclose(math.hypot(*r['q']), 1, abs_tol=1e-4)
        ):
            raise ValueError('invalid pose')


def check_landing(data, truth, sent, cut, resting_z, check):
    touch = next((i for i, r in enumerate(truth) if r['t'] > cut and r['p'][2] <= resting_z + TOUCHDOWN_BAND_M), None)
    if touch is None:
        raise ValueError('missing touchdown')
    if math.isfinite(sent):
        requested = min(data.get('land', sent), sent)
        at_land = next(r['p'] for r in reversed(truth) if r['t'] <= requested)
        waiting = max((math.dist(at_land, r['p']) for r in truth if requested < r['t'] <= sent), default=0)
        grounded = max(math.dist(at_land[:2], r['p'][:2]) for r in truth[touch:])
        check('landing_error_m', max(waiting, grounded), LANDING_M)
    check('final_tilt_deg', tilt(truth[-1]), math.nextafter(90, 0))
    impact = truth[touch]['v']
    check('touchdown_down_m_s', -impact[2], TOUCHDOWN_DOWN)
    check('touchdown_side_m_s', math.hypot(*impact[:2]), TOUCHDOWN_SIDEWAYS)


def check_takeoff(truth, start, go, origin, check):
    check('takeoff_drift_m', max(math.dist(origin[:2], r['p'][:2]) for r in window(truth, start, go)), TAKEOFF_DRIFT_M)


def motion(leg):
    return {'speed_m_s': max(math.hypot(*r['v'][:2]) for r in leg), 'tilt_deg': max(map(tilt, leg))}


def check_motion(metrics, check):
    check('speed_m_s', metrics['speed_m_s'], TEST_LEG_PEAK)
    check('tilt_deg', metrics['tilt_deg'], TEST_LEG_TILT)


def check_route(leg, estimate, go, cut, departure, target, sloped, cancel, check):
    name, limit = ('sloped_leg_m', SLOPED_LEG_M) if sloped else ('level_leg_m', LEVEL_LEG_M)
    check(name, max(from_line(r['p'], departure, target) for r in leg), limit)
    vertical = max(abs(v) for v in (*(r['v'][2] for r in leg), *(r['vz'] for r in window(estimate, go, cut))))
    check('vertical_m_s', vertical, (CANCEL_VERTICAL if cancel and sloped else DEFAULT_VERTICAL) * FASTER)


def check_arrival(leg, estimate, go, cut, target, heading, check):
    if cut - go < SETTLE:
        raise ValueError('short leg')
    settled = window(leg, cut - SETTLE, cut)
    check('arrival_m', max(math.dist(r['p'], target) for r in settled), ARRIVAL)
    # Slow at the moment it says so. PX4's own estimate was below the limit for the whole second.
    check('settle_m_s', math.hypot(*settled[-1]['v']), math.nextafter(SLOW, 0))
    thought = max(math.hypot(r['speed'], r['vz']) for r in window(estimate, cut - SETTLE, cut))
    check('settle_estimate_m_s', thought, math.nextafter(SLOW, 0))
    check(
        'heading_deg',
        max(abs(math.remainder(r['heading'] - heading, 360)) for r in window(estimate, cut - SETTLE, cut)),
        REQUESTED_HEADING,
    )


def check_flight_end(data, cut, z, check, failures):
    start, go, end, truth = data['takeoff'], data['goto'], data['end'], data['truth']
    sent = check_control(data, check, failures)
    failures.extend(check_localization(data, start, end))
    if (
        data['status'][-1]['armed']
        or not data['landed'][-1]['value']
        or not any(not r['value'] for r in window(data['landed'], go, end))
    ):
        raise ValueError('missing flight or landing evidence')
    check_landing(data, truth, sent, cut, z, check)


def judge(data):
    failures = []
    metrics = {}

    def check(name, value, limit):
        metrics[name] = value
        if not value <= limit:
            failures.append(name)

    start, go, end = data['takeoff'], data['goto'], data['end']
    case = data['case']
    if case not in ROUTES:
        raise ValueError('invalid trial')
    cancel = case in CANCELLED
    cut = data['cancel'] if cancel else data['land']
    if not start < go < cut < end:
        raise ValueError('invalid trial')
    check_streams(data, start, end, go)
    metrics.update(check_estimate(data, start, end, check))
    truth = data['truth']
    estimate = data['estimate']
    origin = next(r['p'] for r in reversed(truth) if r['t'] <= start)
    check_takeoff(truth, start, go, origin, check)
    leg = window(truth, go, cut)
    x, y, z = origin
    dx, dy, dz = data['target']
    routes = [trial_route(case, long) for long in (False, True)]
    if (data['height'], [dx, dy, dz]) not in routes or data['heading_deg'] != 0:
        raise ValueError("not this trial's route")

    departure = next(r['p'] for r in reversed(truth) if r['t'] <= go)
    check('takeoff_height_m', abs(departure[2] - z - data['height']), TAKEOFF_HEIGHT_M)
    target = (x + dx, y + dy, z + dz)
    if departure == list(target):
        raise ValueError('empty route')

    metrics.update(motion(leg))
    height, _, end_height = ROUTES[case]
    sloped = height != end_height
    check_route(leg, estimate, go, cut, departure, target, sloped, cancel, check)
    if not cancel:
        check_motion(metrics, check)
        check_arrival(leg, estimate, go, cut, target, data['heading_deg'], check)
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
            hold = window(truth, slow, data.get('land', end))
            check('hold_m', hold_error(hold, before['p'][2] if sloped else None), HOLD_M)
        check('stop_m', max(math.dist(before['p'][:2], r['p'][:2]) for r in brake), STOP_DISTANCE)
        check(
            'height_excursion_m',
            max(abs(r['p'][2] - before['p'][2]) for r in brake),
            LEVEL_HEIGHT_M if case == 'cancel' else VERTICAL_BRAKE_M,
        )
        at_cancel = window(estimate, go, cut)[-1]
        check(
            'brake_heading_deg',
            max(
                abs(math.remainder(r['heading'] - at_cancel['heading'], 360)) for r in window(estimate, cut, brake_end)
            ),
            BRAKE_HEADING,
        )
        speed = speed_now(window(estimate, go, cut))
        metrics['cancel_m_s'] = speed
        if speed < CANCEL_SPEED:
            failures.append('cancel at speed')
        rise = max(r['speed'] for r in window(estimate, cut, brake_end)) - speed
        if was_speeding_up(estimate, cut):
            check('speeding_up_rise_m_s', rise, SPEEDING_UP_RISE)
        else:
            check('rise_m_s', rise, SPEED_RISE)
        if (
            'land' not in data
            or any(r['value'] for r in window(data['landed'], cut, brake_end))
            or any(
                (r['landing'] or not r['armed']) and max(r['t'], r['seen']) < data['land']
                for r in window(data['status'], cut, brake_end)
            )
        ):
            failures.append('stay airborne')

    check_flight_end(data, cut, z, check, failures)
    return metrics, failures


def report(data):
    try:
        json.dumps(data, allow_nan=False)
        metrics, failures = judge(data)
    except KeyError as exc:
        print('FAIL recording: missing', exc.args[0])
        return 1
    except (ValueError, TypeError, IndexError, StopIteration, OverflowError, AttributeError) as exc:
        print('FAIL recording:', exc)
        return 1
    print(' '.join(f'{k}={v:.3f}' for k, v in metrics.items()))
    if 'rise_m_s' in metrics:
        print('cancelled at steady speed')
    if 'speeding_up_rise_m_s' in metrics:
        print(f'cancelled while still speeding up: the speed may rise by {SPEEDING_UP_RISE} m/s')
    print('FAIL' if failures else 'PASS', *failures)
    return int(bool(failures))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('recording', type=Path)
    try:
        raise SystemExit(report(json.loads(parser.parse_args().recording.read_text())))
    except (OSError, ValueError) as exc:
        raise SystemExit(f'FAIL recording: {exc}') from exc
