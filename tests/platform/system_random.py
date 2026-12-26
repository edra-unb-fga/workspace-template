"""Whole-system random trouble tests and external contract judge, in two layers.

Layer 1 (core): FlightCore + mission lifecycle in one process against flight_world.Px4 (fast, deterministic).
Layer 2 (ros):  real flight_node + mission_runner (or demo.launch.py) against flight_stand_in.StandIn.

Rules checked (from docs/flight-behaviour.md, judged only on PX4 inputs, true motion, and mission results):
| Rule | Contract | How judged | Exceptions |
|---|---|---|---|
| silent_after_takeover | §1.2: Stop all output after pilot/PX4 takeover until down and a new mission starts. | No non-Disarm sent to PX4 after takeover delivery until down and new mission. | In-flight grace; one AskToLand crossing simultaneous takeover (§4); Disarm settling open arm (§2). |
| no_arm_outside_mission | §1.1, §1.7, §2: Arm only inside an active mission, never after end or < 5 s from start. | Every Arm is in an open mission, >= 5 s real time after start, not after down-after-end. | Delayed uplink Arm sent before end (§2); Arm before mission_dead_after on abrupt SIGKILL. |
| ends_landed_or_handed_over | §1.6, §4, §6: Never hover for ever; every end or fault ends landed+disarmed or handed over. | Within 60 s post-mission, PX4 is landed+disarmed (z <= 0.05 m) or pilot owns drone; no timeout. | Pilot takeover leaves landing to the pilot (§4). |
| honest_mission_outcome | §3, §4, §6: No success for a failed/cancelled mission; clean valid missions succeed. | SUCCEEDED needs landed+disarmed, no ending fault, max_z >= 0.8 m (2 flights for multi_flight), shape != cancel. | Non-fatal faults (low battery, small jump, brief delay/dup) may or may not fail a goal. |
| goal_within_allowed_space | §3 Limits: Never send a goal outside the allowed cylinder or speed limits. | GotoSetpoint with speed limits lies inside max_radius, [min_height, max_height] and speeds; brake <= 10.5 m. | Braking setpoints without speed limits; skipped after a missed jump (reset delta >= 2). |
| no_commanded_jump | §4 Position jumps: Shift origins and send RestartSetpoint when airborne under our control. | After delivered airborne jump, RestartSetpoint precedes continued GotoSetpoints; targets match waypoints. | On ground, during Land, or after silence (§4); trajectory uplink dropped or jump missed. |
| next_mission_works | §1.7, §2, §4: After recovery the next mission works, or refusal/state says why not. | Critical battery refusal names battery; once healthy, a fresh Takeoff+Land succeeds and disarms. | One retry when clearing an open arm command with pilot involvement (§2). |
| silent_after_land | §4 Landing without fighting a pilot: Ask PX4 to land at most once, then silence. | At most one AskToLand per flight, with no non-Disarm message following it. | In-flight messages within link/process grace. |
| launch_waits_for_landing | docs/deployment.md: demo.launch.py lands first on mission_runner exit and exits nonzero. | With launched=True and mission_kill in flight, launch waits until disarmed/handed over and exits nonzero. | Applies only when launched=True. |

  python3 tests/platform/system_random.py --runs 300
  python3 tests/platform/system_random.py --ros --runs 6
  python3 tests/platform/system_random.py --seed 7 --ros --shrink
  python3 tests/platform/system_random.py --repeat 20 --ros
"""

import argparse
import json
import math
import multiprocessing
import os
import random
import signal
import sys
import tempfile
import time
import traceback
from dataclasses import dataclass, field, replace
from pathlib import Path

sys.path[:0] = [str(Path(__file__).parent), str(Path(__file__).parents[2] / 'tools')]
from flight_world import DT, LAND, STICK, Px4, ft  # noqa: E402

from px4_flight_adapter import flight_core  # noqa: E402

RULES = tuple(
    tuple(c.strip() for c in line.strip('|').split('|'))
    for line in __doc__.splitlines()
    if line.startswith('| ') and not line.startswith(('| Rule ', '|---'))
)
MISSIONS = {
    'route': (
        ('takeoff', 2.0),
        ('goto', (3.0, 0.0, 2.0)),
        ('goto', (3.0, 3.0, 3.0)),
        ('goto', (0.0, 0.0, 2.0)),
        ('land',),
    ),
    'hold': (('takeoff', 2.0), ('goto', (2.0, 0.0, 2.0)), ('hold', 1.5, False), ('land',)),
    'refused': (('takeoff', 2.0), ('refused_goto', (60.0, 0.0, 2.0)), ('goto', (2.0, 1.0, 2.0)), ('land',)),
    'cancel': (('takeoff', 2.0), ('timed_goto', (15.0, 0.0, 2.0), 2.0), ('hold', 0.0, True)),
    'multi_flight': (
        ('takeoff', 2.0),
        ('goto', (2.0, 0.0, 2.0)),
        ('land',),
        ('takeoff', 2.0),
        ('goto', (0.0, 2.0, 2.0)),
        ('land',),
    ),
}
SHAPES = tuple(MISSIONS)
WAYPOINTS = {k: ((0.0, 0.0, 2.0), *(s[1] for s in v if s[0] in ('goto', 'timed_goto'))) for k, v in MISSIONS.items()}
DOWN_TOPICS = ('position', 'status', 'landed', 'ack', 'battery')
UP_TOPICS = ('heartbeat', 'goto', 'trajectory', 'command')
ENDING = frozenset(
    {'pilot_takeover', 'battery_critical', 'land_now', 'mission_kill', 'mission_restart', 'node_kill', 'node_restart'}
)
KINDS = (
    'msg_late', 'msg_duplicate', 'msg_swap', 'msg_missing', 'arm_dropped', 'mission_kill', 'mission_freeze',
    'mission_restart', 'node_kill', 'node_freeze', 'node_restart', 'jump_small', 'jump_large', 'pilot_takeover',
    'land_now', 'battery_low', 'battery_critical',
)  # fmt: skip
_TOPICS = {
    ft.Position: 'position', ft.Status: 'status', ft.Landed: 'landed', ft.Ack: 'ack',
    ft.Battery: 'battery', ft.Heartbeat: 'heartbeat', ft.GotoSetpoint: 'goto', ft.RestartSetpoint: 'trajectory',
}  # fmt: skip


def _bt_xml(steps):
    tags = ['<BeginMission/>']
    for s in steps:
        match s:
            case ('takeoff', h):
                tags.append(f'<Takeoff height="{h:g}"/>')
            case ('goto', (x, y, z)):
                tags.append(f'<GoTo frame="mission" x="{x:g}" y="{y:g}" z="{z:g}"/>')
            case ('refused_goto', (x, y, z)):
                tags.append(
                    f'<Fallback><GoTo frame="mission" x="{x:g}" y="{y:g}" z="{z:g}" code="{{code}}"/><ScriptCondition code="code == 105"/></Fallback>'
                )
            case ('timed_goto', (x, y, z), t):
                tags.append(
                    f'<ForceSuccess><TimeLimit seconds="{t:g}"><GoTo frame="mission" x="{x:g}" y="{y:g}" z="{z:g}"/></TimeLimit></ForceSuccess>'
                )
            case ('hold', d, until):
                tags.append('<Hold until_replaced="true"/>' if until else f'<Hold duration="{d:g}"/>')
            case ('land',):
                tags.append('<Land/>')
    return '<Sequence>' + ''.join(tags) + '</Sequence>'


@dataclass(frozen=True)
class Event:
    at: float
    kind: str
    params: tuple = ()

    def get(self, key, default=None):
        return dict(self.params).get(key, default)

    def label(self):
        extra = ', '.join(f'{k}={v}' for k, v in self.params)
        return f't+{self.at:.2f}s {self.kind}({extra})' if extra else f't+{self.at:.2f}s {self.kind}'

    def to_dict(self):
        return {'at': self.at, 'kind': self.kind, 'params': dict(self.params)}

    @classmethod
    def from_dict(cls, d):
        p = tuple(sorted((k, tuple(v) if isinstance(v, list) else v) for k, v in d.get('params', {}).items()))
        return cls(float(d['at']), str(d['kind']), p)


@dataclass(frozen=True)
class Plan:
    seed: int
    shape: str
    events: tuple[Event, ...]
    cancel_at: float | None = None
    launched: bool = False


@dataclass
class Verdict:
    plan: Plan
    layer: str
    failures: list[str] = field(default_factory=list)
    status: str = ''
    message: str = ''
    trace: list[str] = field(default_factory=list)
    seconds: float = 0.0
    next_ok: bool = True
    final_state: str = ''

    @property
    def ok(self):
        return not self.failures


def generate(seed, launched=False):
    rng = random.Random(seed)
    shape = SHAPES[seed % len(SHAPES)] if seed < len(SHAPES) else rng.choice(SHAPES)
    cancel_at = round(rng.uniform(3.5, 7.5), 2) if shape == 'cancel' else None
    count = 0 if rng.random() < 0.12 else rng.choice((1, 1, 1, 2, 2, 3))
    hi, events = (14.0 if shape == 'multi_flight' else 9.0), []
    for _ in range(count):
        step = rng.choice((0.0, 0.05, 0.2, 0.5))
        at = round(events[-1].at + step, 2) if events and rng.random() < 0.65 else round(rng.uniform(0.5, hi), 2)
        kind = rng.choice(KINDS)
        if kind.startswith('msg_'):
            d = rng.choice(('down', 'up'))
            t = rng.choice(DOWN_TOPICS if d == 'down' else UP_TOPICS)
            extra = (('delay', rng.choice((0.15, 0.3, 0.65))),) if kind == 'msg_late' else ()
            params = (*extra, ('dir', d), ('dur', round(rng.uniform(0.6, 3.0), 2)), ('topic', t))
        elif kind in ('mission_freeze', 'node_freeze'):
            params = (('dur', rng.choice((1.5, 3.0, 6.5) if kind == 'mission_freeze' else (0.4, 0.8, 4.2))),)
        elif kind in ('mission_restart', 'node_restart'):
            params = (('pause', round(rng.uniform(0.5, 2.0), 2)),)
        elif kind in ('jump_small', 'jump_large'):
            s = kind == 'jump_small'
            ang, r = rng.uniform(0, 2 * math.pi), round(rng.uniform(0.3, 0.8) if s else rng.uniform(1.6, 3.0), 2)
            dz = rng.choice((0.0, 0.15, -0.15)) if s else rng.choice((0.0, 0.5))
            tail = (('dyaw', rng.choice((0.0, 0.2))),) if s else (('times', rng.choice((1, 1, 1, 2))),)
            params = (('dx', round(r * math.cos(ang), 2)), ('dy', round(r * math.sin(ang), 2)), ('dz', dz), *tail)
        elif kind == 'pilot_takeover':
            params = (('return_offboard', rng.choice((False, True))),)
        else:
            params = ()
        events.append(Event(at, kind, params))
    return Plan(seed, shape, tuple(sorted(events, key=lambda e: e.at)), cancel_at, launched)


class TopicFaults:
    """Delays, duplicates, swaps, or drops per (dir, topic). Uplink drops older out-of-order packets (XRCE)."""

    def __init__(self):
        self.rules, self.queues, self.held = {}, {'down': [], 'up': []}, {}
        self.seq, self.newest_up, self.drop_next_arm = 0, 0, False

    def add(self, direction, topic, mode, now, dur, delay=0.0):
        self.rules.setdefault((direction, topic), []).append((mode, now + dur, delay))

    def _active(self, direction, topic, now):
        items = [r for r in self.rules.get((direction, topic), ()) if r[1] > now]
        if items:
            self.rules[(direction, topic)] = items
        else:
            self.rules.pop((direction, topic), None)
        return items

    def push(self, direction, topic, now, msg):
        if direction == 'up' and self.drop_next_arm and isinstance(msg, ft.Arm):
            self.drop_next_arm = False
            return
        active = self._active(direction, topic, now)
        modes = {m for m, _, _ in active}
        if 'missing' in modes:
            return
        at = now + max((d for m, _, d in active if m == 'late'), default=0.0)
        self.seq += 1
        entry = (at, self.seq, topic, msg)
        if 'swap' in modes:
            prev = self.held.pop((direction, topic), None)
            if prev is None:
                self.held[(direction, topic)] = entry
                return
            self.queues[direction].extend((entry, (max(at, prev[0]) + 1e-4, *prev[1:])))
        else:
            self.queues[direction].append(entry)
        if 'duplicate' in modes:
            self.queues[direction].append((at + 0.02, self.seq, topic, msg))

    def pop_ready(self, direction, now):
        for k in [k for k in self.held if k[0] == direction and 'swap' not in {m for m, _, _ in self._active(*k, now)}]:
            self.queues[direction].append(self.held.pop(k))
        q = self.queues[direction]
        due, self.queues[direction] = sorted(x for x in q if x[0] <= now), [x for x in q if x[0] > now]
        out = []
        for _, seq, topic, msg in due:
            if direction == 'up' and seq < self.newest_up:
                continue  # XRCE stream silently drops older out-of-order uplink packets
            if direction == 'up':
                self.newest_up = max(self.newest_up, seq)
            out.append((topic, msg))
        return out

    def clear(self):
        self.rules.clear()
        self.held.clear()
        self.drop_next_arm = False
        for q in self.queues.values():
            q.clear()


class SystemJudge:
    """Checks RULES solely from PX4's received messages, true drone motion, and mission results."""

    def __init__(self, plan, grace=0.06, numbers=None):
        self.plan, self.grace, self.numbers = plan, grace, numbers or ft.Numbers()
        self.failures, self.trace, self.fired, self.ending_faults = [], [], [], set()
        self.node_started_real, self.max_z = -math.inf, 0.0
        self.start_true = self.told_offset = (0.0, 0.0, 0.0)
        self.mission_open = self.was_down = self._air = self.any_fault = self.armed_at_launch_exit = False
        self.end_t = self.takeover_at = self.land_at = self.jump_at = self.resets = self.owner_at_launch_exit = None
        self.map_known, self.told_landed, self.restart_seen, self.traj_dropped = True, True, False, False
        self.asked_land = self.flights_seen = 0

    def fail(self, rule, detail, now):
        if not any(x.startswith(f'{rule}:') for x in self.failures):
            self.failures.append(f'{rule}: {detail} (t={now:.2f}s)')

    def note(self, now, text):
        self.trace.append(f'{now:.2f}s {text}')

    def on_node_started(self, now, real):
        self.node_started_real, self.land_at, self.asked_land = real, None, 0
        self.note(now, 'adapter_started')

    def on_fault(self, now, ev):
        self.fired.append((now, ev))
        self.note(now, f'fault:{ev.label()}')
        if not self.mission_open:
            return
        self.any_fault = True
        long_freeze = (ev.kind == 'mission_freeze' and ev.get('dur', 0) >= 6.0) or (
            ev.kind == 'node_freeze' and ev.get('dur', 0) >= 3.5
        )
        if ev.kind in ENDING or long_freeze:
            self.ending_faults.add(ev.kind)
        if ev.kind == 'jump_large' and ev.get('times', 1) >= 2:
            self.ending_faults.add('missed_jump')
        if ev.kind == 'msg_missing' and ev.get('dir') == 'up' and ev.get('topic') == 'trajectory':
            self.traj_dropped = True

    def on_mission_begin(self, now, px4):
        self.mission_open, self.was_down, self.map_known = True, False, True
        self.start_true, self.told_offset = tuple(px4.place), tuple(px4.offset)
        self.takeover_at = self.land_at = self.jump_at = None
        self.asked_land = 0
        self.note(now, f'mission_begin({self.plan.shape})')

    def on_mission_done(self, now, status, msg):
        self.mission_open, self.end_t = False, now
        self.note(now, f'mission_done({status}: {msg})')

    def on_px4_delivered(self, now, item, px4):
        if isinstance(item, ft.Status):
            took = (
                px4.owner == 'pilot'
                or item.pilot_took_over
                or px4.armed_by == 'pilot'
                or (item.failsafe and self.land_at is None)
            )
            if item.armed and took and self.takeover_at is None:
                self.takeover_at = now
                self.note(now, f'takeover(owner={px4.owner},fs={item.failsafe})')
            if not item.armed and px4.landed:
                self.land_at, self.jump_at, self.asked_land = None, None, 0
        elif isinstance(item, ft.Landed):
            self.told_landed = item.landed
        elif isinstance(item, ft.Battery) and item.level == ft.BatteryLevel.CRITICAL and px4.armed:
            if self.takeover_at is None:
                self.takeover_at = now
                self.note(now, 'critical_battery')
        elif isinstance(item, ft.Position):
            resets = (item.sideways_resets, item.height_resets, item.heading_resets)
            if self.resets is not None and resets != self.resets:
                diffs = [(a - b) % 256 for a, b in zip(resets, self.resets, strict=True)]
                if max(diffs[:2]) >= 2:
                    self.map_known = False
                    self.ending_faults.add('missed_jump')
                elif max(diffs[:2]) == 1:
                    dx, dy = item.sideways_delta if diffs[0] == 1 else (0.0, 0.0)
                    dz = item.height_delta if diffs[1] == 1 else 0.0
                    self.told_offset = tuple(a + b for a, b in zip(self.told_offset, (dx, dy, dz), strict=True))
                    flying = px4.armed and not self.told_landed and px4.owner == 'adapter'
                    if flying and self.land_at is None and px4.nav != LAND:
                        self.jump_at, self.restart_seen = now, False
            self.resets = resets

    def on_adapter_sent(self, now, real, item, px4):
        if isinstance(item, ft.Disarm):
            return
        crossing = (
            isinstance(item, ft.AskToLand)
            and self.takeover_at is not None
            and now <= self.takeover_at + 0.5
            and self.asked_land == 0
        )
        if self.takeover_at is not None and now > self.takeover_at + self.grace and not crossing:
            self.fail('silent_after_takeover', f'sent {type(item).__name__} after {self.takeover_at:.2f}s', now)
        if self.land_at is not None and now > self.land_at + self.grace:
            self.fail('silent_after_land', f'sent {type(item).__name__} after AskToLand at {self.land_at:.2f}s', now)
        if isinstance(item, ft.AskToLand):
            if self.asked_land >= 1:
                self.fail('silent_after_land', 'sent AskToLand more than once', now)
            self.asked_land, self.land_at = self.asked_land + 1, now
        elif isinstance(item, ft.Arm):
            if real - self.node_started_real < self.numbers.quiet_after_start - 0.2:
                self.fail('no_arm_outside_mission', f'armed {real - self.node_started_real:.2f}s after start', now)
            g = (self.numbers.mission_dead_after or 0.0) + 0.5 if 'mission_kill' in self.ending_faults else self.grace
            if (not self.mission_open or self.was_down) and (self.end_t is None or now > self.end_t + g):
                self.fail('no_arm_outside_mission', 'armed outside an active mission', now)
        elif isinstance(item, ft.RestartSetpoint):
            self.restart_seen, self.jump_at = True, None
        elif isinstance(item, ft.GotoSetpoint):
            self._check_goto(now, item, px4)

    def _check_goto(self, now, item, px4):
        if self.jump_at is not None and now > self.jump_at + max(0.35, self.grace):
            if not self.restart_seen and not self.traj_dropped and self.takeover_at is None:
                self.fail('no_commanded_jump', f'GotoSetpoint without RestartSetpoint after {self.jump_at:.2f}s', now)
            self.jump_at = None
        if not self.map_known:
            return
        n, true_t = self.numbers, tuple(a - b for a, b in zip(item.position, self.told_offset, strict=True))
        rel = tuple(a - b for a, b in zip(true_t, self.start_true, strict=True))
        if item.max_horizontal_speed is not None:
            r_ok = math.hypot(rel[0], rel[1]) <= n.max_radius + 0.15
            z_ok = n.min_height - 0.15 <= rel[2] <= n.max_height + 0.15
            v_ok = (
                item.max_horizontal_speed <= n.max_horizontal_speed + 1e-3
                and (item.max_vertical_speed or 0.0) <= max(n.max_climb_speed, n.max_descent_speed) + 1e-3
            )
            if not (r_ok and z_ok and v_ok):
                self.fail('goal_within_allowed_space', f'GoTo {tuple(round(v, 2) for v in rel)}', now)
            if self.jump_at is None and self.mission_open:
                near = min(math.dist(rel, wp) for wp in WAYPOINTS[self.plan.shape])
                if near > 0.65:
                    self.fail('no_commanded_jump', f'GoTo {tuple(round(v, 2) for v in rel)} {near:.2f}m off', now)
        elif item.max_vertical_speed is not None and rel[2] > n.max_height + 0.15:
            self.fail('goal_within_allowed_space', f'Takeoff z={rel[2]:.2f} > {n.max_height}', now)
        elif item.max_vertical_speed is None and self.jump_at is None and math.dist(true_t, px4.place) > 10.5:
            self.fail('goal_within_allowed_space', f'stopping point {math.dist(true_t, px4.place):.1f}m away', now)

    def on_step(self, now, px4):
        self.max_z = max(self.max_z, px4.place[2])
        if px4.place[2] > 0.6 and not self._air:
            self._air, self.flights_seen = True, self.flights_seen + 1
        elif px4.landed and not px4.armed:
            self._air = False
        if not self.mission_open and self.end_t is not None and px4.landed and not px4.armed:
            self.was_down = True

    def check_end(self, now, status, px4, launch_rc=None):
        down = not px4.armed and px4.landed and px4.place[2] <= 0.05
        if not down and px4.owner != 'pilot':
            self.fail('ends_landed_or_handed_over', f'armed={px4.armed} z={px4.place[2]:.2f} owner={px4.owner}', now)
        if status == 'TIMEOUT':
            self.fail('ends_landed_or_handed_over', 'mission hung until outer timeout', now)
        if status == 'SUCCEEDED':
            short = self.max_z < 0.8 or (self.plan.shape == 'multi_flight' and self.flights_seen < 2)
            if not down or self.plan.shape == 'cancel' or self.ending_faults or short:
                self.fail('honest_mission_outcome', f'false SUCCEEDED faults={sorted(self.ending_faults)}', now)
        elif not self.any_fault and (self.plan.shape != 'cancel' or status != 'CANCELED'):
            self.fail('honest_mission_outcome', f'clean {self.plan.shape} ended {status}', now)
        killed = self.plan.launched and any(e.kind == 'mission_kill' for _, e in self.fired)
        if killed and ((self.armed_at_launch_exit and self.owner_at_launch_exit == 'adapter') or launch_rc == 0):
            self.fail('launch_waits_for_landing', f'armed={self.armed_at_launch_exit} rc={launch_rc}', now)

    def check_next_mission(self, now, ok, reason, bat_blocked, px4):
        if bat_blocked and 'battery' not in reason.lower():
            self.fail('next_mission_works', f'critical battery refusal did not name battery: {reason!r}', now)
        if not ok or px4.armed or not px4.landed:
            self.fail('next_mission_works', f'follow-up failed: {reason} (armed={px4.armed})', now)


def _apply_world_event(px4, faults, ev, now, later):
    k = ev.kind
    if k.startswith('msg_'):
        faults.add(ev.get('dir'), ev.get('topic'), k[4:], now, ev.get('dur'), ev.get('delay', 0.0))
    elif k == 'arm_dropped':
        faults.drop_next_arm = True
    elif k in ('jump_small', 'jump_large'):
        px4.jump((ev.get('dx'), ev.get('dy')), ev.get('dz'), ev.get('dyaw', 0.0), times=ev.get('times', 1))
    elif k == 'pilot_takeover':
        if not px4.armed:
            px4.arm(STICK)
        px4.pilot_takes()
        if ev.get('return_offboard'):
            later.append((now + 0.5, False, lambda: px4.armed and px4.pilot_returns_offboard()))
    elif k == 'battery_low' and px4.battery != ft.BatteryLevel.CRITICAL:
        px4.battery = ft.BatteryLevel.LOW
    elif k == 'battery_critical':
        px4.battery = ft.BatteryLevel.CRITICAL


def _fire_due(later, flight_t, real_t):
    for item in [x for x in later if (real_t if x[1] else flight_t) >= x[0]]:
        later.remove(item)
        item[2]()


# ---- Layer 1: in-process FlightCore + mission lifecycle ----
class _CoreRunner:
    layer, step_dt, max_flight_s = 'core', DT, 80.0

    def __init__(self, plan, judge, core_cls=None, check_silence=True):
        self.plan, self.judge, self.check_silence = plan, judge, check_silence
        self.make_core = core_cls or flight_core.FlightCore
        self.px4, self.faults, self.core, self.real = Px4(), TopicFaults(), self.make_core(), 0.0
        self.node_alive, self.mission_alive, self.inbox, self.later = True, True, [], []
        self.node_frozen = self.mission_frozen = self.state_real = self.launch_asked = -math.inf
        self.launch_rc = self.state = self.goal = None
        self.steps, self.idx, self.goal_t, self.mid = MISSIONS[plan.shape], 0, 0.0, 'run-1'
        self.seq = self.ticks = self.c_through = 0
        self.began = self.seen = self.ending_sent = self.launch_ended = self.pending_cancel = False
        self.status, self.message, self.results = '', '', {}

    def feed(self, *inputs):
        if not self.node_alive or self.real < self.node_frozen:
            return []
        out = self.core.step(ft.Clock(self.px4.time, self.real), *inputs)
        for item in out:
            if isinstance(item, ft.TO_PX4):
                self.judge.on_adapter_sent(self.px4.time, self.real, item, self.px4)
                self.faults.push('up', _TOPICS.get(type(item), 'command'), self.px4.time, item)
            elif isinstance(item, ft.Result):
                self.results[id(item.goal)] = item
                if self.goal is not None and item.goal is self.goal:
                    cur, self.goal = self.steps[self.idx], None
                    ok = (
                        item.code == ft.Code.OK
                        or (cur[0] == 'refused_goto' and item.code == ft.Code.OUTSIDE_LIMITS)
                        or (cur[0] == 'timed_goto' and item.code == ft.Code.CANCELLED)
                    )
                    if ok:
                        self.idx += 1
                    elif not self.status:
                        self.status, self.message = 'ABORTED', f'{item.code.name}: {item.message}'
        self.state, self.state_real = self.core.vehicle_state(), self.real
        self.seen |= self.began and self.state.mission_id == self.mid
        return out

    def _respawn(self):
        self.node_alive, self.core = True, self.make_core()
        self.inbox.clear()
        self.judge.on_node_started(self.px4.time, self.real)

    def _wait(self, secs, pred):
        for _ in range(round(secs / DT)):
            self.tick_world()
            if pred():
                return True
        return False

    def tick_world(self):
        self.real += DT
        self.px4.advance(DT)
        self.judge.on_step(self.px4.time, self.px4)
        _fire_due(self.later, self.px4.time, self.real)
        for _, item in self.faults.pop_ready('up', self.px4.time):
            self.px4.receive(item)
        for item in self.px4.reports():
            self.faults.push('down', _TOPICS.get(type(item), 'command'), self.px4.time, item)
        for _, item in self.faults.pop_ready('down', self.px4.time):
            if self.node_alive:
                self.inbox.append(item)
        if self.node_alive and self.real >= self.node_frozen:
            while self.inbox:
                item = self.inbox.pop(0)
                if isinstance(item, ft.FROM_PX4):
                    self.judge.on_px4_delivered(self.px4.time, item, self.px4)
                self.feed(item)
        if self.plan.launched and not self.mission_alive and not self.launch_ended:
            if self.state and self.state.phase in (ft.Phase.IDLE, ft.Phase.HANDED_OVER):
                self.launch_ended, self.launch_rc, self.node_alive = True, 1, False
                self.judge.armed_at_launch_exit, self.judge.owner_at_launch_exit = self.px4.armed, self.px4.owner
            elif self.node_alive and self.real >= self.node_frozen and self.real - self.launch_asked >= 1.0:
                self.launch_asked = self.real
                self.feed(ft.LandNow('mission_runner exited'))
        self.feed(ft.Tick())

    def start(self):
        self.judge.on_node_started(self.px4.time, self.real)
        self._wait(6.5, lambda: self.state and self.state.ground == ft.Ground.CAN_BE_PREPARED)
        self.judge.on_mission_begin(self.px4.time, self.px4)
        self.began = any(isinstance(r, ft.Reply) and r.accepted for r in self.feed(ft.BeginMission(self.mid)))
        if not self.began:
            self.status, self.message = 'ABORTED', 'BeginMission refused'

    def apply_event(self, ev):
        _apply_world_event(self.px4, self.faults, ev, self.px4.time, self.later)
        k = ev.kind
        if k == 'mission_kill':
            self.mission_alive = False
        elif k == 'mission_freeze':
            self.mission_frozen = max(self.mission_frozen, self.real + ev.get('dur'))
        elif k == 'mission_restart':
            if self.mission_alive and self.real >= self.mission_frozen and not self.ending_sent:
                self.ending_sent = True
                if self.node_alive:
                    self.inbox.append(ft.EndMission(self.mid, False, 'stopped'))
            self.mission_alive = False
            self.later.append((self.real + ev.get('pause'), True, lambda: setattr(self, 'mission_alive', True)))
        elif k in ('node_kill', 'node_restart'):
            self.node_alive = False
            self.inbox.clear()
            if k == 'node_restart':
                self.later.append((self.real + ev.get('pause'), True, self._respawn))
        elif k == 'node_freeze':
            self.node_frozen = max(self.node_frozen, self.real + ev.get('dur'))
        elif k == 'land_now' and self.node_alive:
            self.inbox.append(ft.LandNow('fault'))

    def step_mission(self, start_t, has_pending):
        self.tick_world()
        if not self.mission_alive or self.real < self.mission_frozen:
            if not self.mission_alive and not self.status:
                self.status, self.message = 'KILLED', 'mission exited'
            return bool(self.status and (not self.plan.launched or self.launch_ended) and not has_pending)
        if self.pending_cancel and not self.status:
            self.pending_cancel = False
            if self.goal is not None:
                self.c_through = max(self.c_through, self.seq)
                self.feed(ft.Cancel(self.mid, self.seq))
            self.status, self.message = 'CANCELED', 'mission cancelled'
        self.ticks += 1
        self.feed(ft.MissionProgress(self.mid, self.ticks, self.c_through, self.px4.time))
        if not self.status:
            s = self.state
            if self.check_silence and self.real - self.state_real > 3.0:
                self.status, self.message = 'ABORTED', 'the flight adapter has gone silent'
            elif s and (s.last_mission_id == self.mid or (s.mission_id == self.mid and s.mission_ending)):
                self.status, self.message = 'ABORTED', f'adapter ended: {s.detail}'
            elif self.seen and s and s.mission_id != self.mid:
                self.status, self.message = 'ABORTED', 'adapter no longer knows this mission'
            elif self.idx >= len(self.steps):
                self.status, self.message = 'SUCCEEDED', 'tree completed'
            elif self.goal is None:
                cur, self.seq, self.goal_t = self.steps[self.idx], self.seq + 1, self.px4.time
                match cur:
                    case ('takeoff', h):
                        self.goal = ft.Takeoff(self.mid, self.seq, h)
                    case ('goto' | 'refused_goto' | 'timed_goto', pt, *_):
                        self.goal = ft.GoTo(self.mid, self.seq, ft.Point('mission', *pt))
                    case ('hold', d, until):
                        self.goal = ft.Hold(self.mid, self.seq, d, until)
                    case _:
                        self.goal = ft.Land(self.mid, self.seq)
                self.feed(self.goal)
            elif self.steps[self.idx][0] == 'timed_goto' and self.px4.time - self.goal_t >= self.steps[self.idx][2]:
                self.c_through = max(self.c_through, self.seq)
                self.feed(ft.Cancel(self.mid, self.seq))
        if self.status:
            if not self.ending_sent:
                self.ending_sent, ok = True, self.status == 'SUCCEEDED'
                rep = self.feed(ft.EndMission(self.mid, ok, self.message))
                if ok and not any(isinstance(r, ft.Reply) and r.accepted for r in rep):
                    self.status, self.message = 'ABORTED', 'EndMission not answered'
            if self.state and self.state.mission_id != self.mid and self.state.ground != ft.Ground.UNKNOWN:
                bad = self.state.last_mission_id != self.mid or self.state.last_mission_code != ft.Code.OK
                if self.status == 'SUCCEEDED' and bad:
                    self.status, self.message = 'ABORTED', f'adapter code {self.state.last_mission_code}'
                return True
            if (not self.node_alive or self.real < self.node_frozen) and self.px4.time - start_t > 20.0:
                return True
        return False

    def clear_faults(self):
        self.faults.clear()
        self.later.clear()
        self.node_frozen = self.mission_frozen = -math.inf

    def run_next(self):
        if not self.node_alive:
            self._respawn()

        def settled():
            st = self.state
            if not (st and st.phase == ft.Phase.IDLE and st.ground >= ft.Ground.SAFE):
                return False
            if st.ground == ft.Ground.CAN_BE_PREPARED or self.px4.battery == ft.BatteryLevel.CRITICAL:
                return True
            if 'the next mission' in st.not_ready_reason:
                self.feed(ft.BeginMission('clear-arm'))
            return False

        self._wait(25.0, settled)
        bat_blocked, bat_reason = False, ''
        if self.px4.battery == ft.BatteryLevel.CRITICAL:
            bat_blocked = True
            rep = [r for r in self.feed(ft.BeginMission('bat-check')) if isinstance(r, ft.Reply)]
            bat_reason = (rep[0].message if rep else '') or (self.state.not_ready_reason if self.state else '')
            self.px4.battery = ft.BatteryLevel.OK
            self._wait(10.0, lambda: self.state and self.state.ground == ft.Ground.CAN_BE_PREPARED)
        mid, ticks = 'run-next', 0
        self.judge.on_mission_begin(self.px4.time, self.px4)
        rep = [r for r in self.feed(ft.BeginMission(mid)) if isinstance(r, ft.Reply)]
        if not rep or not rep[0].accepted:
            return False, bat_reason or (rep[0].message if rep else 'no reply'), bat_blocked
        for seq, goal in enumerate((ft.Takeoff(mid, 1, 1.5), ft.Land(mid, 2)), 1):
            self.feed(goal)
            for _ in range(round(45.0 / DT)):
                if id(goal) in self.results:
                    break
                ticks += 1
                self.feed(ft.MissionProgress(mid, ticks, 0, self.px4.time))
                self.tick_world()
            res = self.results.get(id(goal))
            if res is None or res.code != ft.Code.OK:
                self.feed(ft.EndMission(mid, False, 'next failed'))
                return False, bat_reason or f'step {seq}: {res.code.name if res else "timeout"}', bat_blocked
        self.feed(ft.EndMission(mid, True, 'done'))
        self.judge.on_mission_done(self.px4.time, 'SUCCEEDED', 'next ok')
        return True, bat_reason or 'ok', bat_blocked


# ---- Layer 2: real ROS flight_node + mission_runner / demo.launch.py ----
class _RosRunner:
    layer, max_flight_s = 'ros', 120.0

    def __init__(self, plan, judge, domain=185, speed=2.5, node_before='', launch_change=''):
        import px4_msgs.msg as pm
        from action_msgs.msg import GoalStatus
        from flight_interfaces.msg import MissionState, VehicleState
        from flight_interfaces.srv import LandNow
        from flight_stand_in import STEP, StandIn
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from test_mission_flight import Demo, Program

        self.plan, self.judge, self.domain, self.step_dt = plan, judge, domain, STEP
        self.node_before, self.launch_change, self.faults, self.later = node_before, launch_change, TopicFaults(), []
        self.Demo, self.Program, self.LandNow, self.VehicleState, self.GoalStatus = (
            Demo, Program, LandNow, VehicleState, GoalStatus,
        )  # fmt: skip
        self.status_map = {
            GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
            GoalStatus.STATUS_CANCELED: 'CANCELED',
            GoalStatus.STATUS_ABORTED: 'ABORTED',
        }
        down_map = {
            pm.VehicleLocalPosition: 'position', pm.VehicleStatus: 'status', pm.VehicleLandDetected: 'landed',
            pm.VehicleCommandAck: 'ack', pm.FailsafeFlags: 'battery',
        }  # fmt: skip
        up_map = {
            pm.OffboardControlMode: 'heartbeat', pm.GotoSetpoint: 'goto',
            pm.TrajectorySetpoint: 'trajectory', pm.VehicleCommand: 'command',
        }  # fmt: skip
        faults = self.faults

        class TroubleStandIn(StandIn):
            _last = None

            def as_px4(self, item):
                msg = super().as_px4(item)
                self._last = (id(msg), item)
                return msg

            def send(self, msg):
                t = down_map.get(type(msg))
                if t is None:
                    return super().send(msg)
                item = self._last[1] if self._last and self._last[0] == id(msg) else None
                faults.push('down', t, self.px4.time, (msg, item))

            def _reader(self, read):
                def received(msg):
                    assert msg.timestamp == 0, msg
                    self._keep(self.seen.sent, msg)
                    order = read(msg)
                    judge.on_adapter_sent(self.px4.time, time.monotonic(), order, self.px4)
                    if self.px4.answers_commands:
                        faults.push('up', up_map[type(msg)], self.px4.time, order)

                return received

            def step(self):
                for _, order in faults.pop_ready('up', self.px4.time):
                    self.px4.receive(order)
                super().step()
                for _, (msg, item) in faults.pop_ready('down', self.px4.time):
                    super().send(msg)
                    if item is not None:
                        judge.on_px4_delivered(self.px4.time, item, self.px4)
                judge.on_step(self.px4.time, self.px4)

        self.world = TroubleStandIn(domain=domain, speed=speed)
        self.mission_states = []
        qos = QoSProfile(depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.world.node.create_subscription(MissionState, '/mission/state', self.mission_states.append, qos)
        self.px4, self.tmp = self.world.px4, tempfile.TemporaryDirectory(prefix='edra_sysrand_')
        self.old_domain, self.old_ament = os.environ.get('ROS_DOMAIN_ID'), os.environ.get('AMENT_PREFIX_PATH', '')
        self.prog = self.launch_rc = None
        self.extra, self.status, self.message, self.restarting_m, self.frozen_until = [], '', '', False, {}

    def _pkg(self, name, tree_id, body):
        root = Path(self.tmp.name) / name
        (root / 'share/ament_index/resource_index/packages').mkdir(parents=True, exist_ok=True)
        (root / f'share/ament_index/resource_index/packages/{name}').touch()
        (root / f'share/{name}/trees').mkdir(parents=True, exist_ok=True)
        xml = f'<root BTCPP_format="4"><BehaviorTree ID="{tree_id}">{body}</BehaviorTree></root>'
        (root / f'share/{name}/trees/{name}.xml').write_text(xml)
        params = {'mission_timeout_s': 120.0, 'recovery_timeout_s': 20.0}
        return root, {'package': name, 'tree': tree_id, 'parameters': params}

    def _respawn_node(self):
        t = time.monotonic()
        self.world.start(before=self.node_before)
        self.judge.on_node_started(self.px4.time, t)

    def _freeze(self, proc, dur, use_real):
        if proc and proc.poll() is None:
            proc.send_signal(signal.SIGSTOP)
            until = (time.monotonic() if use_real else self.px4.time) + dur
            key = (proc.pid, use_real)
            self.frozen_until[key] = max(self.frozen_until.get(key, -math.inf), until)

            def resume(p=proc, k=key):
                now = time.monotonic() if k[1] else self.px4.time
                if p.poll() is None and now >= self.frozen_until.get(k, -math.inf):
                    p.send_signal(signal.SIGCONT)

            self.later.append((until, use_real, resume))

    def start(self):
        os.environ['ROS_DOMAIN_ID'] = str(self.domain)
        p1, self.mission = self._pkg('rand_mission', 'Test', _bt_xml(MISSIONS[self.plan.shape]))
        p2, self.next_mission = self._pkg('rand_next', 'Next', _bt_xml((('takeoff', 1.5), ('land',))))
        os.environ['AMENT_PREFIX_PATH'] = f'{p1}:{p2}:{self.old_ament}'
        self.env, started = dict(os.environ), time.monotonic()
        if self.plan.launched:
            self.prog = self.Demo(
                self.world, self.mission, {}, Path(self.tmp.name), 'landing_timeout_s:=30', change=self.launch_change
            )
        else:
            self.world.start(before=self.node_before)
            self.prog = self.Program(self.world, self.mission, env=self.env)
        self.judge.on_node_started(self.px4.time, started)
        self.judge.on_mission_begin(self.px4.time, self.px4)
        self.prog.start_mission()
        self.world.run(5.0, until=lambda: self.world.state is not None and bool(self.world.state.mission_id))

    def tick_world(self):
        self.world.step()
        _fire_due(self.later, self.px4.time, time.monotonic())
        if self.plan.launched and self.prog.ended() and self.launch_rc is None:
            self.launch_rc = self.prog.process.returncode
            self.judge.armed_at_launch_exit, self.judge.owner_at_launch_exit = self.px4.armed, self.px4.owner

    def apply_event(self, ev):
        now = self.px4.time
        _apply_world_event(self.px4, self.faults, ev, now, self.later)
        k = ev.kind
        if k == 'mission_kill':
            self.prog.kill('mission_runner', signal.SIGKILL) if self.plan.launched else self.prog.stop(signal.SIGKILL)
        elif k == 'mission_freeze' and not self.plan.launched:
            self._freeze(self.prog.process, ev.get('dur'), False)
        elif k == 'mission_restart' and not self.plan.launched:
            if self.prog.process.poll() is None:
                self.prog.process.send_signal(signal.SIGTERM)
            self.restarting_m = True
            self.later.append((now + ev.get('pause'), False, self._respawn_mission))
        elif k in ('node_kill', 'node_restart') and self.world.flight_node:
            self.world.flight_node.stop(signal.SIGKILL)
            self.world.flight_node = None
            if k == 'node_restart':
                self.later.append((now + ev.get('pause'), False, self._respawn_node))
        elif k == 'node_freeze' and self.world.flight_node:
            self._freeze(self.world.flight_node.process, ev.get('dur'), True)
        elif k == 'land_now':
            self.world.services[self.LandNow].call_async(self.LandNow.Request(reason='fault'))

    def _respawn_mission(self):
        self.prog.stop()
        self.restarting_m = False
        self.prog = self.Program(self.world, self.mission, env=self.env)
        self.extra.append(self.prog)
        self.status, self.message = self.status or 'RESTARTED', self.message or 'mission restarted'

    def step_mission(self, _start_t, _has_pending):
        self.tick_world()
        if self.status:
            return True
        res = getattr(self.prog, 'result', None)
        if res is not None and res.done():
            ans = res.result()
            self.status = self.status_map.get(ans.status, f'STATUS_{ans.status}')
            self.message = ans.result.return_message
            return True
        if self.plan.launched and self.prog.ended():
            self.status, self.message = 'LAUNCH_EXITED', f'rc={self.launch_rc}'
            return True
        if not self.plan.launched and self.prog.process.poll() is not None and not self.restarting_m:
            self.status, self.message = 'KILLED', f'rc={self.prog.process.returncode}'
            return True
        return False

    def clear_faults(self):
        self.faults.clear()
        self.later.clear()
        for item in (self.prog, self.world.flight_node):
            if item and item.process.poll() is None:
                item.process.send_signal(signal.SIGCONT)

    def run_next(self):
        if self.world.flight_node is None or self.world.flight_node.process.poll() is not None:
            self._respawn_node()
        vs = self.VehicleState
        ready, safe, idle = vs.GROUND_CAN_BE_PREPARED, vs.GROUND_SAFE, vs.PHASE_IDLE
        for _ in range(round(25.0 / self.step_dt)):
            self.world.step()
            st = self.world.state
            if (
                st
                and st.phase == idle
                and st.ground >= safe
                and (st.ground == ready or self.px4.battery == ft.BatteryLevel.CRITICAL)
            ):
                break
        bat_blocked, bat_reason = False, ''
        if self.px4.battery == ft.BatteryLevel.CRITICAL:
            bat_blocked, bat_reason = True, self.world.state.not_ready_reason if self.world.state else ''
            self.px4.battery = ft.BatteryLevel.OK
            self.world.run(15.0, until=lambda: self.world.state and self.world.state.ground == ready)
        self.prog.stop()
        nxt = self.Program(self.world, self.next_mission, env=self.env)
        self.extra.append(nxt)
        try:
            # Wait for the new mission_runner ('Next') to announce ready, avoiding stale DDS state after SIGKILL.
            self.world.run(
                20.0, until=lambda: any(m.mission == 'Next' and m.state == 'ready' for m in self.mission_states)
            )
            self.judge.on_mission_begin(self.px4.time, self.px4)
            nxt.start_mission()
            ans = self.world.answer(nxt.result, 60.0)
            return ans.status == self.GoalStatus.STATUS_SUCCEEDED, bat_reason or ans.result.return_message, bat_blocked
        except Exception as exc:
            return False, bat_reason or str(exc), bat_blocked

    def close(self):
        for item in [self.prog, *self.extra, self.world.flight_node]:
            if item is not None:
                if item.process.poll() is None:
                    item.process.send_signal(signal.SIGCONT)
                item.stop()
        self.world.flight_node = None
        self.world.close()
        self.tmp.cleanup()
        if self.old_domain is None:
            os.environ.pop('ROS_DOMAIN_ID', None)
        else:
            os.environ['ROS_DOMAIN_ID'] = self.old_domain
        os.environ['AMENT_PREFIX_PATH'] = self.old_ament


def _drive(plan, runner, judge):
    t0 = time.monotonic()
    try:
        runner.start()
        start_t, pending, cancelled = runner.px4.time, list(plan.events), False
        for _ in range(round(runner.max_flight_s / runner.step_dt)):
            while pending and runner.px4.time - start_t >= pending[0].at:
                ev = pending.pop(0)
                judge.on_fault(runner.px4.time, ev)
                runner.apply_event(ev)
            if plan.cancel_at is not None and not cancelled and runner.px4.time - start_t >= plan.cancel_at:
                cancelled = True
                judge.note(runner.px4.time, 'client_cancel')
                if runner.layer == 'core':
                    runner.pending_cancel = True
                else:
                    runner.prog.handle.cancel_goal_async()
            if runner.step_mission(start_t, bool(pending)):
                break
        else:
            runner.status, runner.message = runner.status or 'TIMEOUT', runner.message or 'mission timed out'
        judge.on_mission_done(runner.px4.time, runner.status, runner.message)
        runner.clear_faults()
        killed_in_launch = plan.launched and any(e.kind == 'mission_kill' for _, e in judge.fired)
        for _ in range(round(60.0 / runner.step_dt)):
            down = not runner.px4.armed and runner.px4.landed and runner.px4.place[2] <= 0.05
            launch_done = (not killed_in_launch) or (
                runner.launch_ended if runner.layer == 'core' else runner.prog.ended()
            )
            if (down or runner.px4.owner == 'pilot') and launch_done:
                break
            runner.tick_world()
        judge.check_end(runner.px4.time, runner.status, runner.px4, runner.launch_rc)
        next_ok = True
        if not plan.launched:
            if runner.px4.owner == 'pilot' and runner.px4.armed:
                runner.px4.place[2], runner.px4.velocity, runner.px4.landed = 0.0, [0.0, 0.0, 0.0], True
                runner.px4.disarm(STICK)
            next_ok, reason, bat_blocked = runner.run_next()
            judge.check_next_mission(runner.px4.time, next_ok, reason, bat_blocked, runner.px4)
        px = runner.px4
        final = f'armed={px.armed} landed={px.landed} owner={px.owner} z={px.place[2]:.2f}'
        elapsed = time.monotonic() - t0
        return Verdict(
            plan, runner.layer, judge.failures, runner.status, runner.message, judge.trace, elapsed, next_ok, final
        )
    except Exception:
        judge.fail('runner_exception', traceback.format_exc(limit=-3).strip(), runner.px4.time)
        return Verdict(plan, runner.layer, judge.failures, 'ERROR', '', judge.trace, time.monotonic() - t0, False)
    finally:
        if hasattr(runner, 'close'):
            runner.close()


def run_inprocess(plan, core_cls=None, check_silence=True):
    judge = SystemJudge(plan, grace=0.06)
    return _drive(plan, _CoreRunner(plan, judge, core_cls, check_silence), judge)


def run_ros(plan, domain=185, speed=2.5, node_before='', launch_change=''):
    judge = SystemJudge(plan, grace=0.45)
    return _drive(plan, _RosRunner(plan, judge, domain, speed, node_before, launch_change), judge)


def shrink(plan, run_fn):
    """Shorten a failing event list to the smallest subset that still fails."""
    best, changed = plan, True
    while changed and best.events:
        changed = False
        for idx in range(len(best.events)):
            smaller = replace(best, events=best.events[:idx] + best.events[idx + 1 :])
            if not run_fn(smaller).ok:
                best, changed = smaller, True
                break
    return best


def format_failure(verdict, shrunk=None):
    p = verdict.plan
    flag = (' --ros' if verdict.layer == 'ros' else '') + (' --launched' if p.launched else '')
    lines = [
        f'FAIL seed={p.seed} layer={verdict.layer} shape={p.shape} status={verdict.status} ({verdict.message})',
        '  broken rules: ' + '; '.join(verdict.failures),
        '  events: ' + (', '.join(e.label() for e in p.events) or '(none)'),
        '  trace: ' + ' | '.join(verdict.trace[-12:]),
        f'  repeat: python3 tests/platform/system_random.py --seed {p.seed}{flag}',
    ]
    if shrunk is not None and shrunk.events != p.events:
        ev_json = json.dumps([e.to_dict() for e in shrunk.events], separators=(',', ':'))
        lines.append('  smallest events: ' + (', '.join(e.label() for e in shrunk.events) or '(none)'))
        lines.append(
            f"  replay smallest: python3 tests/platform/system_random.py --seed {p.seed}{flag} --events '{ev_json}'"
        )
    return '\n'.join(lines)


def _run_seed_core(arg):
    seed, launched = arg
    return run_inprocess(generate(seed, launched))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--runs', type=int, default=300)
    parser.add_argument('--first', type=int, default=0)
    parser.add_argument('--seed', type=int, default=None)
    parser.add_argument('--ros', action='store_true')
    parser.add_argument('--launched', action='store_true')
    parser.add_argument('--shrink', action='store_true')
    parser.add_argument('--repeat', type=int, default=0)
    parser.add_argument('--events', type=str, default=None)
    parser.add_argument('--rules', action='store_true')
    args = parser.parse_args()
    if args.rules:
        print('| Rule | Contract | How judged | Exceptions |\n|---|---|---|---|')
        for row in RULES:
            print('| ' + ' | '.join(row) + ' |')
        return
    run_fn = run_ros if args.ros else run_inprocess
    if args.repeat:
        same_ok = same_status = same_final = 0
        for idx, s in enumerate(range(args.first, args.first + args.repeat)):
            p = generate(s, args.launched)
            if args.ros:
                a = run_ros(p, domain=185 + (2 * idx) % 12)
                b = run_ros(p, domain=185 + (2 * idx + 1) % 12)
            else:
                a, b = run_inprocess(p), run_inprocess(p)
            same_ok, same_status, same_final = same_ok + (a.ok == b.ok), same_status + (a.status == b.status), same_final + (a.final_state == b.final_state)  # fmt: skip
            print(f'seed={s}: run1=({a.ok},{a.status},{a.final_state}) run2=({b.ok},{b.status},{b.final_state})', flush=True)  # fmt: skip
        n = args.repeat
        print(f'repeatability ({n} seeds): verdict={same_ok}/{n}, status={same_status}/{n}, final_state={same_final}/{n}')  # fmt: skip
        return
    if args.seed is not None:
        plan = generate(args.seed, args.launched)
        if args.events is not None:
            plan = replace(plan, events=tuple(Event.from_dict(d) for d in json.loads(args.events)))
        v = run_fn(plan)
        if v.ok:
            print(f'PASS seed={plan.seed} shape={plan.shape} status={v.status} in {v.seconds:.2f}s')
            return
        print(format_failure(v, shrink(plan, run_fn) if args.shrink else None))
        sys.exit(1)
    t0, bad, seeds = time.monotonic(), 0, range(args.first, args.first + args.runs)
    if args.ros:
        for idx, s in enumerate(seeds):
            v = run_ros(generate(s, args.launched), domain=185 + idx % 12)
            if not v.ok:
                bad += 1
                print(format_failure(v, shrink(v.plan, run_ros) if args.shrink else None), flush=True)
    else:
        with multiprocessing.Pool(4) as pool:
            for v in pool.imap(_run_seed_core, ((s, args.launched) for s in seeds), chunksize=10):
                if not v.ok:
                    bad += 1
                    print(format_failure(v, shrink(v.plan, run_inprocess) if args.shrink else None), flush=True)
    print(f'{args.runs} runs ({"ros" if args.ros else "core"}) in {time.monotonic() - t0:.1f}s: {bad} failed')
    sys.exit(bool(bad))


if __name__ == '__main__':
    main()
