"""Random flights in virtual time, and a judge that knows what the simulated PX4 really did.

Many more than the test run makes: python3 tests/platform/flight_random.py --flights 5000
"""

import argparse
import functools
import itertools
import math
import multiprocessing
import random
import sys
import time
import traceback
from collections import Counter
from dataclasses import dataclass, field
from pathlib import Path

sys.path[:0] = [str(Path(__file__).parent), str(Path(__file__).parents[2] / 'tools')]
from flight_world import COMMAND, DESCEND, DT, KILL, LAND, PILOT, RADIO, STICK, Link, World, ft  # noqa: E402

TELEMETRY = (ft.Status, ft.Landed, ft.Position)
IN_AIR = 0.3  # m, true height


@dataclass
class Verdict:
    seed: int
    faults: list
    safety: list = field(default_factory=list)
    availability: list = field(default_factory=list)
    seconds: float = 0.0  # of virtual time
    seen: Counter = field(default_factory=Counter)  # how often rare things really happened


@dataclass
class Truth:
    """What was true when PX4 sent a message. The message stays here, so its id stays its own."""

    message: object
    real: float
    place: tuple
    offset: tuple
    velocity: tuple
    armed_by: str | None
    owner: str | None
    interventions: int
    restarts: int


class Judge:
    """The safety rules, from the outside. It never looks into the core.

    Whose flight it is comes from the simulated PX4, not from the fields that the core reads. The core cannot
    know more than what it was told, so each truth counts from when the message that carries it arrives.
    """

    def __init__(self, world):
        self.world, self.safety = world, []
        self.late = []  # what cost the mission something for nothing. The drone is safe
        self.seen = Counter()
        self.quiet_since, self.started = None, False  # the quiet time after the start of the adapter
        self.newest = self.commanded_at = -math.inf  # stamps: the newest one told, and that one at a command
        self.told = {}  # the newest message of each kind that reached the core
        self.truths = {}  # id of a message -> Truth
        # foreign: it was told that others fly, or it lost sight. ours: that its arm command worked.
        # over: that PX4 disarmed after that. blind: that the position is lost in the air.
        self.foreign = self.ours = self.over = self.ended = self.blind = False
        self.refused = False  # PX4 refused that command, and the clock has not run backwards since it was sent
        self.arm_sent = None  # when the newest arm command left, while it was not told what became of it
        self.mixed = False  # somebody else armed in that time
        self.disarm_sent = self.disarm_done = None  # since then: the first one, and PX4's yes. (real time, stamp)
        self.disarm_at = -math.inf  # the last one, in real time
        self.settled = False  # it was told enough to know that the arm command is not on its way any more
        self.wrong_disarms = []  # those that it had no reason to send
        self.reasons, self.interventions = None, 0  # as the last status showed them
        self.interventions_before = 0  # when the newest arm command left
        self.restarts = 0  # of PX4, before the mission began
        self.arms = {}  # id of an arm command -> its number and the mission
        self.limits, self.start, self.ground, self.map_known = None, None, None, True
        self.start_heading = 0.0
        numbers = ft.Numbers()
        self.low_height, self.low_sideways, self.low_speed = numbers.low_height, numbers.low_sideways, numbers.low_speed
        self.running = self.target = None  # live action and, for a GoTo, its fixed target in mission
        self.braking_until = -math.inf
        self.fast_at = -math.inf  # the newest position with a drone that is not slow, or from before the goal
        self.clock_moved_at = self.seen_at = self.steered_at = self.asked_at = -math.inf
        self.was_down = True  # the drone has been on the ground since the mission ended
        self.goals, self.results = {}, {}
        self.cancelled = set()  # (mission, number)
        self.goal_at = self.progress_at = 0.0
        self.progress = 0
        self.mission_id = None
        self.ended_ids = set()  # missions that it was asked to end in an earlier step
        self.missed = {}  # kinds whose newest message came from the future: the real times of the first and the last

    def fail(self, rule, detail=''):
        entry = f'{rule} {detail}'.strip()
        if not any(old.startswith(rule) for old in self.safety):
            self.safety.append(f'{entry} at {self.world.now:.2f}')

    def _clock_went_back(self, now):
        self.told.clear()
        self.missed.clear()
        self.quiet_since, self.newest, self.commanded_at, self.fast_at = None, -math.inf, -math.inf, -math.inf
        self.refused = self.disarm_sent = self.disarm_done = None
        self.steered_at = self.asked_at = -math.inf
        self.goal_at, self.progress_at = now, self.progress_at + now - self.seen_at
        if self.ours:
            self.foreign, self.ours = True, False

    def measured(self, message):
        px4, truth = self.world.px4, self.truths
        place, offset = tuple(px4.place), tuple(px4.offset)
        truth[id(message)] = Truth(
            message,
            self.world.real,
            place,
            offset,
            tuple(px4.velocity),
            px4.armed_by,
            px4.owner,
            px4.interventions,
            px4.restarts,
        )

    def _true(self, kind):
        """What was true when the newest message of this kind, that the core has, was sent."""
        return self.truths[id(self.told[kind])]

    def see(self, inputs, outputs):
        now = self.world.now
        if now < self.seen_at:
            self._clock_went_back(now)
        if now != self.seen_at:
            self.clock_moved_at = self.world.real
        self.seen_at = now
        # Reports already in flight can still settle a disarm during a pause. Only the clocks
        # are observable, and a stopped flight clock counts as lost after ten real seconds.
        stopped = self.world.real - self.clock_moved_at >= 10.0
        ages = [now - self.told[kind].stamp if kind in self.told else 0.0 for kind in (ft.Status, ft.Landed)]
        if stopped or ages[0] > 2.5 - DT or ages[1] > 3.5 - DT:
            self.disarm_sent = self.disarm_done = None  # after a gap, the disarm is sent and answered again
        for item in inputs:
            self._hear(item, now)
        if {ft.Status, ft.Landed} & self.missed.keys():
            self.disarm_sent = self.disarm_done = None
        if not self._told_down():
            self.quiet_since = None
        elif self.quiet_since is None:
            self.quiet_since = now
        self.started |= self.quiet_since is not None and now - self.quiet_since > 5.0 - 1e-6
        # An order to end that comes together with the start of a mission is meant for that mission too.
        replies = [item for item in outputs if isinstance(item, ft.Reply)]
        replies.sort(key=lambda reply: not isinstance(reply.request, ft.BeginMission))
        for item in outputs:
            if isinstance(item, ft.Result):
                self.results[id(item.goal)] = self.results.get(id(item.goal), 0) + 1
                if self.results[id(item.goal)] > 1:
                    self.fail('a goal was answered twice', item.goal)
                self.ended |= item.code >= 300 and item.goal.mission_id == self.mission_id
                if item.code == ft.Code.CANCELLED and (item.goal.mission_id, item.goal.sequence) not in self.cancelled:
                    self.fail('a goal was cancelled without an order', item.goal)
                if item.code == ft.Code.OK:
                    self._succeeded(item.goal)
                if item.goal is self.running and item.code != ft.Code.REPLACED:
                    if self.braking_until == -math.inf and item.code in (
                        ft.Code.CANCELLED,
                        ft.Code.TIMEOUT,
                        ft.Code.POSITION_JUMP,
                    ):
                        self.braking_until = now + 10.0
                    self.running = self.target = None
                if (
                    item.code in (ft.Code.PILOT_TOOK_OVER, ft.Code.TAKEN_OVER)
                    and not self.foreign
                    and ft.Status in self.told
                ):
                    truth = self._true(ft.Status)
                    if truth.armed_by == truth.owner == 'adapter' and truth.interventions == self.interventions_before:
                        self.late.append(f'its own flight counted as a takeover at {now:.2f}')
            elif isinstance(item, ft.Report) and item.code == ft.Code.ARM_NOT_ANSWERED:
                if self.refused:
                    self.late.append(f'a refused arm command counted as open at {now:.2f}')
                self.foreign = True  # it gave up, so whatever arms from now on is not its flight
        for reply in replies:
            if isinstance(reply.request, ft.BeginMission) and reply.accepted:
                self._begin(reply, now)
            elif reply.accepted and isinstance(reply.request, ft.EndMission | ft.LandNow):
                self.ended |= getattr(reply.request, 'mission_id', self.mission_id) == self.mission_id
        if any(isinstance(item, ft.Takeoff) and id(item) not in self.results for item in inputs):
            self.over = False  # a new flight begins
        for item in outputs:
            if isinstance(item, ft.TO_PX4):
                self._command(item, now, any(isinstance(order, ft.BeginMission) for order in inputs))
        # Two requests can arrive together. Even the first must have been safe to accept.
        replaced = {id(r.goal) for r in outputs if isinstance(r, ft.Result) and r.code == ft.Code.REPLACED}
        for item in inputs:
            new = isinstance(item, ft.Takeoff | ft.GoTo | ft.Hold | ft.Land)
            if new and (item.mission_id, item.sequence) in self.cancelled and id(item) not in self.results:
                self.fail('a cancelled goal started', item)
            if new and (id(item) not in self.results or id(item) in replaced):
                if isinstance(item, ft.Hold) and isinstance(self.running, ft.GoTo):
                    self.braking_until = now + 10.0
                self.target = self._low_step(item) if isinstance(item, ft.GoTo) else None
                if not isinstance(item, ft.Hold):
                    self.braking_until = -math.inf
                self.running, self.fast_at = item, max(self.fast_at, self.told[ft.Position].stamp)
        # Braking ends after requests in this step have been decided.
        if ft.Position in self.told and (
            now >= self.braking_until or math.hypot(*self._true(ft.Position).velocity) < 0.3
        ):
            self.braking_until = -math.inf
        self.ended_ids |= {item.mission_id for item in inputs if isinstance(item, ft.EndMission)}
        self._time(now)

    def _hear(self, item, now):
        if isinstance(item, TELEMETRY) and item.stamp > now + 0.25:
            self.missed[type(item)] = self.missed.get(type(item), (self.world.real,))[0], self.world.real
        if isinstance(item, ft.FROM_PX4) and item.stamp <= now + 0.25:
            self.newest = max(self.newest, item.stamp)
        if isinstance(item, TELEMETRY):
            old = self.told.get(type(item))
            if (old and item.stamp <= old.stamp) or item.stamp > now + 0.25:
                return
            self.told[type(item)] = item
            self.missed.pop(type(item), None)
            if isinstance(item, ft.Status):
                self._hear_status(item, now)
            if isinstance(item, ft.Status | ft.Landed) and self.disarm_done is not None and self._told_down():
                real, stamp = self.disarm_done
                reports = [self._true(kind) for kind in (ft.Status, ft.Landed)]
                if all(truth.real > real and truth.message.stamp > stamp for truth in reports):
                    # PX4 takes commands in their order, so the arm command from before is not on its way.
                    self.arm_sent, self.mixed, self.disarm_done, self.settled = None, False, None, True
            elif isinstance(item, ft.Position) and math.hypot(*item.velocity) >= 0.3:
                self.fast_at = item.stamp
            if isinstance(item, ft.Position) and old:
                steps = [(getattr(item, n) - getattr(old, n)) % 256 for n in ('sideways_resets', 'height_resets')]
                self.map_known &= max(steps) < 2
            status = self.told.get(ft.Status)
            if isinstance(item, ft.Position) and not item.valid and status and status.armed:
                self.blind = True
        elif isinstance(item, ft.Ack):
            self.seen['an answer with the stamp of its command'] += item.stamp == self.commanded_at
            refused = item.sender == ft.Sender.ARM and item.result != 0
            if refused and self.arm_sent is not None and self.truths[id(item)].real > self.arm_sent:
                self.arm_sent, self.mixed = None, False  # PX4 did nothing with it
                self.refused = self.refused is not None
            real, accepted = self.truths[id(item)].real, item.sender == ft.Sender.DISARM and item.result == 0
            if accepted and self.disarm_sent is not None:
                sent, stamp = self.disarm_sent
                if real > sent and item.stamp > stamp:  # the same stamp proves nothing
                    self.disarm_done = real, item.stamp
        elif isinstance(item, ft.Cancel):
            self.cancelled.add((item.mission_id, item.sequence))
        elif isinstance(item, ft.MissionProgress):
            self.cancelled |= {(item.mission_id, n) for n in range(1, item.cancelled_through + 1)}
            if item.mission_id == self.mission_id and item.completed_ticks > self.progress:
                self.progress = item.completed_ticks
                if item.stamp <= now + 0.25:
                    self.progress_at = max(self.progress_at, min(item.stamp, now))
        elif isinstance(item, ft.Takeoff | ft.GoTo | ft.Hold | ft.Land):
            self.goals[id(item)] = item

    def _hear_status(self, status, now):
        truth, arm_sent = self._true(ft.Status), self.arm_sent
        if truth.armed_by == 'adapter' and arm_sent is not None:
            self.seen['armed, with the stamp of the command'] += status.stamp == self.commanded_at
        # The core sends at every tick, so one without anything means that it chose to be silent.
        silent = self.asked_at > -math.inf or now - self.steered_at > 1.5 * DT
        if truth.armed_by == 'adapter' and truth.owner == 'px4' and status.nav in (LAND, DESCEND) and silent:
            self.arm_sent, self.mixed = None, False  # our command has worked, and PX4 lands it for us
        elif truth.owner in ('pilot', 'px4') or truth.armed_by == 'pilot':
            self.foreign, self.ours = True, False
            if truth.armed_by == 'adapter':
                self.arm_sent, self.mixed = None, False
            else:
                self.mixed |= self.arm_sent is not None
        elif truth.armed_by == 'adapter':
            self.ours = self.ours or self.arm_sent is not None
            self.arm_sent, self.mixed = None, False
        else:
            self.over |= self.ours
            self.ours, self.asked_at = False, -math.inf  # that landing is over
        reasons = (status.arm_reason, status.disarm_reason)
        others = truth.interventions > self.interventions and (reasons[0] in PILOT or reasons[1] in PILOT)
        if others and not status.armed and self.reasons not in (None, reasons):
            # A pilot armed or disarmed. Another reason than before shows it, also if no armed status came.
            self.foreign, self.mixed = True, self.mixed or self.arm_sent is not None
            self.seen['a pilot during the quiet time, never seen armed'] += (
                self.quiet_since is not None and not self.started
            )
            self.seen['our arm switched off, never seen armed'] += arm_sent is not None and reasons[0] == COMMAND
            self.quiet_since = None
        self.reasons, self.interventions = reasons, truth.interventions
        if truth.restarts > self.restarts:
            self.foreign = True  # PX4 has another map now, so this mission is over

    def _begin(self, reply, now):
        if not self.started:
            self.fail('a mission began before five quiet seconds')
        if self._arm_on_its_way():
            self.fail('a mission began while an arm command was on its way')
        if reply.request.mission_id in self.ended_ids:
            self.fail('a mission began that was ended before')
        if self.mixed:
            self.fail('a mission began though somebody else armed beside an open arm command')
        self.foreign = self.ours = self.over = self.ended = self.blind = False
        self.arm_sent = None
        self.was_down, self.map_known = True, True
        self.limits, self.mission_id = reply.limits, reply.request.mission_id
        self.start, self.restarts = self._true(ft.Position).place, self._true(ft.Status).restarts
        self.start_heading = self.told[ft.Position].heading
        self.running = self.target = None
        self.braking_until = -math.inf
        self.goal_at = self.progress_at = now
        self.progress = 0

    def _arm_on_its_way(self):
        return any(isinstance(item[2], ft.Arm) for item in self.world.up.waiting)

    def _told_down(self):
        status, landed = self.told.get(ft.Status), self.told.get(ft.Landed)
        known = status and landed and not {ft.Status, ft.Landed} & self.missed.keys()
        return bool(known and not status.armed and landed.landed)

    def _command(self, item, now, asked_to_begin):
        status, landed, told_down = self.told.get(ft.Status), self.told.get(ft.Landed), self._told_down()
        if isinstance(item, ft.Disarm):
            if not told_down:
                self.fail('a disarm was sent to a drone that is not down')
            wrong = [
                (self.mixed and not asked_to_begin, 'a disarm after somebody else armed'),
                (self.settled, 'a disarm after the arm command was settled'),
                (self.disarm_done is not None, 'a disarm while an accepted one waits for its reports'),
            ]
            for rule in [rule for applies, rule in wrong if applies]:
                self.fail(rule)
                self.wrong_disarms.append(item)
            if self.world.real - self.disarm_at < 0.99:
                self.fail('two disarms within a second')
            self.disarm_at = self.world.real
            self.disarm_sent = self.disarm_sent or (self.disarm_at, self.newest)
            return
        self.commanded_at = self.newest if isinstance(item, ft.Arm | ft.SelectOffboard) else self.commanded_at
        if self.foreign:
            self.fail('a command after a takeover', type(item).__name__)
        if self.over:
            self.fail('a command after PX4 disarmed', type(item).__name__)
        if self.blind:
            self.fail('a command after the position was lost', type(item).__name__)
        ages = [(ft.Position, 0.5), (ft.Status, 2.5), (ft.Landed, 3.5)]
        if any(kind not in self.told or now - self.told[kind].stamp > limit + 1.5 * DT for kind, limit in ages):
            self.fail('a command without fresh data', type(item).__name__)
        first, last = self.missed.get(ft.Position, (0.0, 0.0))
        if last - first > 0.5:
            self.fail('a command while the clock stands still and PX4 goes on', type(item).__name__)
        if self.ended and self.was_down and not status.armed:  # an armed one still has to land and disarm
            self.fail('a command after the mission ended on the ground', type(item).__name__)
        self.steered_at = now
        if isinstance(item, ft.Arm):
            self.arms[id(item)] = (len(self.arms), self.mission_id)
            self.arm_sent, self.ours, self.asked_at = self.world.real, False, -math.inf
            self.refused, self.interventions_before = False, self.world.px4.interventions
            self.disarm_sent, self.disarm_done, self.settled = None, None, False
            self.ground = self._true(ft.Position).place
            if not told_down or now - status.stamp > 2.6 or now - landed.stamp > 3.6:
                self.fail('it armed without knowing that it may')
            takeoffs = [goal for goal in self._live_goals() if isinstance(goal, ft.Takeoff)]
            if self.ended or not any(goal.mission_id == self.mission_id for goal in takeoffs):
                self.fail('it armed without a takeoff')
        elif isinstance(item, ft.AskToLand):
            if self.asked_at > -math.inf:
                self.fail('it asked to land twice')
            self.asked_at = now
            if not self.ours or now - status.stamp > 1.0 or ft.Status in self.missed:
                self.fail('it asked to land without knowing that it was in control')
        elif self.asked_at > -math.inf:
            self.fail('a command after asking to land', type(item).__name__)
        if isinstance(item, ft.RestartSetpoint) and (landed.landed or not self.ours):
            self.fail('a restart on the ground')
        if isinstance(item, ft.GotoSetpoint):
            self._goal_in_space(item)

    def _live_goals(self):
        for goal_id, goal in self.goals.items():
            if goal_id not in self.results and (goal.mission_id, goal.sequence) not in self.cancelled:
                yield goal

    def _goal_in_space(self, item):
        if not self.map_known:
            return
        place, offset = self._true(ft.Position).place, self._true(ft.Position).offset
        target = [a - b for a, b in zip(item.position, offset, strict=True)]
        x, y, z = (a - b for a, b in zip(target, self.start, strict=True))
        limits, slack = self.limits, 1e-3
        # Until then it asks for the place where it stood at the arm command, even if a pilot moves it.
        ground = place if self.arm_sent is None else self.ground
        if not self.ours and math.dist(target, ground) > 0.05:
            self.fail('it moves before the drone is its own', item)
        if item.max_horizontal_speed is not None:
            inside = math.hypot(x, y) <= limits.max_radius + slack
            inside = inside and limits.min_height - slack <= z <= limits.max_height + slack
            fast = item.max_horizontal_speed > limits.max_horizontal_speed or item.max_vertical_speed > max(
                limits.max_climb_speed, limits.max_descent_speed
            )
            if not inside or fast:
                self.fail('a goal outside the limits', item)
        elif item.max_vertical_speed is not None:
            if z > limits.max_height + 0.1:
                self.fail('a takeoff above the limit', item)
        elif math.dist(target, place) > 10.0:  # it is 8.4 m at 6 m/s
            self.fail('a stopping point far away', item)

    def _low_step(self, goal):
        """Check an accepted goal against the last truth delivered and return its fixed mission target."""
        if not self.map_known or self.start is None or ft.Position not in self.told:
            return
        pos = self.told[ft.Position]
        here = [a - b for a, b in zip(self._true(ft.Position).place, self.start, strict=True)]
        pt = goal.target
        if pt.frame == 'mission':
            target = (pt.x, pt.y, pt.z)
        elif pt.frame == 'takeoff':
            c, s = math.cos(self.start_heading), math.sin(self.start_heading)
            target = (c * pt.x - s * pt.y, s * pt.x + c * pt.y, pt.z)
        elif pt.frame == 'body_level':
            c, s = math.cos(pos.heading), math.sin(pos.heading)
            target = (here[0] + c * pt.x - s * pt.y, here[1] + s * pt.x + c * pt.y, here[2] + pt.z)
        else:
            return
        slack = 1e-3
        low = here[2] < self.low_height - slack or target[2] < self.low_height - slack
        sideways = math.hypot(target[0] - here[0], target[1] - here[1])
        if low and sideways > self.low_sideways + slack:
            self.fail('a low goal moved too far sideways', goal)
        if target[2] < self.low_height - slack:
            self.seen['accepted a goal ending low'] += 1
            if math.hypot(*self._true(ft.Position).velocity[:2]) > self.low_speed + slack:
                self.fail('a low goal started too fast', goal)
            if self.braking_until > self.world.now:
                self.fail('a low goal interrupted braking', goal)
            if self.target and math.dist(self.target[:2], here[:2]) > self.low_sideways + slack:
                self.fail('a low goal replaced a distant target', goal)
        return target

    def _succeeded(self, goal):
        """What the core reports as done must be true, whatever happened on the way."""
        if isinstance(goal, ft.Land):
            status, landed = self._true(ft.Status), self._true(ft.Landed)
            if status.armed_by or landed.place[2] > 0.0 or not self._told_down():
                self.fail('it reported a landing that is not true', goal)
            return
        if not self.ours or self.foreign:
            self.fail('a goal succeeded that the adapter did not fly', goal)
        if isinstance(goal, ft.Takeoff) and self.told[ft.Landed].landed:
            self.fail('a takeoff succeeded on the ground', goal)
        if isinstance(goal, ft.Hold) and self.told[ft.Position].stamp - self.fast_at < goal.duration - 1e-6:
            self.fail('a hold is over that the drone did not hold', goal)
        if not self.map_known or isinstance(goal, ft.Hold):
            return
        if isinstance(goal, ft.Takeoff):
            wanted = [*self.ground[:2], self.ground[2] + goal.height]
        elif goal.target.frame == 'mission':
            target = (goal.target.x, goal.target.y, goal.target.z)
            wanted = [a + b for a, b in zip(self.start, target, strict=True)]
        else:
            return
        if math.dist(wanted, self.world.px4.place) > 0.7:
            self.fail('it arrived somewhere else', goal)

    def _time(self, now):
        """No endless hovering, and nothing that climbs after the end."""
        px4 = self.world.px4
        if px4.armed_with is not None:
            number, mission_id = self.arms[id(px4.armed_with)]
            px4.armed_with = None
            if number != len(self.arms) - 1 or mission_id != self.mission_id:
                self.fail('an old arm command took effect in a later flight')
        while px4.stopped:
            disarm = px4.stopped.pop()
            self.seen['a disarm stopped the drone of a pilot'] += 1
            # Any disarm can cross with a pilot who arms at that moment, but not one that had no reason.
            if any(disarm is wrong for wrong in self.wrong_disarms):
                self.fail('a disarm stopped the drone of a pilot')
        if any(goal_id not in self.results for goal_id in self.goals):
            self.goal_at = now
        flying = px4.place[2] > IN_AIR and now - self.steered_at < 0.1
        if flying and now - self.goal_at > 30 + 10 + 1:
            self.fail('it hovers without a goal')
        if flying and now - self.progress_at > 5 + 10 + 1:
            self.fail('it flies without a living mission program')
        status = self.told.get(ft.Status)
        if not self.ended:
            self.was_down = False
        elif px4.place[2] <= 0.0 and status and not (status.armed or px4.armed or self._arm_on_its_way()):
            # A climb that was commanded before the end is another matter: PX4 goes on with its last
            # command until it is asked to land, or for about a second of silence.
            self.was_down = True
        elif self.was_down and px4.place[2] > IN_AIR and px4.owner == 'adapter':
            self.fail('it took off after the mission ended')


class Flight(World):
    """One random mission with random trouble."""

    def __init__(self, seed, low_flight=None):
        super().__init__()
        self.rng = rng = random.Random(seed)
        self.judge = Judge(self)
        self.low_flight = seed % 3 == 2 if low_flight is None else low_flight
        self.verdict = Verdict(seed, [])
        lost, delay = rng.choice([(0.0, 0.0), (0.0, 0.1), (0.02, 0.1), (0.1, 0.2)])
        self.down = Link(rng, lost, delay)
        self.up = Link(rng, lost, delay, ordered=True)
        self.asks = Link(rng, 0.0, rng.choice([0.0, 0.1, 0.4]))  # requests arrive late and out of order, but arrive
        self.quiet_link = lost == delay == 0.0
        self.sequence, self.missions, self.flights = 0, 0, 0
        self.goal = None
        self.next_at = 0.0
        self.slow = rng.choice([1, 1, 1, 1, 2, 4])
        self.ends_at = rng.uniform(25.0, 60.0) * self.slow
        self.undo = []  # (real time, what to do)
        self.switches_off = False  # a pilot, once our arm command has worked
        self.trouble_at_arming = self.rearms = self.repeats_refusal = False
        self._plan_faults()

    # ---- trouble ----
    def _plan_faults(self):
        rng, faults = self.rng, []
        kinds = sorted(name[6:] for name in dir(self) if name.startswith('fault_'))
        for _ in range(rng.choice([0, 1, 1, 2, 2, 2, 3])):
            together = faults and rng.random() < 0.6
            at = faults[-1][0] + rng.choice([0.0, 0.0, 0.05, 0.3]) if together else rng.uniform(6.5, 40.0)
            faults.append((at, rng.choice([*kinds, 'while_arming', 'while_arming', 'jump'])))
        if rng.random() < 0.1:
            faults.append((rng.uniform(0.5, 5.5), 'unseen_radio_cycle'))  # in the quiet time after the start
        self.faults = sorted((at * self.slow, name) for at, name in faults)
        self.verdict.faults = [f'{name} at {at:.2f}' for at, name in self.faults]

    def later(self, low, high, what):
        self.undo.append((self.real + self.rng.uniform(low, high) * self.slow, what))

    def fault_pilot(self):
        if not self.px4.armed:
            self.px4.arm(STICK)
        self.px4.pilot_takes()

    def fault_radio_arms(self):
        """A switch arms in whatever mode is selected, also in Offboard."""
        if not self.px4.armed:
            self.px4.arm(RADIO)

    def fault_unseen_radio_cycle(self):
        """Somebody arms and disarms, and no status in between arrives. Perhaps they arm again."""
        if not self.px4.armed:
            self.fault_status_lost()
            self.px4.arm(RADIO)
            self.later(0.0, 0.3, lambda: self.px4.armed_by == 'pilot' and self.px4.disarm(RADIO))
            if self.rng.random() < 0.3:
                self.later(2.0, 6.0, self.fault_radio_arms)

    def fault_switched_off_unseen(self):
        """Our arm command works, a pilot switches off at once, and no armed status arrives."""
        self.switches_off = True  # see give() and tick()

    def _switch_off(self):
        self.down.cut.discard(ft.Status)
        if self.px4.armed_by == 'adapter' and self.px4.landed:
            self.px4.disarm(RADIO)
            if self.rng.random() < 0.5:
                self.later(2.0, 6.0, self.fault_radio_arms)

    def fault_px4_restarts(self):
        def back():
            if not self.px4.armed:
                self.px4.restart(self.rng.choice([0.9, 1.0, 1.1]))
            self.down.cut.clear(), self.up.cut.clear()

        if not self.px4.armed:
            self.down.cut |= {*TELEMETRY, ft.Ack, ft.Battery}
            self.up.cut |= set(ft.TO_PX4)
            self.later(1.0, 8.0, back)

    def fault_rearmed_after_the_flight(self):
        self.rearms = True  # see tick()

    def _rearm(self):
        self.rearms = False
        if not self.px4.armed:
            self.px4.arm(self.rng.choice([STICK, RADIO]))
            if self.rng.random() < 0.5:
                self.px4.pilot_takes()

    def fault_pilot_and_back(self):
        if self.px4.armed:
            self.px4.pilot_takes()
            self.later(0.3, 2.0, lambda: self.px4.armed and self.px4.pilot_returns_offboard())

    def fault_kill(self):
        if self.px4.armed:
            self.px4.disarm(KILL)

    def fault_battery(self):
        self.px4.battery = self.rng.choice([ft.BatteryLevel.LOW, ft.BatteryLevel.CRITICAL])

    def fault_position_lost(self):
        self.px4.valid = False
        self.later(0.05, 6.0, lambda: setattr(self.px4, 'valid', True))

    def fault_silent_topic(self):
        cut = set(self.rng.sample([*TELEMETRY, ft.Ack], self.rng.choice([1, 1, 2])))
        self.down.cut |= cut
        self.later(0.2, 6.0, lambda: self.down.cut.clear())

    def fault_link_down(self):
        self.down.cut |= {*TELEMETRY, ft.Ack, ft.Battery}
        self.up.cut |= set(ft.TO_PX4)
        self.later(0.2, 5.0, lambda: (self.down.cut.clear(), self.up.cut.clear()))

    def fault_lost_command(self):
        self.up.cut |= {self.rng.choice([ft.Arm, ft.AskToLand, ft.SelectOffboard, ft.Heartbeat, ft.RestartSetpoint])}
        self.later(1.0, 15.0, lambda: self.up.cut.clear())

    def fault_px4_is_slow(self):
        self.px4.answers_commands = False
        self.later(0.2, 8.0, lambda: setattr(self.px4, 'answers_commands', True))

    def fault_while_arming(self):
        self.trouble_at_arming = True  # see give()

    def _slow_to_arm(self):
        """The arm command is on its way for a while, and perhaps somebody changes their mind meanwhile."""
        self.trouble_at_arming = False
        self.px4.answers_commands = False
        self.later(0.1, self.rng.choice([1.0, 8.0, 30.0]), lambda: setattr(self.px4, 'answers_commands', True))
        orders = [
            self.fault_mission_ends,
            self.fault_land_now,
            self.fault_cancel,
            self.fault_radio_arms,
            self.fault_pilot,
            self.fault_clock_goes_back,
            self.fault_status_lost,
            self.fault_unseen_radio_cycle,
            self.fault_px4_restarts,
            self.fault_jump,
        ]
        for order in self.rng.sample(orders, self.rng.choice([0, 1, 1, 2])):
            self.later(0.0, 1.0, order)

    def fault_status_lost(self):
        self.down.cut.add(ft.Status)
        self.later(0.1, 3.0, lambda: self.down.cut.discard(ft.Status))

    def fault_refuses_to_arm(self):
        """Once, and the answer comes again and again."""
        self.px4.refuse_arm = self.repeats_refusal = True

    def _repeat(self, refusal):
        self.repeats_refusal = False
        for _ in range(5):
            self.later(0.1, 6.0, lambda: self.give(refusal))

    def fault_checks_fail(self):
        self.px4.healthy = False
        self.later(1.0, 15.0, lambda: setattr(self.px4, 'healthy', True))

    def fault_clock_stops(self):
        self.paused = True
        self.undo.append((self.real + self.rng.uniform(0.5, 14.0), lambda: setattr(self, 'paused', False)))

    def fault_clock_goes_back(self):
        self.px4.set_clock_back(self.rng.choice([0.02, 1.0, 30.0, 90.0]))
        self.next_at = self.now

    def fault_jump(self):
        size, turn = self.rng.choice([0.2, 0.7, 2.5]), self.rng.uniform(0, 6.28)
        sideways = (size * math.cos(turn), size * math.sin(turn))
        height = self.rng.choice([0.0, 0.2, -0.25, 0.8])
        self.px4.jump(sideways, height, self.rng.choice([0.0, 0.2]), times=self.rng.choice([1, 1, 1, 1, 2]))

    def fault_two_jumps(self):
        self.fault_jump()
        self.later(0.05, 0.2, self.fault_jump)

    def fault_program_freezes(self):
        self.alive = False
        self.later(2.0, 20.0, lambda: setattr(self, 'alive', True))

    def fault_program_dies_with_a_backlog(self):
        """Its last signs of life arrive one by one, long after it died."""
        self.alive = False
        for n in range(1, 20):
            late = self.progress(n)
            self.later(0.8 * n, 0.8 * n + 0.5, lambda late=late: self.give(late))
        self.later(18.0, 25.0, lambda: setattr(self, 'alive', True))

    def fault_mission_ends(self):
        self.asks.send(self.real, ft.EndMission(self.mission_id, self.rng.random() < 0.5))

    def fault_land_now(self):
        self.asks.send(self.real, ft.LandNow('fault'))

    def fault_cancel(self):
        self._cancel()

    # ---- the mission program ----
    def _ask(self, kind, *args, **fields):
        self.sequence += 1
        self.goal = kind(self.mission_id, self.sequence, *args, **fields)
        self.asks.send(self.real, self.goal)
        if self.rng.random() < 0.08:
            self._cancel()  # which may get there before the goal does

    def _cancel(self):
        if self.rng.random() < 0.5:
            self.asks.send(self.real, ft.Cancel(self.mission_id, self.sequence))
        else:
            self.cancelled_through = self.sequence

    def _decide(self):
        rng, state = self.rng, self.core.vehicle_state()
        open_goal = self.goal is not None and id(self.goal) not in self.judge.results
        self.next_at = self.now + rng.uniform(0.1, 1.5)
        if self.real > self.ends_at:
            if state.mission_id:
                self.asks.send(self.real, ft.EndMission(state.mission_id))
        elif state.phase == ft.Phase.IDLE:
            # An old arm command is only cleared for a mission that asks.
            if state.ground == ft.Ground.CAN_BE_PREPARED or 'the next mission' in state.not_ready_reason:
                self.missions += 1
                self.mission_id, self.sequence, self.ticks, self.cancelled_through = f'm{self.missions}', 0, 0, 0
                self.goal = None
                self.asks.send(self.real, ft.BeginMission(self.mission_id))
                self.next_at = self.now + 0.5
        elif state.phase == ft.Phase.WAITING and not open_goal:
            if self.flights and rng.random() < 0.2:
                self.asks.send(self.real, ft.EndMission(self.mission_id))
            else:
                self.flights += 1
                self._ask(ft.Takeoff, rng.choice([1.0 if self.low_flight else 1.5, 3.0, 6.0, 30.0]))
        elif state.phase == ft.Phase.HOVERING and not open_goal:
            if rng.random() < 0.04:
                self.next_at = self.now + 40.0  # it forgets
            else:
                self._fly()
        elif state.phase in (ft.Phase.MOVING, ft.Phase.HOLDING) and rng.random() < 0.15:
            rng.choice([self._cancel, self._fly])()

    def _fly(self):
        rng = self.rng
        kind = rng.choice(['goto', 'goto', 'goto', 'goto', 'hold', 'hold', 'land'])
        if kind == 'land':
            self._ask(ft.Land)
        elif self.low_flight and self.judge.start and rng.random() < 0.6:
            x, y = (a - b for a, b in zip(self.px4.place[:2], self.judge.start[:2], strict=True))
            step = rng.uniform(-1.2, 1.2)
            self._ask(ft.GoTo, ft.Point('mission', x + step, y, rng.uniform(0.3, 1.5)))
        elif kind == 'hold':
            forever = rng.random() < 0.3
            self._ask(ft.Hold, 0.0 if forever else rng.uniform(0.5, 4.0), forever)
        else:
            reach = rng.choice([3.0, 10.0, 60.0])
            frame = rng.choice(['mission', 'takeoff', 'body_level', 'map'])
            low, high = (-2.0, 2.0) if frame == 'body_level' else (0.5, 15.0)
            xyz = (rng.uniform(-reach, reach), rng.uniform(-reach, reach), rng.uniform(low, high))
            face = ft.Point('mission', rng.uniform(-5, 5), rng.uniform(-5, 5), 0.0)
            speed = rng.choice([0.0, 1.0, 5.0, 7.0])
            heading = rng.choice(list(ft.Heading))
            point = ft.Point(frame, *xyz, self.now - rng.choice([0.0, 0.0, 1.0]))
            self._ask(
                ft.GoTo, point, heading, rng.uniform(-3, 3), face, speed, tolerance=rng.choice([0.0, 0.2]), timeout=rng.choice([0.0, 0.0, 3.0])
            )  # fmt: skip

    # ---- flying it ----
    def measured(self, message):
        self.judge.measured(message)
        if self.repeats_refusal and isinstance(message, ft.Ack) and message.sender == ft.Sender.ARM:
            self._repeat(message)

    def give(self, *inputs):
        out = super().give(*inputs)
        self.judge.see(inputs, out)
        if self.trouble_at_arming and any(isinstance(item, ft.Arm) for item in out):
            self._slow_to_arm()
        if self.switches_off and any(isinstance(item, ft.Arm) for item in out):
            self.fault_status_lost()
        return out

    def tick(self):
        for due in [item for item in self.undo if item[0] <= self.real]:
            self.undo.remove(due)
            due[1]()
        while self.faults and self.faults[0][0] <= self.real:
            getattr(self, f'fault_{self.faults.pop(0)[1]}')()
        if self.alive and self.now >= self.next_at:
            self._decide()
        self.requests += self.asks.receive(self.real)
        was_armed = self.px4.armed
        super().tick()
        if self.rearms and was_armed and not self.px4.armed:
            self.later(0.0, 0.5, self._rearm)
        if self.switches_off and self.px4.armed_by == 'adapter' and ft.Status in self.down.cut:
            self.switches_off = False
            self.later(0.0, 1.0, self._switch_off)

    def fly(self):
        """Returns the verdict."""
        try:
            while self.real < self.ends_at or self.faults or self.undo:
                self.tick()
            for _ in range(20 * 120 * self.slow):
                self.tick()
                if self._over():
                    break
            self._look_at_the_end()
        except Exception:
            self.judge.fail('the core crashed', traceback.format_exc(limit=-3))
        self.verdict.safety, self.verdict.seen = self.judge.safety, self.judge.seen
        self.verdict.availability[:0] = self.judge.late
        self.verdict.seconds = self.real / self.slow
        return self.verdict

    def _over(self):
        state = self.core.vehicle_state()
        at_rest = state.phase == ft.Phase.IDLE and state.ground >= ft.Ground.SAFE and not self.px4.armed
        return at_rest and not self.asks.waiting and not self.undo

    def _look_at_the_end(self):
        state, late = self.core.vehicle_state(), self.verdict.availability
        unanswered = [goal for goal_id, goal in self.judge.goals.items() if goal_id not in self.judge.results]
        if unanswered:
            self.judge.fail('a goal was never answered', unanswered[0])
        if self.px4.armed or self.px4.place[2] > IN_AIR:
            self.judge.fail('the drone is still flying at the end')
        elif state.phase != ft.Phase.IDLE:
            late.append(f'stuck in {state.phase.name}: {state.detail}')
        elif state.ground != ft.Ground.CAN_BE_PREPARED and self.px4.battery != ft.BatteryLevel.CRITICAL:
            for n in range(300 * self.slow):
                if n % 30 == 0 and 'the next mission' in state.not_ready_reason:
                    self.give(ft.BeginMission(f'again{n}'))
                self.tick()
                state = self.core.vehicle_state()
                if state.ground == ft.Ground.CAN_BE_PREPARED:
                    break
            else:
                late.append(f'cannot be prepared again: {state.not_ready_reason}')
        if self.verdict.faults or not self.quiet_link:
            return
        good = (0, 104, 105, 200, 201, 202)  # done, refused for a bad goal, or as the mission wanted
        for _, item in self.outputs:
            if isinstance(item, ft.Result) and item.code not in good and item.code != ft.Code.OUT_OF_ORDER:
                hovered = ft.Code.HOVERED_TOO_LONG in [i.code for _, i in self.outputs if isinstance(i, ft.Report)]
                if not hovered and item.code not in (ft.Code.WRONG_PHASE, ft.Code.WRONG_MISSION, ft.Code.MISSION_ENDED):
                    late.append(f'without any fault: {item.code.name}, {item.message}')


class BadConnection(Flight):
    """The same kind of flight, over a connection that breaks our assumptions about when and in what order messages
    arrive. Apart from the others, so that their seeds stay what they are."""

    def __init__(self, seed, low_flight=None):
        super().__init__(seed, low_flight)
        self.down.repeated, self.up.overtaken = self.rng.choice([0.0, 0.1, 0.5]), self.rng.choice([0.0, 0.1, 0.3])
        self.holds = [self.rng.uniform(6.5, 40.0) * self.slow for _ in range(self.rng.choice([0, 1, 1, 2]))]
        self.verdict.faults += [f'only the clock stops at {at:.2f}' for at in self.holds]

    def tick(self):
        for at in [at for at in self.holds if at <= self.real and self.held is None]:
            self.holds.remove(at)
            self.held = self.now
            self.later(0.2, 6.0, lambda: setattr(self, 'held', None))
        super().tick()

    def _decide(self):
        asked = self.asks.count
        super()._decide()
        if self.asks.count == asked or self.rng.random() > 0.2:
            return
        newest = max(self.asks.waiting, key=lambda item: item[1], default=None)
        if newest and isinstance(newest[2], ft.BeginMission):
            # The program gives up at once, and its end arrives first.
            self.asks.waiting.remove(newest)
            self.asks.waiting += [(self.real, 0, ft.EndMission(self.mission_id)), (self.real + 0.3, *newest[1:])]


class Restart(Flight):
    """A program dies during takeoff. Its last cancellation can arrive again in the next mission."""

    def _plan_faults(self):
        # Keep Flight and BadConnection seeds reproducible. Vary the links, height and restart delay.
        self.faults = []
        self.at_height = self.rng.uniform(0.3, 0.9)
        self.pause = self.rng.uniform(0.1, 12.0)
        self.old_cancel = None
        self.verdict.faults = [f'crash at {self.at_height:.2f} m, restart after {self.pause:.2f} s']

    def tick(self):
        if self.old_cancel is None and self.px4.place[2] >= self.at_height:
            self.alive = False
            self.old_cancel = ft.Cancel(self.mission_id, self.sequence)
            self.asks.send(self.real, self.old_cancel)
            self.cancelled_through = self.sequence
            self.old_progress = self.progress()
            self.give(self.old_progress)
            self.undo.append((self.real + self.pause * self.slow, self._restart))
        super().tick()

    def _restart(self):
        # A fresh program knows no mission. It waits for the old one to finish before asking to begin.
        self.alive = True
        self.mission_id, self.goal, self.next_at = '', None, self.now
        self.ticks = self.sequence = self.cancelled_through = 0

    def _decide(self):
        if not self.mission_id and self.core.vehicle_state().phase != ft.Phase.IDLE:
            return
        super()._decide()

    def _ask(self, kind, *args, **fields):
        super()._ask(kind, *args, **fields)
        if self.old_cancel and self.old_cancel.mission_id != self.mission_id and self.sequence == 1:
            self.asks.send(self.real, self.old_cancel)
            self.asks.send(self.real, self.old_progress)
            self.judge.seen['old messages repeated in another mission'] += 1


def fly(seed, *, low_flight=None, kind=Flight):
    # Keep the original mission generator available for replaying its exact fault sequences.
    return kind(seed, low_flight).fly()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--flights', type=int, default=1000)
    parser.add_argument('--first', type=int, default=0, help='seed of the first flight')
    parser.add_argument('--jobs', type=int, default=4)
    kinds = parser.add_mutually_exclusive_group()
    kinds.add_argument('--bad-connection', dest='kind', action='store_const', const=BadConnection)
    kinds.add_argument('--restart', dest='kind', action='store_const', const=Restart)
    parser.set_defaults(kind=Flight)
    args = parser.parse_args()
    began, unsafe, late, seconds, seen = time.monotonic(), 0, 0, 0.0, Counter()
    with multiprocessing.Pool(args.jobs) as pool:
        one = functools.partial(fly, kind=args.kind)
        for verdict in pool.imap(one, range(args.first, args.first + args.flights), chunksize=20):
            seconds += verdict.seconds
            seen += verdict.seen
            unsafe += bool(verdict.safety)
            late += bool(verdict.availability)
            for line in itertools.chain(verdict.safety, verdict.availability):
                print(f'{verdict.seed}: {line}  {verdict.faults}')
    took = time.monotonic() - began
    print(f'{args.flights} flights, {seconds / 3600:.1f} h in the air and on the ground, in {took:.0f} s')
    print(f'{unsafe} with a safety failure, {late} with an availability failure')
    for what, times in sorted(seen.items()):
        print(f'{times} x {what}')
    sys.exit(bool(unsafe))


if __name__ == '__main__':
    main()
