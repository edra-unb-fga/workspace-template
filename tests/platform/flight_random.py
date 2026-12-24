"""Random flights in virtual time, and a judge that sees only the commands and the true state of the drone.

Many more than the test run makes: python3 tests/platform/flight_random.py --flights 5000
"""

import argparse
import itertools
import math
import multiprocessing
import random
import sys
import time
import traceback
from dataclasses import dataclass, field
from pathlib import Path

sys.path[:0] = [str(Path(__file__).parent), str(Path(__file__).parents[2] / 'tools')]
from flight_world import DESCEND, DT, KILL, LAND, LANDING, OFFBOARD, STICK, UNUSED, Link, World, ft  # noqa: E402

TELEMETRY = (ft.Status, ft.Landed, ft.Position)
IN_AIR = 0.3  # m, true height


@dataclass
class Verdict:
    seed: int
    faults: list
    safety: list = field(default_factory=list)
    availability: list = field(default_factory=list)
    seconds: float = 0.0  # of virtual time


class Judge:
    """The safety rules, from the outside. It never looks into the core."""

    def __init__(self, world):
        self.world, self.safety = world, []
        self.told = {}  # the newest message of each kind that reached the core
        self.places = {}  # what was true when a position was measured: stamp -> (place, offset)
        self.foreign = self.ended = self.blind = False  # blind: it was told that the position is lost in the air
        self.limits, self.start, self.map_known = None, None, True
        self.armed_by_us = False
        self.seen_at = self.steered_at = self.asked_at = -math.inf
        self.was_down = True  # the drone has been on the ground since the mission ended
        self.goals, self.results = {}, {}
        self.cancelled = set()  # (mission, number)
        self.goal_at = self.progress_at = 0.0
        self.progress = 0
        self.mission_id = None

    def fail(self, rule, detail=''):
        entry = f'{rule} {detail}'.strip()
        if not any(old.startswith(rule) for old in self.safety):
            self.safety.append(f'{entry} at {self.world.now:.2f}')

    def _clock_went_back(self, now):
        self.told.clear()
        self.steered_at = self.asked_at = -math.inf
        self.goal_at = self.progress_at = now

    def measured(self):
        px4 = self.world.px4
        self.places[px4.time] = (tuple(px4.place), tuple(px4.offset))

    def see(self, inputs, outputs):
        now = self.world.now
        if now < self.seen_at:
            self._clock_went_back(now)
        self.seen_at = now
        for item in inputs:
            self._hear(item, now)
        # An order to end that comes together with the start of a mission is meant for that mission too.
        replies = [item for item in outputs if isinstance(item, ft.Reply)]
        replies.sort(key=lambda reply: not isinstance(reply.request, ft.BeginMission))
        for item in outputs:
            if isinstance(item, ft.Result):
                self.results[id(item.goal)] = self.results.get(id(item.goal), 0) + 1
                if self.results[id(item.goal)] > 1:
                    self.fail('a goal was answered twice', item.goal)
                self.ended |= item.code >= 300 and item.goal.mission_id == self.mission_id
                if item.code == ft.Code.OK and isinstance(item.goal, ft.GoTo):
                    self._arrived(item.goal)
        for reply in replies:
            if isinstance(reply.request, ft.BeginMission) and reply.accepted:
                self._begin(reply, now)
            elif reply.accepted and isinstance(reply.request, ft.EndMission | ft.LandNow):
                self.ended |= getattr(reply.request, 'mission_id', self.mission_id) == self.mission_id
        for item in outputs:
            if isinstance(item, ft.TO_PX4):
                self._command(item, now)
        for item in inputs:
            new = isinstance(item, ft.Takeoff | ft.GoTo | ft.Hold | ft.Land)
            if new and (item.mission_id, item.sequence) in self.cancelled and id(item) not in self.results:
                self.fail('a cancelled goal started', item)
        self._time(now)

    def _hear(self, item, now):
        if isinstance(item, TELEMETRY):
            old = self.told.get(type(item))
            if (old and item.stamp <= old.stamp) or item.stamp > now + 0.25:
                return
            self.told[type(item)] = item
            if isinstance(item, ft.Status):
                self._hear_status(old, item, now)
            elif isinstance(item, ft.Position) and old:
                steps = [(getattr(item, n) - getattr(old, n)) % 256 for n in ('sideways_resets', 'height_resets')]
                self.map_known &= max(steps) < 2
            status = self.told.get(ft.Status)
            if isinstance(item, ft.Position) and not item.valid and status and status.armed:
                self.blind = True
        elif isinstance(item, ft.Cancel):
            self.cancelled.add((item.mission_id, item.sequence))
        elif isinstance(item, ft.MissionProgress):
            self.cancelled |= {(item.mission_id, n) for n in range(1, item.cancelled_through + 1)}
            if item.mission_id == self.mission_id and item.completed_ticks > self.progress:
                self.progress, self.progress_at = item.completed_ticks, now
        elif isinstance(item, ft.Takeoff | ft.GoTo | ft.Hold | ft.Land):
            self.goals[id(item)] = item

    def _hear_status(self, old, status, now):
        """Has the core just been told that somebody else has the drone?"""
        if status.armed:
            # The core sends at every tick, so one without anything means that it chose to be silent.
            silent = self.asked_at > -math.inf or now - self.steered_at > 1.5 * DT
            our_landing = status.nav in (LAND, DESCEND) and silent
            elsewhere = status.nav != OFFBOARD or status.failsafe
            self.foreign |= not self.armed_by_us or (elsewhere and not our_landing)
        elif old and old.armed:
            self.foreign |= status.disarm_reason not in (LANDING, UNUSED)
            self.armed_by_us = False
        if not status.armed:
            self.asked_at = -math.inf  # that landing is over

    def _begin(self, reply, now):
        self.foreign = self.ended = self.blind = False
        self.was_down, self.map_known = True, True
        self.limits, self.mission_id = reply.limits, reply.request.mission_id
        self.start = self.places[self.told[ft.Position].stamp][0]
        self.goal_at = self.progress_at = now
        self.progress = 0
        if self._arm_on_its_way():
            self.fail('a mission began while an arm command was on its way')

    def _arm_on_its_way(self):
        return any(isinstance(item[2], ft.Arm) for item in self.world.up.waiting)

    def _command(self, item, now):
        status, landed = self.told.get(ft.Status), self.told.get(ft.Landed)
        told_down = bool(status and landed and not status.armed and landed.landed)
        if isinstance(item, ft.Disarm):
            if not told_down:
                self.fail('a disarm was sent to a drone that is not down')
            return
        if self.foreign:
            self.fail('a command after a takeover', type(item).__name__)
        if self.blind:
            self.fail('a command after the position was lost', type(item).__name__)
        ages = [(ft.Position, 0.5), (ft.Status, 2.5), (ft.Landed, 3.5)]
        if any(kind not in self.told or now - self.told[kind].stamp > limit + 1.5 * DT for kind, limit in ages):
            self.fail('a command without fresh data', type(item).__name__)
        if self.ended and self.was_down and not status.armed:  # an armed one still has to land and disarm
            self.fail('a command after the mission ended on the ground', type(item).__name__)
        self.steered_at = now
        if isinstance(item, ft.Arm):
            self.armed_by_us, self.asked_at = True, -math.inf
            if self.ended or not told_down or now - status.stamp > 2.6 or now - landed.stamp > 3.6:
                self.fail('it armed without knowing that it may')
        elif isinstance(item, ft.AskToLand):
            if self.asked_at > -math.inf:
                self.fail('it asked to land twice')
            self.asked_at = now
            if not (status.armed and status.nav == OFFBOARD and now - status.stamp <= 1.0):
                self.fail('it asked to land without knowing that it was in control')
        elif self.asked_at > -math.inf:
            self.fail('a command after asking to land', type(item).__name__)
        if isinstance(item, ft.RestartSetpoint) and landed.landed:
            self.fail('a restart on the ground')
        if isinstance(item, ft.GotoSetpoint):
            self._goal_in_space(item)

    def _goal_in_space(self, item):
        if not self.map_known:
            return
        place, offset = self.places[self.told[ft.Position].stamp]
        target = [a - b for a, b in zip(item.position, offset, strict=True)]
        x, y, z = (a - b for a, b in zip(target, self.start, strict=True))
        limits, slack = self.limits, 1e-3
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

    def _arrived(self, goal):
        """A goal that succeeded must have brought the drone to the true place, whatever jumped on the way."""
        if self.map_known and goal.target.frame == 'mission':
            wanted = [a + b for a, b in zip(self.start, (goal.target.x, goal.target.y, goal.target.z), strict=True)]
            if math.dist(wanted, self.world.px4.place) > 0.7:
                self.fail('it arrived somewhere else', goal)

    def _time(self, now):
        """No endless hovering, and nothing that climbs after the end."""
        px4 = self.world.px4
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

    def __init__(self, seed):
        super().__init__()
        self.rng = rng = random.Random(seed)
        self.judge = Judge(self)
        self.verdict = Verdict(seed, [])
        lost, delay = rng.choice([(0.0, 0.0), (0.0, 0.1), (0.02, 0.1), (0.1, 0.2)])
        self.down = Link(rng, lost, delay)
        self.up = Link(rng, lost, delay, ordered=True)
        self.asks = Link(rng, 0.0, rng.choice([0.0, 0.1, 0.4]))  # requests arrive late and out of order, but arrive
        self.quiet_link = lost == delay == 0.0
        self.sequence, self.missions, self.flights = 0, 0, 0
        self.goal = None
        self.next_at = 0.0
        self.ends_at = rng.uniform(25.0, 60.0)
        self.undo = []  # (real time, what to do)
        self.trouble_at_arming = False
        self._plan_faults()

    # ---- trouble ----
    def _plan_faults(self):
        rng, faults = self.rng, []
        kinds = sorted(name[6:] for name in dir(self) if name.startswith('fault_'))
        for _ in range(rng.choice([0, 1, 1, 2, 2, 2, 3])):
            together = faults and rng.random() < 0.6
            at = faults[-1][0] + rng.choice([0.0, 0.0, 0.05, 0.3]) if together else rng.uniform(6.5, 40.0)
            faults.append((at, rng.choice([*kinds, 'while_arming', 'while_arming', 'jump'])))
        self.faults = sorted(faults)
        self.verdict.faults = [f'{name} at {at:.2f}' for at, name in self.faults]

    def later(self, low, high, what):
        self.undo.append((self.real + self.rng.uniform(low, high), what))

    def fault_pilot(self):
        if not self.px4.armed:
            self.px4.arm(STICK)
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
        order = self.rng.choice([None, self.fault_mission_ends, self.fault_land_now, self.fault_cancel])
        if order:
            self.later(0.0, 1.0, order)

    def fault_checks_fail(self):
        self.px4.healthy = False
        self.later(1.0, 15.0, lambda: setattr(self.px4, 'healthy', True))

    def fault_clock_stops(self):
        self.paused = True
        self.later(0.5, 14.0, lambda: setattr(self, 'paused', False))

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
            if state.ground == ft.Ground.CAN_BE_PREPARED:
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
                self._ask(ft.Takeoff, rng.choice([1.5, 3.0, 6.0, 30.0]))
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
    def measured(self):
        self.judge.measured()

    def give(self, *inputs):
        out = super().give(*inputs)
        self.judge.see(inputs, out)
        if self.trouble_at_arming and any(isinstance(item, ft.Arm) for item in out):
            self._slow_to_arm()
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
        super().tick()

    def fly(self):
        """Returns the verdict."""
        try:
            while self.real < self.ends_at or self.faults or self.undo:
                self.tick()
            for _ in range(20 * 120):
                self.tick()
                if self._over():
                    break
            self._look_at_the_end()
        except Exception:
            self.judge.fail('the core crashed', traceback.format_exc(limit=-3))
        self.verdict.safety, self.verdict.seconds = self.judge.safety, self.real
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
            for _ in range(300):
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


def fly(seed):
    return Flight(seed).fly()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--flights', type=int, default=1000)
    parser.add_argument('--first', type=int, default=0, help='seed of the first flight')
    parser.add_argument('--jobs', type=int, default=4)
    args = parser.parse_args()
    began, unsafe, late, seconds = time.monotonic(), 0, 0, 0.0
    with multiprocessing.Pool(args.jobs) as pool:
        for verdict in pool.imap(fly, range(args.first, args.first + args.flights), chunksize=20):
            seconds += verdict.seconds
            unsafe += bool(verdict.safety)
            late += bool(verdict.availability)
            for line in itertools.chain(verdict.safety, verdict.availability):
                print(f'{verdict.seed}: {line}  {verdict.faults}')
    took = time.monotonic() - began
    print(f'{args.flights} flights, {seconds / 3600:.1f} h in the air and on the ground, in {took:.0f} s')
    print(f'{unsafe} with a safety failure, {late} with an availability failure')
    sys.exit(bool(unsafe))


if __name__ == '__main__':
    main()
