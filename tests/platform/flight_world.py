"""A small world for the flight core: a simulated PX4, a link that can misbehave, and virtual time.

The simulated PX4 is written from PX4's documented behaviour and measurements, not from the core. It is a point
mass: good for decisions, not for distances. True places start at (0, 0, 0) where the drone first stands. PX4's
numbers (``map``) are the true ones plus an offset, and a position jump changes only that offset.
"""

import math
import sys
from dataclasses import dataclass, field, replace

import edra_pytest

sys.path.insert(0, str(edra_pytest.repo_root() / 'src/px4_flight_adapter'))
from px4_flight_adapter import flight_core, flight_types as ft

DT = 0.05
OFFBOARD, LAND, DESCEND, POSITION_MODE = 14, 18, 12, 2
STICK, RADIO, COMMAND, LANDING, UNUSED, KILL = 1, 2, 4, 6, 7, 8
PILOT = (STICK, RADIO, KILL)


def approach(value, wanted, step):
    return max(value - step, min(value + step, wanted))


class Px4:
    """What PX4 does with our commands, its failsafes, and a pilot."""

    def __init__(self):
        self.time = 100.0  # what PX4 stamps on its messages
        self.place, self.velocity, self.heading = [0.0, 0.0, 0.0], [0.0, 0.0, 0.0], 0.5
        self.offset, self.heading_offset = [3.0, 4.0, 1.0], 0.0
        self.resets, self.deltas = [0, 0, 0], [(0.0, 0.0), 0.0, 0.0]
        self.valid = self.aligned = self.healthy = True
        self.battery = ft.BatteryLevel.OK
        self.armed, self.landed, self.flown, self.failsafe = False, True, False, False
        self.nav = self.selected = self.after_disarming = 4
        # PX4's own clock, since it started. Nothing but a restart sets it back.
        self.uptime, self.mode_since, self.armed_since = 100.0, 1.0, 0.0
        self.arm_reason = self.disarm_reason = 0
        self.answers_commands = True
        self.heartbeat_at = self.goto_at = self.armed_at = self.down_since = self.pilot_since = -math.inf
        self.goto = self.smooth = None  # smooth: PX4's own idea of where the goal has got to, in map
        self.smooth_velocity = [0.0, 0.0, 0.0]
        self.acks = []
        # The truth: who armed for this flight, and who moves the drone now. None: nobody, it is disarmed.
        self.armed_by = self.owner = None
        self.armed_with = None  # the command of ours that armed it last
        self.refuse_arm = False  # once, whatever the checks say
        self.restarts = 0
        self.interventions = 0  # how often a pilot armed it, flew it, or switched off a flight of the adapter
        self.stopped = []  # each disarm of ours that stopped a pilot's drone
        self._sent = {}

    # ---- what the adapter sends ----
    def receive(self, message):
        match message:
            case ft.Heartbeat():
                self.heartbeat_at = self.time
            case ft.GotoSetpoint():
                self.goto, self.goto_at = message, self.time
            case ft.RestartSetpoint():
                self.smooth, self.smooth_velocity = list(message.position), list(message.velocity)
                self.goto = None
            case ft.SelectOffboard():
                accepted = self.time - self.heartbeat_at < 1.0
                if accepted:
                    self._mode(OFFBOARD)
                self._answer(message, accepted)
            case ft.Arm():
                accepted, self.refuse_arm = self.armed or (self.checks_pass() and not self.refuse_arm), False
                if accepted and not self.armed:
                    self.arm(COMMAND)
                    self.armed_with = message
                self._answer(message, accepted)
            case ft.Disarm():
                accepted = self.maybe_landed() or not self.armed
                if accepted and self.armed:
                    if 'pilot' in (self.armed_by, self.owner):
                        self.stopped.append(message)
                    self.disarm(COMMAND)
                self._answer(message, accepted)
            case ft.AskToLand():
                self._mode(LAND)
                self.owner = self.armed_by  # also when a pilot took over a moment before: the last one wins
                self._answer(message, True)

    def _answer(self, message, accepted):
        self.acks.append(ft.Ack(self.time, message.sender, 0 if accepted else 2))

    def _mode(self, mode):
        self.selected = mode
        self.after_disarming = self.after_disarming if mode == LAND else mode  # Land does not allow arming
        self._enter_mode(mode)
        self.failsafe, self.smooth = False, None

    def _enter_mode(self, mode):
        if mode != self.nav:
            self.nav, self.mode_since = mode, self.uptime

    def checks_pass(self):
        alive = self.time - self.heartbeat_at < 1.0
        good = self.valid and self.aligned and self.healthy and self.battery != ft.BatteryLevel.CRITICAL
        return self.nav == OFFBOARD and alive and good

    def maybe_landed(self):
        """PX4 accepts a disarm already now, a little before it reports the drone as landed."""
        return self.landed or self.time - self.down_since > 0.2

    # ---- what others do ----
    def arm(self, reason):
        """A pilot may do this with the sticks or a switch, and PX4 stays in the mode that is selected."""
        self.armed, self.arm_reason, self.armed_at, self.flown, self.smooth = True, reason, self.time, False, None
        self.armed_since = self.uptime
        self.armed_by = self.owner = 'adapter' if reason == COMMAND else 'pilot'
        self.interventions += self.armed_by == 'pilot'

    def disarm(self, reason):
        self.interventions += self.armed_by == 'adapter' and reason in PILOT
        self.armed, self.disarm_reason, self.failsafe = False, reason, False
        self.selected = self.after_disarming
        self._enter_mode(self.selected)
        self.armed_by = self.owner = None

    def pilot_takes(self):
        self._mode(POSITION_MODE)
        self.owner, self.pilot_since = 'pilot', self.time
        self.interventions += 1

    def pilot_returns_offboard(self):
        self._mode(OFFBOARD)

    def restart(self, mode_since=1.0):
        """On the ground. It forgets why it armed, and its estimate starts at another origin.

        mode_since says nothing: PX4 enters its first mode about as long after each start.
        """
        self.uptime, self.mode_since = 5.0, mode_since
        self.nav = self.selected = self.after_disarming = 4
        self.arm_reason = self.disarm_reason = 0
        self.offset, self.resets = [self.offset[0] + 12.0, self.offset[1] - 5.0, 0.5], [0, 0, 0]
        self.goto, self.smooth, self.acks, self._sent = None, None, [], {}
        self.heartbeat_at = self.goto_at = -math.inf
        self.restarts += 1

    def jump(self, sideways=(0.0, 0.0), height=0.0, heading=0.0, times=1):
        """Correct the estimate. times above 1: some reports never leave PX4."""
        for axis, delta in enumerate((*sideways, height)):
            self.offset[axis] += delta * times
        self.heading_offset += heading * times
        for n, delta in enumerate((sideways, height, heading)):
            if delta not in (0.0, (0.0, 0.0)):
                self.resets[n] = (self.resets[n] + times) % 256
                self.deltas[n] = delta

    # ---- time ----
    def set_clock_back(self, seconds):
        """The simulator's clock jumps. For PX4 itself no time has passed."""
        self.time -= seconds
        for name in ('heartbeat_at', 'goto_at', 'armed_at', 'down_since', 'pilot_since'):
            setattr(self, name, getattr(self, name) - seconds)
        self._sent = {kind: (at - seconds, message) for kind, (at, message) in self._sent.items()}

    def advance(self, dt):
        self.time += dt
        self.uptime += dt
        if self.time - self.goto_at > 0.5:
            self.goto = None  # PX4 forgets a goal that is not repeated, and goes on with its last output
        self._failsafes()
        self._move(dt)
        self._watch_ground()

    def _failsafes(self):
        if not self.armed or self.nav == POSITION_MODE:
            return
        if not self.valid:
            self._fail_to(DESCEND)
        elif self.battery == ft.BatteryLevel.CRITICAL or (self.nav == OFFBOARD and self.time - self.heartbeat_at > 1.0):
            self._fail_to(LAND)

    def _fail_to(self, mode):
        if self.nav != mode or not self.failsafe:
            self.failsafe, self.owner = True, 'px4'
            self._enter_mode(mode)

    def _move(self, dt):
        if not self.armed:
            wanted, grip = [0.0, 0.0, -3.0], (3.0, 8.0)  # falls, if it is in the air
        elif self.nav == OFFBOARD:
            wanted, grip = self._follow_goal(dt), (5.0, 5.0)
        elif self.nav == POSITION_MODE and self.time - self.pilot_since < 3.0:
            wanted, grip = [0.5, 0.5, 0.0], (3.0, 3.0)
        else:
            wanted, grip = [0.0, 0.0, -0.8], (2.0, 3.0)
        for axis in range(3):
            self.velocity[axis] = approach(self.velocity[axis], wanted[axis], grip[axis == 2] * dt)
            self.place[axis] += self.velocity[axis] * dt
        if self.place[2] <= 0.0:
            self.place[2], self.velocity = 0.0, [0.0, 0.0, max(0.0, self.velocity[2])]

    def _follow_goal(self, dt):
        here = self.estimate()
        if self.smooth is None:
            self.smooth, self.smooth_velocity = here[:], self.velocity[:]
        if self.goto is None:
            return self.smooth_velocity
        goal = self.goto
        gap = [goal.position[axis] - self.smooth[axis] for axis in range(3)]
        flat = math.hypot(gap[0], gap[1])
        pace = min(goal.max_horizontal_speed or 5.0, math.sqrt(4.0 * flat))
        climb = min(goal.max_vertical_speed or 1.5, math.sqrt(3.0 * abs(gap[2])))
        wanted = [gap[0] / flat * pace if flat else 0.0, gap[1] / flat * pace if flat else 0.0]
        wanted.append(math.copysign(climb, gap[2]) if gap[2] else 0.0)
        for axis in range(3):
            self.smooth_velocity[axis] = approach(self.smooth_velocity[axis], wanted[axis], 3.0 * dt)
            self.smooth[axis] += self.smooth_velocity[axis] * dt
        if goal.heading is not None:
            turn = math.remainder(goal.heading - self.heading_estimate(), 2 * math.pi)
            rate = (goal.max_yaw_rate or math.radians(60)) * dt
            self.heading += max(-rate, min(rate, turn))
        return [self.smooth_velocity[axis] + 1.5 * (self.smooth[axis] - here[axis]) for axis in range(3)]

    def _watch_ground(self):
        if self.place[2] > 0.1:
            self.landed, self.flown, self.down_since = False, True, math.inf
            return
        if self.place[2] > 0.0:
            return
        if self.down_since == math.inf:
            self.down_since = self.time
        # While goals keep arriving in Land mode, PX4 does not report the drone as landed.
        held_awake = self.nav == LAND and self.time - self.goto_at < 0.5
        if self.time - self.down_since > 0.5 and not held_awake:
            self.landed = True
        if self.armed and self.landed:
            if self.flown and self.time - self.down_since > 2.5:
                self.disarm(STICK if self.nav == POSITION_MODE else LANDING)
            elif not self.flown and self.time - self.armed_at > 10.0:
                self.disarm(UNUSED)

    # ---- what PX4 reports ----
    def estimate(self):
        return [a + b for a, b in zip(self.place, self.offset, strict=True)]

    def heading_estimate(self):
        return math.remainder(self.heading + self.heading_offset, 2 * math.pi)

    def position(self):
        return ft.Position(
            self.time,
            tuple(self.estimate()),
            tuple(self.velocity),
            self.heading_estimate(),
            valid=self.valid,
            heading_aligned=self.aligned,
            sideways_resets=self.resets[0],
            sideways_delta=self.deltas[0],
            height_resets=self.resets[1],
            height_delta=self.deltas[1],
            heading_resets=self.resets[2],
        )

    def status(self):
        return ft.Status(
            self.time,
            self.armed,
            self.nav,
            selected_mode=self.selected,
            failsafe=self.failsafe,
            checks_pass=self.checks_pass(),
            arm_reason=self.arm_reason,
            disarm_reason=self.disarm_reason,
            armed_since=self.armed_since if self.armed else 0.0,
            mode_since=self.mode_since,
            boot=self.restarts,
        )

    def reports(self):
        """Position every time, the rest when it changes and at PX4's slow rates."""
        out = [*self.acks]
        self.acks = []
        kinds = (
            (0.0, self.position()),
            (0.5, self.status()),
            (1.0, ft.Landed(self.time, self.landed)),
            (1.0, ft.Battery(self.time, self.battery)),
        )
        for period, message in kinds:
            at, last = self._sent.get(type(message), (-math.inf, None))
            if self.time <= at:
                continue  # no two of a kind have the same stamp
            if self.time - at >= period - 1e-6 or replace(message, stamp=0.0) != replace(last, stamp=0.0):
                self._sent[type(message)] = (self.time, message)
                out.append(message)
        return out


@dataclass
class Link:
    """Delivers messages late, out of order or never. ordered: what arrives behind a newer one is dropped."""

    rng: object = None
    lost: float = 0.0
    delay: float = 0.0  # the longest one. Most messages take about a third of it
    ordered: bool = False
    repeated: float = 0.0  # so many come a second time
    overtaken: float = 0.0  # of two that leave together, so many lose the older one
    cut: set = field(default_factory=set)  # message types that do not get through
    waiting: list = field(default_factory=list)
    count: int = 0
    newest: int = 0
    sent_at: float = -math.inf

    def send(self, time, message):
        if type(message) in self.cut or (self.lost and self.rng.random() < self.lost):
            return
        self.count += 1
        late = 0.0
        if self.delay:
            late = self.delay * (self.rng.random() if self.rng.random() < 0.2 else 0.3)
        if self.overtaken and self.waiting and self.sent_at == time and self.rng.random() < self.overtaken:
            self.waiting.pop()
        self.waiting.append((time + late, self.count, message))
        self.sent_at = time
        if self.repeated and self.rng.random() < self.repeated:
            self.waiting.append((time + late + 0.02, self.count, message))

    def receive(self, time, not_yet=()):
        """not_yet: kinds that have arrived, but wait there until they are taken."""
        due = sorted((item for item in self.waiting if item[0] <= time), key=lambda item: item[:2])
        self.waiting = [item for item in self.waiting if item[0] > time]
        for at, count, message in due:
            if at > -math.inf and self.ordered and count < self.newest:
                continue
            self.newest = max(self.newest, count)
            if isinstance(message, not_yet):
                self.waiting.append((-math.inf, count, message))
            else:
                yield message


class World:
    """The core, the simulated PX4 and the mission program's messages, in virtual time."""

    def __init__(self, numbers=None):
        self.px4, self.core = Px4(), flight_core.FlightCore(numbers)
        self.down, self.up = Link(ordered=True), Link(ordered=True)
        self.real = 0.0
        self.slow = 1  # so many ticks bring the flight clock one step further. In between, stamps stay the same
        self.beats = 0
        self.paused = False
        self.held = None  # the flight clock stands still here, and PX4 goes on
        self.alive = True  # the mission program
        self.ticks = self.cancelled_through = 0
        self.mission_id = 'm1'
        self.outputs = []  # (flight time, output)
        self.sent_at = self.command_at = -math.inf  # real time: the last message for PX4, and the last command
        self.requests = []

    @property
    def now(self):
        return self.px4.time if self.held is None else self.held

    def give(self, *inputs):
        """One step of the core with exactly these inputs, all at the same time."""
        out = self.core.step(ft.Clock(self.now, self.real), *inputs)
        self._check_the_distance([item for item in out if isinstance(item, ft.TO_PX4)])
        for item in out:
            self.outputs.append((self.now, item))
            if isinstance(item, ft.TO_PX4):
                self.up.send(self.real, item)
        return out

    def _check_the_distance(self, sent):
        """In every flight of every test: what leaves close to a command can overtake it, and PX4 then drops one."""
        if any(isinstance(item, ft.PX4_COMMANDS) for item in sent):
            assert len(sent) == 1, f'a command left together with something else: {sent}'
            assert self.real - self.sent_at >= 0.03, f'{sent[0]} left too close behind another message'
            self.command_at = self.real
        if sent:
            assert self.command_at in (self.real, -math.inf) or self.real - self.command_at >= 0.03, (
                f'{sent} left too close behind a command'
            )
            self.sent_at = self.real

    def tick(self):
        """One step of the world."""
        self.real += DT
        if not self.paused:
            self.beats += 1
            if self.beats % self.slow == 0:
                self.px4.advance(DT)
            # A PX4 that is slow with commands still hears that we are there, and where the drone should go.
            for message in self.up.receive(self.real, () if self.px4.answers_commands else ft.PX4_COMMANDS):
                self.px4.receive(message)
            for message in self.px4.reports():
                self.measured(message)
                self.down.send(self.real, message)
        for message in self.down.receive(self.real):
            self.give(message)
        requests, self.requests = self.requests, []
        if self.alive:
            self.ticks += 1
            requests.append(self.progress())
        self.give(*requests, ft.Tick())

    def progress(self, ticks=0):
        """The mission program's sign of life, now."""
        return ft.MissionProgress(self.mission_id, self.ticks + ticks, self.cancelled_through, self.now)

    def measured(self, message):
        """PX4 sends this now. For whoever wants to remember what was true then."""

    def run(self, seconds, until=None):
        for _ in range(round(seconds / DT)):
            self.tick()
            if until and until():
                return
        assert until is None, f'did not happen within {seconds} s: {self.core.phase.name}, {self.core.detail}'


class Rig(World):
    """A world that behaves, for tests that say what happens step by step."""

    def __init__(self, numbers=None):
        super().__init__(numbers)
        self.sequence = 0
        self.last = None  # the newest goal

    # ---- asking ----
    def begin(self, mission_id='m1', **limits):
        self.mission_id, self.sequence, self.ticks = mission_id, 0, 0
        return self.ask(ft.BeginMission(mission_id, ft.Limits(**limits)))

    def hear(self, *messages):
        """Messages from PX4, in this order. Returns everything the core sends because of them."""
        return [item for message in messages for item in self.give(message)]

    def ask(self, request):
        return next(item for item in self.give(request) if isinstance(item, ft.Reply))

    def goal(self, kind, *args, **fields):
        self.sequence += 1
        self.last = kind(self.mission_id, self.sequence, *args, **fields)
        self.give(self.last)
        return self.last

    def takeoff(self, height=5.0, **fields):
        return self.goal(ft.Takeoff, height, **fields)

    def goto(self, x, y, z, frame='mission', stamp=None, **fields):
        return self.goal(ft.GoTo, ft.Point(frame, x, y, z, stamp), **fields)

    def hold(self, duration=0.0, until_replaced=False):
        return self.goal(ft.Hold, duration, until_replaced)

    def land(self):
        return self.goal(ft.Land)

    def cancel(self, goal=None):
        goal = goal or self.last
        return self.ask(ft.Cancel(goal.mission_id, goal.sequence))

    # ---- what PX4 would say now, changed as asked ----
    def _next(self, message, changes):
        self.px4.time += 0.001
        return replace(message, stamp=self.now, **changes)

    def status(self, **changes):
        return self._next(self.px4.status(), changes)

    def position(self, **changes):
        return self._next(self.px4.position(), changes)

    def landed(self, landed):
        return self._next(ft.Landed(0.0, landed), {})

    def battery(self, level):
        return self._next(ft.Battery(0.0, level), {})

    def ack(self, sender, result=0):
        return self._next(ft.Ack(0.0, ft.Sender[sender], result), {})

    # ---- seeing ----
    @property
    def phase(self):
        return self.core.phase

    @property
    def here(self):
        """Where the drone really is."""
        return tuple(self.px4.place)

    def answers(self, goal=None):
        goal = goal or self.last
        return [item for _, item in self.outputs if isinstance(item, ft.Result) and item.goal is goal]

    def code(self, goal=None):
        """How a goal ended, or None. Never more than one answer."""
        answers = self.answers(goal)
        assert len(answers) <= 1, answers
        return answers[0].code if answers else None

    def sent(self, *kinds, since=0):
        return [item for _, item in self.outputs[since:] if isinstance(item, kinds or ft.TO_PX4)]

    def mark(self):
        return len(self.outputs)

    def aimed_at(self):
        """The newest goal sent to PX4, as a true place."""
        goal = self.sent(ft.GotoSetpoint)[-1]
        return tuple(a - b for a, b in zip(goal.position, self.px4.offset, strict=True))

    def reports(self, level='error'):
        return [item.code for _, item in self.outputs if isinstance(item, ft.Report) and item.level == level]

    # ---- getting somewhere, through normal inputs only ----
    def to(self, phase, *, on_ground=False, armed=True, timeout=0.0):
        """A fresh world in this phase, with this timeout for the goal it flies.

        on_ground: a takeoff that has not left yet. armed=False: and that PX4 has not even answered.
        """
        phases = ft.Phase
        self.run(6.0)
        assert self.phase == phases.IDLE
        if phase == phases.IDLE:
            return self
        assert self.begin().accepted
        if phase == phases.WAITING:
            return self
        taking_off = phase == phases.TAKING_OFF
        self.takeoff(15.0 if taking_off else 5.0, timeout=timeout if taking_off else 0.0)
        if phase == phases.PREPARING:
            self.run(0.5)
        elif not armed:
            self.run(10.0, until=lambda: self.sent(ft.Arm))
            self.px4.answers_commands = False
        elif taking_off and on_ground:
            self.run(10.0, until=lambda: self.phase == phase and self.core.vehicle_state().armed)
            assert self.px4.landed
        elif taking_off:
            self.run(10.0, until=lambda: self.px4.place[2] > 2.0)
        else:
            self.run(30.0, until=lambda: self.code() == ft.Code.OK)
            self.run(1.0)
        if phase in (phases.MOVING, phases.HOLDING, phases.LANDING):
            self.goto(30.0, 0.0, 5.0, timeout=timeout)
            self.run(3.0)
        if phase == phases.HOLDING:
            self.hold(until_replaced=True)
            self.run(1.0)
        elif phase == phases.LANDING:
            self.land()
        elif phase == phases.HANDED_OVER:
            self.px4.pilot_takes()
            self.run(0.2)
        assert self.phase == phase, f'{self.phase.name}: {self.core.detail}'
        return self
