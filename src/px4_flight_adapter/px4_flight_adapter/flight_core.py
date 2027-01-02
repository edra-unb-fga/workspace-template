"""Every flight decision, as one state machine. PX4 data, requests and time go in, commands and answers come out.

No ROS, no threads, no clock of its own.

One call of ``step`` does four things, always in this order:

1. take in PX4's data. A position jump corrects the stored numbers here, before anything can use them;
2. remember orders to end the mission and cancelled goals, so nothing that happens now can swallow them;
3. decide: ``_decide`` looks at the events in order of priority, and ``TABLE`` says what each one does;
4. send what the phase that is left asks for.

There is one ``state`` object. What only makes sense in one phase lives in it and disappears with it.
Beside it, ``flight`` says whose flight this is. ``_see_owner`` alone reads that from PX4's reports.
Points are stored in the ``mission`` frame, so correcting a jump moves one thing: the origin of that frame.
Frames and units are described in flight_types. "INTERPRETED" marks a place where the contract left a choice.
"""

import math
from dataclasses import dataclass, field, replace

from .flight_types import (
    FROM_PX4,
    PX4_COMMANDS,
    TO_PX4,
    Ack,
    Arm,
    AskToLand,
    Battery,
    BatteryLevel,
    BeginMission,
    Cancel,
    Code,
    Control,
    Disarm,
    EndMission,
    Feedback,
    GoTo,
    GotoSetpoint,
    Ground,
    Heading,
    Heartbeat,
    Hold,
    Land,
    Landed,
    LandNow,
    Limits,
    MissionProgress,
    Nav,
    Numbers,
    Phase,
    Position,
    Reply,
    Report,
    RestartSetpoint,
    Result,
    SelectOffboard,
    Sender,
    Status,
    Takeoff,
    Tick,
    VehicleState,
    Why,
)

# What happens when. Rows are events, columns are phases, and the words are the contract's.
# Normal, note, not ready, never and shift change no phase: _react has nothing to do for them.
# fmt: off
TABLE = {
    #                    Idle         Waiting      Preparing         Taking off            Moving                Holding               Hovering      Landing     Handed over
    'takeover':         ('SILENT',    'SILENT',    'SILENT',         'SILENT',             'SILENT',             'SILENT',             'SILENT',     'SILENT',   'note'),
    'battery critical': ('not ready', 'not ready', 'fail, ground',   'SILENT',             'SILENT',             'SILENT',             'SILENT',     'SILENT',   'note'),
    'data lost':        ('not ready', 'not ready', 'fail, ground',   'SILENT',             'SILENT',             'SILENT',             'SILENT',     'SILENT',   'note'),
    'down':             ('normal',    'normal',    'normal',         'fail, ground',       'END, ground',        'END, ground',        'END, ground', 'done',    'release'),
    'position lost':    ('not ready', 'not ready', 'fail, ground',   'SILENT',             'SILENT',             'SILENT',             'SILENT',     'SILENT',   'note'),
    'land now':         ('note',      'end',       'end',            'LAND',               'LAND',               'LAND',               'LAND',       'final',    'refuse'),
    'mission end':      ('note',      'end',       'end',            'LAND',               'LAND',               'LAND',               'LAND',       'final',    'note'),
    'missed jump':      ('end',       'end',       'end',            'LAND',               'LAND',               'LAND',               'LAND',       'final',    'note'),
    'large jump':       ('shift',     'shift',     'shift',          'shift, fail, hover', 'shift, fail, hover', 'shift, fail, hover', 'shift',      'shift',    'shift'),
    'small jump':       ('shift',     'shift',     'shift',          'shift',              'shift',              'shift',              'shift',      'shift',    'shift'),
    'mission dead':     ('never',     'end',       'end',            'LIMIT',              'LIMIT',              'LIMIT',              'LIMIT',      'final',    'never'),
    'hovering too long': ('never',    'never',     'never',          'never',              'never',              'never',              'LIMIT',      'never',    'never'),
    'cancel':           ('note',      'note',      'cancel, ground', 'cancel, hover',      'cancel, hover',      'cancel, hover',      'note',       'refuse',   'note'),
    'too long':         ('never',     'never',     'fail, ground',   'fail, hover',        'fail, hover',        'fail, hover',        'never',      'log',      'never'),
    'new goto or hold': ('refuse',    'refuse',    'refuse',         'refuse',             'replace',            'replace',            'start',      'refuse',   'refuse'),
    'new takeoff':      ('refuse',    'start',     'refuse',         'refuse',             'refuse',             'refuse',             'refuse',     'refuse',   'refuse'),
    'new land':         ('refuse',    'done',      'replace, done',  'replace',            'replace',            'replace',            'start',      'refuse',   'refuse'),
    'battery low':      ('note',      'note',      'note',           'note',               'note',               'note',               'note',       'note',     'note'),
    'refused by px4':   ('never',     'never',     'fail, ground',   'fail, ground',       'never',              'never',              'never',      'note',     'never'),
    'no answer':        ('never',     'never',     'fail, ground',   'open arm',           'never',              'never',              'never',      'note',     'never'),
    'not landing':      ('never',     'never',     'never',          'never',              'never',              'never',              'never',      'SILENT',   'never'),
    'new mission':      ('start',     'refuse',    'refuse',         'refuse',             'refuse',             'refuse',             'refuse',     'refuse',   'refuse'),
}
# fmt: on

COMMANDS = (Why.COMMAND_INTERNAL, Why.COMMAND_EXTERNAL)
OLD_ARM = 'an old arm command is still open, and somebody else flew meanwhile: the next mission that asks clears it'
PILOT_REASONS = (Why.STICK_GESTURE, Why.RC_SWITCH, Why.KILL_SWITCH, Why.RC_BUTTON)


# ---- the state: one of these ----
@dataclass
class Stop:
    """A stopping point in ``mission``. until: when braking gives up, None once it is over."""

    point: tuple
    until: float | None


@dataclass
class Idle:
    phase = Phase.IDLE


@dataclass
class Waiting:
    phase = Phase.WAITING


@dataclass
class Preparing:
    phase = Phase.PREPARING
    goal: Takeoff
    climb_speed: float
    timeout: float
    heartbeat_since: float | None = None
    asked_at: float | None = None  # for Offboard
    asked_after: float = 0.0  # PX4's newest stamp then
    answered: bool = False
    aimed: bool = False  # PX4 accepts arming, and has a goal where the drone stands


@dataclass
class TakingOff:
    phase = Phase.TAKING_OFF
    goal: Takeoff
    ground: tuple
    target: tuple
    climb_speed: float
    timeout: float
    settled_since: float | None = None


@dataclass
class Moving:
    phase = Phase.MOVING
    goal: GoTo
    target: tuple
    angle: float | None  # to face, in mission
    face: tuple | None  # point to face, in mission
    speeds: tuple  # the highest: sideways, vertical, turning
    tolerance: float
    settle_time: float
    give_up_at: float = math.inf
    settled_since: float | None = None


@dataclass
class Holding:
    phase = Phase.HOLDING
    goal: Hold
    stop: Stop
    give_up_at: float = math.inf
    settled_since: float | None = None  # slow since then


@dataclass
class Hovering:
    phase = Phase.HOVERING
    stop: Stop
    since: float
    warned: bool = False


@dataclass
class Landing:
    phase = Phase.LANDING
    goal: Land | None
    stop: Stop
    since: float
    asked_at: float | None = None  # from here on the adapter is silent
    logged: bool = False


@dataclass
class HandedOver:
    phase = Phase.HANDED_OVER
    quiet_for: float  # how long PX4 must have reported landed and disarmed
    code: int = Code.OK  # why
    down_since: tuple | None = None  # in flight time and in real time


@dataclass
class Mission:
    id: str
    limits: Limits  # the ones in force, all filled in
    origin: tuple  # of mission and takeoff, in map. Only a position jump moves it
    heading: float  # of the takeoff frame
    alive_at: float
    ticks: int = 0
    last_sequence: int = 0
    cancelled_through: int = 0
    cancelled: set = field(default_factory=set)
    ending: tuple | None = None  # (code, text): why it ends. The first reason stays, except for a takeover
    completed: bool = False

    def has_cancelled(self, goal):
        return goal.sequence <= self.cancelled_through or goal.sequence in self.cancelled


# ---- whose flight is this? One of these: nobody's, we asked, ours, not ours any more ----
@dataclass
class Nobody:
    """Nothing of ours is on its way or in the air."""


@dataclass
class Asked:
    """Our arm command was sent, and PX4 has not shown yet what became of it. It may still take effect.

    Before it is Ours, only the heartbeat and the place on the ground are sent. Stamps are PX4's.
    """

    sent_at: float
    after: float  # PX4's newest stamp when it was sent. No older refusal is about it. inf: the clock ran backwards
    mode_since: float  # of the Offboard mode that we selected
    others: bool = False  # somebody else armed meanwhile
    disarm_due: float = -math.inf
    disarm_after: float = math.inf  # as ``after``, for the first disarm that we sent
    disarm_accepted: float | None = None


@dataclass
class Ours:
    """PX4 armed at our command, and has not disarmed or left our Offboard mode since.

    PX4 does not say who sent a command, so a ground station that arms in Offboard at the same moment looks like us.
    """

    since: float
    armed_since: float  # PX4's own word for this arming and this mode, see Status
    mode_since: float


@dataclass
class Over:
    """It was ours. PX4 disarmed, or somebody took it. If it arms again, that is not ours."""


class Refused(Exception):
    def __init__(self, code, text):
        super().__init__(text)
        self.code = code


SLOWEST = 0.02  # m/s, for the speeds of a sloped leg: PX4 divides by them
# Real seconds between a command and anything else for PX4. Messages that leave together can overtake each other on the
# way, and PX4 drops the older one. A lost heartbeat or goal comes again with the next tick, a command does not.
APART = 0.03

DIVIDED_BY = (
    'default_horizontal_speed',
    'default_vertical_speed',
    'default_yaw_rate',
    'max_horizontal_speed',
    'max_climb_speed',
    'max_descent_speed',
    'max_yaw_rate',
    'brake_divisor',
)


class FlightCore:
    def __init__(self, numbers=None):
        self.numbers = numbers or Numbers()
        if self.numbers.supervisor != 'nobody':
            raise ValueError(f"supervisor {self.numbers.supervisor!r} is not built yet: only 'nobody' is")
        for name, value in vars(self.numbers).items():
            # No comparison with NaN is ever true, so it would turn its limit off.
            if isinstance(value, int | float) and not (math.isfinite(value) and value >= 0):
                raise ValueError(f'{name} is {value}: it must be a finite number and not negative')
        for name in DIVIDED_BY:
            if not getattr(self.numbers, name):
                raise ValueError(f'{name} is 0: the drone could not work out how long a goal takes, or where it stops')
        for name, limit in (('tolerance', 'max_tolerance'), ('hover_warning', 'hover_limit')):
            value, highest = getattr(self.numbers, name), getattr(self.numbers, limit)
            if highest is not None and value > highest:
                raise ValueError(f'{name} is {value:g}: it must not be above {limit}, which is {highest:g}')
        self.state = HandedOver(self.numbers.quiet_after_start)
        self.entered_at = 0.0  # when this phase or goal began
        self.mission = None
        self.last_mission = ('', Code.OK)
        self.used_ids = set()
        self.flight = Nobody()  # whose flight it is: Nobody, Asked, Ours or Over
        self.heading = None  # the last one commanded in this flight, in map
        # PX4's newest message of each kind.
        self.status = self.landed = self.position = self.battery = None
        self.newest = 0.0  # the newest stamp of them all, answers included
        self.epoch, self.last_jump, self.resets = 0, None, None
        self.jump = None  # small, large or missed, during the step that brings it
        self.restart = 0  # position messages left until goals flow again after a jump
        self.refusal = None  # PX4's, during the step that brings it
        self.last_status = None  # also across a clock that ran backwards
        self.stepped_in = False  # somebody else armed or disarmed, during the step that shows it
        self.mode_chosen = False  # somebody chose a mode of a disarmed drone, during the step that shows it
        self.now = self.real_when_moved = self.real = None
        # Kinds of messages that last came from the future, so they were dropped: since when, and the last time.
        self.early = {}
        self.unreadable = ''  # why PX4's stamps cannot be read
        self.detail = 'waiting for PX4 to report landed and disarmed'
        self.out = []
        self.sent_at = self.command_at = -math.inf  # real time: the last message for PX4, and the last command

    @property
    def phase(self):
        return self.state.phase

    @property
    def goal(self):
        return getattr(self.state, 'goal', None)

    # ---- one step ----
    def step(self, clock, *inputs):
        """Inputs given together happen together. Returns the outputs in the order they must be sent.

        At most one of them comes from PX4: two at once would hide what the first one said.
        """
        if not (math.isfinite(clock.now) and math.isfinite(clock.real)):
            raise ValueError(f'a clock must be finite: {clock}')  # every limit would pass
        if sum(isinstance(item, FROM_PX4) for item in inputs) > 1:
            raise ValueError('give each message from PX4 a step of its own')
        self.out, self.jump, self.refusal, self.stepped_in, self.mode_chosen = [], None, None, False, False
        self._watch_clock(clock)
        self._watch_link()
        new_position = False
        for item in inputs:
            new_position |= self._take_in(item)
        for item in inputs:
            self._remember(item)
        self._decide(inputs)
        self._brake()
        self._send(new_position, any(isinstance(item, Tick) for item in inputs))
        if any(isinstance(item, TO_PX4) for item in self.out):
            self.sent_at = self.real
        if any(isinstance(item, PX4_COMMANDS) for item in self.out):
            self.command_at = self.real
        return self.out

    def _command_may_leave(self):
        return self.real - self.sent_at >= APART

    def _command_just_left(self):
        return self.real - self.command_at < APART

    def _watch_clock(self, clock):
        if self.now is not None and clock.now < self.now:
            # What was measured before cannot be compared with what comes. Forgetting it is "data lost" for the
            # whole step, because a step brings back one message at most.
            self.status = self.landed = self.position = self.battery = None
            self.early.clear()
            self.newest, by = clock.now, clock.now - self.now
            if self.mission:
                self.mission.alive_at += by
            if isinstance(self.flight, Asked):
                # No answer that comes now is surely about it. Only a disarm that is sent from here on closes it.
                sent_at, due = self.flight.sent_at + by, self.flight.disarm_due + by
                self.flight = replace(self.flight, sent_at=sent_at, after=math.inf, disarm_due=due)
                self._forget_disarm()
        if self.now is None or clock.now != self.now:
            self.real_when_moved = clock.real
        self.now, self.real, self.unreadable = clock.now, clock.real, clock.unreadable

    def _watch_link(self):
        """A gap in PX4's reports, however short: an answered disarm proves nothing any more."""
        n, flight = self.numbers, self.flight
        lost = self._age(self.status) > n.status_max_age or self._age(self.landed) > n.landed_max_age
        if isinstance(flight, Asked) and (lost or self._clock_stopped() or self._told_too_early(Status, Landed)):
            self._forget_disarm()

    def _forget_disarm(self):
        self.flight.disarm_after, self.flight.disarm_accepted = math.inf, None

    # ---- 1. PX4's data ----
    def _take_in(self, item):
        """Returns True for a new position."""
        if not isinstance(item, FROM_PX4):
            return False
        if item.stamp > self.now + self.numbers.stamp_max_lead:
            # The flight clock stands still, or is behind. This one is newer than what we have, and we cannot use it.
            self.early[type(item)] = self.early.get(type(item), (self.real,))[0], self.real
            return False
        new_position = False
        match item:
            case Status() if self._is_new(self.status, item) or item.boot != self.status.boot:
                self._see_what_was_missed(item)
                self.status = item
                self._see_owner(item)
                self._settle_arm()
            case Landed() if self._is_new(self.landed, item):
                self.landed = item
                self._settle_arm()
            case Position() if self._is_new(self.position, item):
                self.position, new_position = item, True
                self._correct_jump(item)
            case Battery() if self._is_new(self.battery, item):
                low = item.level == BatteryLevel.LOW and (self.battery is None or self.battery.level != item.level)
                self.battery = item
                if low:
                    self._report('warning', Code.OK, 'the battery is low')
            case Ack():
                self._take_answer(item)
        self.newest = max(self.newest, item.stamp)
        return new_position

    def _is_new(self, old, item):
        # A repeated or older message must not make old news look fresh. It cannot hide a takeover either:
        # PX4's link delivers in order and drops what comes late.
        new = old is None or item.stamp > old.stamp
        if new:
            self.early.pop(type(item), None)
        return new

    def _see_what_was_missed(self, new):
        """PX4 remembers why it last armed and disarmed. If a disarmed status shows that this changed, and our own
        flight does not explain it, somebody else stepped in. Reasons that did not change never mean anything."""
        old, self.last_status = self.last_status, new
        if old is None:
            return
        before = (old.arm_reason, old.disarm_reason)
        if new.boot != old.boot:
            # PX4 started again. Its map is a new one, as after a missed jump, and it has forgotten the reasons.
            # Nothing that the old one said is true of the new one.
            self.epoch, self.last_jump, self.jump = self.epoch + 1, new.stamp, 'missed'
            before = (0, 0)
            self.landed = self.position = self.battery = self.resets = None
        # An arming reason of 0 only says that PX4 has not armed since it started.
        changed = (new.arm_reason, new.disarm_reason) != before and new.arm_reason != 0
        flight = self.flight
        we_disarmed = isinstance(flight, Asked) and flight.disarm_due > -math.inf  # a disarm of ours was sent
        our_end = new.disarm_reason in (Why.LANDING, Why.UNUSED) or (we_disarmed and new.disarm_reason in COMMANDS)
        explained = isinstance(flight, Asked | Ours) and new.arm_reason in COMMANDS and our_end
        self.stepped_in = changed and not new.armed and not explained
        # While disarmed, PX4 never changes the selected mode by itself. As it disarms, it goes back to the last one
        # that allows arming: ours after a flight of ours. Land can be our own command that came after the disarming.
        chosen = new.selected_mode not in (old.selected_mode, Nav.OFFBOARD, Nav.LAND)
        self.mode_chosen = chosen and not new.armed and new.boot == old.boot

    def _see_owner(self, status):
        """The one place that reads from PX4 whose flight this is. See Nobody, Asked, Ours and Over."""
        flight, by_command = self.flight, status.arm_reason in COMMANDS
        if isinstance(flight, Ours):
            if not (status.armed and by_command and status.armed_since == flight.armed_since):
                self.flight = Over()
        elif isinstance(flight, Asked) and (status.armed or self.stepped_in or self.mode_chosen):
            if self.stepped_in or not by_command or status.selected_mode != Nav.OFFBOARD:
                # INTERPRETED: our command may still be on its way, whatever that other flight does from here on.
                flight.others = True
            elif not flight.others and flight.after < math.inf:
                wanted = isinstance(self.state, TakingOff | Landing) and status.mode_since == flight.mode_since
                self.flight = Ours(self.now, status.armed_since, status.mode_since) if wanted else Over()

    def _take_answer(self, ack):
        """The answer to "arm" only matters when it is a refusal: only an armed status proves that it worked."""
        flight, state, refused = self.flight, self.state, ack.result in Ack.REFUSED
        if ack.result == Ack.IN_PROGRESS:
            return
        # In a slow simulation the answer can carry the stamp of the command.
        if ack.sender == Sender.OFFBOARD and isinstance(state, Preparing) and state.asked_at is not None:
            if ack.stamp >= state.asked_after:
                state.answered = True
                self.refusal = 'PX4 refused to select Offboard' if refused else None
        elif not isinstance(flight, Asked):
            return
        elif ack.sender == Sender.ARM and refused and ack.stamp >= flight.after:
            self.flight = Nobody()
            self.refusal = 'PX4 refused to arm'
        elif ack.sender == Sender.DISARM and ack.result == Ack.ACCEPTED and ack.stamp > flight.disarm_after:
            flight.disarm_accepted = ack.stamp

    def _correct_jump(self, new):
        """PX4 corrected its estimate in one step. The drone did not move, the numbers did."""
        resets, old = (new.sideways_resets, new.height_resets, new.heading_resets), self.resets
        self.resets = resets
        if old is None or resets == old:
            return
        self.epoch, self.last_jump = self.epoch + 1, new.stamp
        sideways, height, heading = ((a - b) % 256 for a, b in zip(resets, old, strict=True))
        dx, dy = new.sideways_delta if sideways else (0.0, 0.0)
        dz = new.height_delta if height else 0.0
        if sideways > 1 or height > 1 or not math.isfinite(dx + dy + dz):
            self.jump = 'missed'
        else:
            n = self.numbers
            large = above(math.hypot(dx, dy), n.small_jump_sideways) or above(abs(dz), n.small_jump_height)
            self.jump = 'large' if large else 'small'
            if self.mission:
                self.mission.origin = add(self.mission.origin, (dx, dy, dz))
        if self.jump == 'missed' and hasattr(self.state, 'stop'):
            # Its place in the new numbers is unknown, so take another. The time limit goes on.
            self.state.stop.point = self._stopping_point()
        if heading and self.heading is not None:
            # Keep the direction the drone really faces. INTERPRETED: so a missed heading jump spoils nothing.
            self.heading = new.heading

    # ---- 2. what must not be forgotten ----
    def _remember(self, item):
        mission = self.mission
        if mission is None or isinstance(self.state, HandedOver):
            return
        match item:
            case LandNow() if mission.ending is None:
                mission.ending = (Code.LAND_NOW, f'land now: {item.reason or "no reason given"}')
            case EndMission(mission_id=mission.id) if mission.ending is None:
                mission.ending = (Code.MISSION_ENDED, f'the mission ended: {item.reason or "no reason given"}')
                mission.completed = item.completed
            case Cancel(mission_id=mission.id):
                mission.cancelled.add(item.sequence)
            case MissionProgress(mission_id=mission.id):
                mission.cancelled_through = max(mission.cancelled_through, item.cancelled_through)
                # Alive when it was sent, not when it arrives. Without a stamp (0), or with one from the
                # future, nobody knows when that was, so it is no sign of life.
                in_time = item.stamp <= self.now + self.numbers.stamp_max_lead
                if item.completed_ticks > mission.ticks and in_time:
                    mission.ticks = item.completed_ticks
                    mission.alive_at = max(mission.alive_at, min(item.stamp, self.now))

    # ---- 3. decide ----
    def _decide(self, inputs):
        """The one place that decides priority. Each event meets the phase that the ones above it left."""
        n = self.numbers
        if by := self._taken_over():
            self._react('takeover', *by)
        if self._battery_critical():
            self._react('battery critical', Code.PX4_FAILSAFE, 'the battery is critical')
        if why := self._data_lost():
            self._react('data lost', Code.PX4_DATA_LOST, why)
        if self._down():
            in_takeoff = isinstance(self.state, TakingOff)
            code = Code.DID_NOT_TAKE_OFF if in_takeoff else Code.LANDED_UNEXPECTEDLY
            self._react('down', code, 'the drone is landed and disarmed')
        if self._position_lost():
            self._react('position lost', Code.POSITION_LOST, 'PX4 has no valid position, height, speed or heading')

        # INTERPRETED: the contract's order does not name PX4's answers. They come before any order,
        # so that a refused takeoff is over before the mission ends, and a landing that failed is not hidden.
        if self.refusal:
            self._react('refused by px4', Code.PREPARATION_FAILED, self.refusal)
        self._watch_answers()

        mission = self.mission
        if mission and mission.ending:
            self._react('land now' if mission.ending[0] == Code.LAND_NOW else 'mission end', *mission.ending)
        if self.jump == 'missed':
            # INTERPRETED: also not in the contract's order. It lands, as the event above it does.
            self._react('missed jump', Code.MAP_LOST, 'a position jump was missed, so the map cannot be trusted')
        elif self.jump:
            self._react(f'{self.jump} jump', Code.POSITION_JUMP, 'the position jumped by more than a small step')
        if self._mission_dead():
            text = f'the mission program has made no progress for {n.mission_dead_after:g} s'
            self._report('error', Code.MISSION_PROGRAM_DEAD, text)
            self._react('mission dead', Code.MISSION_PROGRAM_DEAD, text)
        self._watch_hovering()

        if self._succeeded():
            # Not in the table: the goal is answered and the drone hovers where it was sent.
            self._result(self.goal, Code.OK, 'done')
            self._hover_at(getattr(self.state, 'target', None))
        if self.goal and self.mission.has_cancelled(self.goal):
            self._react('cancel', Code.CANCELLED, 'cancelled by the mission')
        self._watch_goal_time()

        for item in inputs:
            if isinstance(item, Takeoff | GoTo | Hold | Land):
                self._new_goal(item)
        for item in inputs:
            if isinstance(item, BeginMission) and self._answer_begin(item):
                for order in inputs:
                    self._remember(order)  # what came together with the start is meant for this mission too
        for item in inputs:
            self._answer_request(item)

    def _react(self, event, code, text):
        """Do what the table says for this event in the present phase."""
        word = TABLE[event][self.phase]
        match word:
            case 'SILENT':
                self._go_silent(code, text)
            case 'LAND' | 'LIMIT':
                self._land(code, text)
                self._end_when_down(code, text)
            case 'final':
                self._end_when_down(code, text)
            case 'end':
                self._answer(code, text)
                self._end_when_down(code, text)
                self._release()
            case 'END, ground':
                self._answer(code, text)
                self.mission.ending = (code, text)
                self._release()
            case 'fail, ground' | 'cancel, ground':
                if isinstance(self.state, Preparing) and word == 'fail, ground':
                    # INTERPRETED: codes from 300 mean that the mission is over, and here it goes on.
                    code = Code.PREPARATION_FAILED
                self._answer(code, text)
                self._enter(Waiting(), text)
            case 'fail, hover' | 'cancel, hover' | 'shift, fail, hover':
                if isinstance(self.state, TakingOff) and (self._touches_ground() or not self._is_ours()):
                    self._land(code, text)
                else:
                    self._answer(code, text)
                    self._enter(Hovering(self._stop(), self.now), text)
            case 'open arm':
                self._give_up_arming(code, text)
            case 'done':
                self._answer(Code.OK, 'landed and disarmed')
                if self.mission.ending:
                    self._release()
                else:
                    self._enter(Waiting(), 'landed and disarmed')
            case 'release':
                self._release()
            case 'log':
                self.state.logged = True
                self._report('error', Code.TIMEOUT, text)

    # ---- events ----
    def _is_ours(self):
        return isinstance(self.flight, Ours)

    def _taken_over(self):
        """The one place that notices that somebody else has the drone. Returns (code, text) or None."""
        s, state = self.status, self.state
        if s is None or isinstance(state, HandedOver):
            return None
        if self.stepped_in:
            return self._who('somebody else armed or disarmed', s.arm_reason, s.disarm_reason)
        if self.mode_chosen and self.mission:
            return Code.PILOT_TOOK_OVER, f'somebody chose mode {s.selected_mode} on the ground'
        if not s.armed:
            # After a flight of ours, unless it ended as it should. Before one, "disarmed" is normal, or old news.
            ended_well = s.disarm_reason in (Why.LANDING, Why.UNUSED)
            if ended_well or not isinstance(self.flight, Over) or isinstance(state, Idle | Waiting | Preparing):
                return None
            return self._who('PX4 disarmed, and not because it landed', s.disarm_reason)
        if not self._is_ours():
            return self._who('PX4 is armed, and the adapter did not ask', s.arm_reason)
        if s.pilot_took_over:
            return self._who('a pilot took over during a failsafe')
        # INTERPRETED: while still braking to land, Land mode is not expected yet, so it counts as a takeover.
        if s.nav == Nav.LAND and isinstance(state, Landing) and state.asked_at is not None:
            return None
        in_our_mode = s.nav == Nav.OFFBOARD and s.mode_since == self.flight.mode_since
        if in_our_mode and not s.failsafe:
            return None
        return self._who(f'PX4 is in mode {s.nav}{" with a failsafe" if s.failsafe else ""}')

    def _who(self, text, *reasons):
        s = self.status
        if s.pilot_took_over or any(reason in PILOT_REASONS for reason in reasons):
            return Code.PILOT_TOOK_OVER, text
        if s.failsafe or Why.FAILSAFE in reasons:
            return Code.PX4_FAILSAFE, text
        if not reasons and s.nav == s.selected_mode != Nav.OFFBOARD:
            return Code.PILOT_TOOK_OVER, text
        return Code.TAKEN_OVER, text

    def _battery_critical(self):
        return self.battery is not None and self.battery.level == BatteryLevel.CRITICAL

    def _age(self, item):
        if item is None:
            return math.inf
        since, last = self.early.get(type(item), (0.0, 0.0))
        return max(self.now - item.stamp, last - since)  # the clock can stand still while newer ones come

    def _told_too_early(self, *kinds):
        return any(kind in self.early for kind in kinds)

    def _data_lost(self):
        """Returns what is missing, or an empty string.

        What counts is the age when something is decided. A gap that a new message has just ended does not.
        """
        n = self.numbers
        if self._clock_stopped():
            return 'the flight clock has stopped'
        if self.unreadable:
            return self.unreadable
        if self._age(self.position) > n.position_max_age:
            early = self._told_too_early(Position)
            return "the flight clock is behind PX4's" if early else 'no new position from PX4'
        if self._age(self.status) > n.status_max_age:
            return 'no new status from PX4'
        if self._age(self.landed) > n.landed_max_age:
            return 'no new landed report from PX4'
        return ''

    def _clock_stopped(self):
        return self.real - self.real_when_moved >= self.numbers.clock_stopped_after

    def _safe(self):
        """Landed and disarmed, from fresh data alone. A position is not needed."""
        n = self.numbers
        return (
            not self._clock_stopped()
            and not self._told_too_early(Status, Landed)
            and self._age(self.status) <= n.status_max_age
            and self._age(self.landed) <= n.landed_max_age
            and not self.status.armed
            and self.landed.landed
        )

    def _down(self):
        """Landed and disarmed, and it means something in this phase."""
        safe, state = self._safe(), self.state
        if isinstance(state, HandedOver):
            if not safe:
                state.down_since = None
            elif state.down_since is None or self.stepped_in:
                state.down_since = self.now, self.real  # both, because "now" can move forward at once
            return safe and min(self.now - state.down_since[0], self.real - state.down_since[1]) >= state.quiet_for
        if isinstance(state, TakingOff):
            return safe and isinstance(self.flight, Over)  # before that, "disarmed" is old news
        if isinstance(state, Landing):
            return safe and not isinstance(self.flight, Asked)  # it may have begun before PX4 answered "arm"
        return safe

    def _position_lost(self):
        p = self.position
        return p is not None and not (p.valid and all(map(math.isfinite, (*p.position, *p.velocity, p.heading))))

    def _watch_answers(self):
        """PX4 did not answer, or did not do what it was asked."""
        n, state = self.numbers, self.state
        if isinstance(state, Preparing) and state.asked_at is not None:
            if not state.answered and not self._offboard_selected() and self.now - state.asked_at >= n.command_answer:
                self._react('no answer', Code.PREPARATION_FAILED, 'PX4 did not answer the request for Offboard')
        elif isinstance(state, TakingOff | Landing) and self._arm_overdue():
            text = 'PX4 did not answer the arm command, so it may still take effect'
            if isinstance(state, TakingOff):
                self._react('no answer', Code.ARM_NOT_ANSWERED, text)
            else:
                # INTERPRETED: the table says "note" for a landing, which fits the command to land. An arm command
                # that is still open when a takeoff turns into a landing needs the same care as in the takeoff.
                self._give_up_arming(Code.ARM_NOT_ANSWERED, text)
        elif isinstance(state, Landing) and state.asked_at is not None and self._is_ours():
            late = self.now - state.asked_at >= n.land_mode_limit
            if late and self.status and self.status.nav == Nav.OFFBOARD:
                self._react('not landing', Code.LAND_NOT_CONFIRMED, 'PX4 did not start to land')

    def _arm_overdue(self):
        flight = self.flight
        return isinstance(flight, Asked) and self.now - flight.sent_at >= self.numbers.command_answer

    def _mission_dead(self):
        limit, mission = self.numbers.mission_dead_after, self.mission
        # INTERPRETED: a mission that is already ending may stop its program.
        return limit is not None and mission and not mission.ending and self.now - mission.alive_at >= limit

    def _watch_hovering(self):
        limit, state = self.numbers.hover_limit, self.state
        if limit is None or not isinstance(state, Hovering):
            return
        hovered = self.now - state.since
        if hovered >= limit:
            text = f'the drone hovered without a goal for {limit:g} s'
            self._report('error', Code.HOVERED_TOO_LONG, text)
            self._react('hovering too long', Code.HOVERED_TOO_LONG, text)
        elif hovered >= self.numbers.hover_warning and not state.warned:
            state.warned = True
            self._report('warning', Code.HOVERED_TOO_LONG, f'no goal for {hovered:.0f} s: landing at {limit:g} s')

    def _watch_goal_time(self):
        n, state, code = self.numbers, self.state, Code.TIMEOUT
        match state:
            case Preparing() if state.asked_at is not None and self.now - state.asked_at >= n.prepare_limit:
                text = f'PX4 did not accept arming within {n.prepare_limit:g} s: {self._why_px4_will_not_arm()}'
                self._react('too long', code, text)
            case TakingOff() if self._is_ours() and self.now - self.flight.since > state.timeout:
                self._react('too long', code, f'the takeoff took more than {state.timeout:.0f} s')
            case Moving() if self.now > state.give_up_at:
                self._react('too long', code, 'the goal took too long')
            case Holding() if self.now > state.give_up_at:
                text = f'the drone did not stay below {n.slow:g} m/s for {state.goal.duration:g} s'
                self._react('too long', code, text)
            case Landing() if self.now - state.since >= n.land_log_after and not state.logged:
                self._react('too long', code, f'not landed after {n.land_log_after:g} s. The landing goes on')

    def _succeeded(self):
        state = self.state
        if not self._is_ours():
            return False  # not yet, or not any more
        match state:
            case TakingOff():
                arrived = not self._touches_ground() and self._near(state.target, self.numbers.tolerance)
                return self._settled(arrived, self.numbers.settle_time)
            case Moving():
                heading, keeps = self._heading_to_command(), state.angle is None and state.face is None
                turned = keeps or abs(wrap(heading - self.position.heading)) <= self.numbers.heading_tolerance
                return self._settled(turned and self._near(state.target, state.tolerance), state.settle_time)
            case Holding():
                slow = state.stop.until is None and self._slow()
                return not state.goal.until_replaced and self._settled(slow, state.goal.duration)
        return False

    def _near(self, target, tolerance):
        return self._slow() and math.dist(self._here(), target) <= tolerance

    def _settled(self, arrived, settle_time):
        """It stayed there for this long. Only time with positions from after the goal's start counts."""
        if not arrived or self.position.stamp <= self.entered_at:
            self.state.settled_since = None
            return False
        if self.state.settled_since is None:
            self.state.settled_since = self.position.stamp
        return self.position.stamp - self.state.settled_since >= settle_time

    # ---- changing phase ----
    def _enter(self, state, detail):
        self.state, self.detail, self.entered_at = state, detail, self.now
        if isinstance(state, Waiting | Idle):
            self.heading = None

    def _go_silent(self, code, text):
        self._answer(code, text)
        if self.mission:
            self.mission.ending = (code, text)
        self._report('warning', code, f'{text}. The adapter is silent')
        if self._is_ours():
            self.flight = Over()
        self._enter(HandedOver(0.0, code), text)

    def _land(self, code, text):
        """Brake, then land. The mission goes on unless it is told to end as well."""
        self._answer(code, text)
        self._enter(Landing(None, self._stop(), self.now), text)

    def _end_when_down(self, code, text):
        if self.mission and self.mission.ending is None:
            self.mission.ending = (code, text)

    def _give_up_arming(self, code, text):
        self._answer(code, text)
        self.mission.ending = (code, text)
        self._report('warning', code, text)
        self._release()  # the flight stays Asked, and that keeps the drone from being prepared

    def _release(self):
        """The mission is over and the drone is on the ground."""
        text = 'landed and disarmed'
        if self.mission:
            code, text = self.mission.ending
            if code == Code.MISSION_ENDED and self.mission.completed:
                code = Code.OK
            self.last_mission = (self.mission.id, code)
            self.mission = None
        self._enter(Idle(), text)

    def _hover_at(self, target):
        stop = self.state.stop if target is None else Stop(target, None)
        self._enter(Hovering(stop, self.now), 'hovering')

    # ---- goals ----
    def _new_goal(self, goal):
        mission = self.mission
        event = {Takeoff: 'new takeoff', Land: 'new land'}.get(type(goal), 'new goto or hold')
        word = TABLE[event][self.phase]
        try:
            if mission is None or goal.mission_id != mission.id:
                raise Refused(Code.WRONG_MISSION, f'{goal.mission_id!r} is not the current mission')
            if goal.sequence <= mission.last_sequence:
                raise Refused(Code.OUT_OF_ORDER, f'goal {goal.sequence} is not newer than {mission.last_sequence}')
            mission.last_sequence = goal.sequence
            if mission.has_cancelled(goal):
                raise Refused(Code.CANCELLED, 'cancelled before it started')
            if isinstance(self.state, HandedOver):
                raise Refused(Code.NOT_IN_CONTROL, f'the adapter is silent: {self.detail}')
            if word == 'refuse':
                raise Refused(Code.WRONG_PHASE, f'not possible while {self.phase.name.lower().replace("_", " ")}')
            state = self._plan(goal)
        except Refused as refused:
            self._result(goal, refused.code, str(refused))
            return
        self._answer(Code.REPLACED, f'replaced by goal {goal.sequence}')
        self._enter(state, f'goal {goal.sequence}')
        if word in ('done', 'replace, done'):
            self._result(goal, Code.OK, 'already landed and disarmed')

    def _plan(self, goal):
        """The state that flies this goal. Raises Refused, and changes nothing."""
        match goal:
            case Takeoff():
                return self._plan_takeoff(goal)
            case GoTo():
                return self._plan_goto(goal)
            case Hold():
                return self._plan_hold(goal)
        if isinstance(self.state, Waiting | Preparing):
            if not self._safe():
                # INTERPRETED: "landed" is only ever claimed from fresh data.
                raise Refused(Code.NOT_READY, 'PX4 does not report landed and disarmed')
            return Waiting()
        return Landing(goal, self._stop(), self.now)

    def _plan_takeoff(self, goal):
        n, limits = self.numbers, self.mission.limits
        need_numbers(height=goal.height, max_climb_speed=goal.max_climb_speed, timeout=goal.timeout)
        if goal.height < n.min_takeoff_height:
            raise Refused(Code.INVALID_REQUEST, f'the height must be at least {n.min_takeoff_height:g} m')
        speed = pick_speed('climb', goal.max_climb_speed, n.default_vertical_speed, limits.max_climb_speed)
        if why := self._why_not_ready():
            raise Refused(Code.NOT_READY, why)
        self._check_space(add(self._here(), (0.0, 0.0, goal.height)))
        return Preparing(goal, speed, goal.timeout or self._time_for(goal.height / speed, n.settle_time))

    def _plan_goto(self, goal):
        n, limits, here = self.numbers, self.mission.limits, self._here()
        need_numbers(
            heading=goal.heading,
            max_horizontal_speed=goal.max_horizontal_speed,
            max_vertical_speed=goal.max_vertical_speed,
            max_yaw_rate=goal.max_yaw_rate,
            tolerance=goal.tolerance,
            settle_time=goal.settle_time,
            timeout=goal.timeout,
        )
        target, turn = self._place(goal.target)
        self._check_space(target)
        x, y, z = sub(target, here)
        low_start, low_end = above(n.low_height, here[2]), above(n.low_height, target[2])
        speed = math.hypot(*self.position.velocity[:2])
        reason = ''
        if (low_start or low_end) and above(math.hypot(x, y), n.low_sideways):
            advice = 'climb first' if low_start else 'come closer first'
            reason = f'{math.hypot(x, y):.2f} m sideways exceeds low_sideways ({n.low_sideways:.2f} m): {advice}'
        elif low_end:
            if isinstance(self.state, Holding | Hovering) and self.state.stop.until is not None:
                reason = 'still braking: wait until steady'
            elif above(speed, n.low_speed):
                reason = f'above low_speed ({n.low_speed:.2f} m/s): send Hold and wait until steady'
            elif isinstance(self.state, Moving) and above(math.dist(here[:2], self.state.target[:2]), n.low_sideways):
                reason = f'running GoTo still far away: come closer above {n.low_height:.2f} m first'
        if reason:
            text = f'height {here[2]:.2f} m, {speed:.2f} m/s sideways: {reason}'
            raise Refused(Code.OUTSIDE_LIMITS, text)
        if above(goal.tolerance, n.max_tolerance):
            text = f'a tolerance of {goal.tolerance:g} m is above the limit of {n.max_tolerance:g} m'
            raise Refused(Code.OUTSIDE_LIMITS, text)
        tolerance = goal.tolerance or n.tolerance
        vertical_limit = self._vertical_limit(z)
        if abs(z) <= tolerance:  # level: a hair of noise must not decide which limit counts
            vertical_limit = min(limits.max_climb_speed, limits.max_descent_speed)
        speeds = (
            pick_speed('sideways', goal.max_horizontal_speed, n.default_horizontal_speed, limits.max_horizontal_speed),
            pick_speed('vertical', goal.max_vertical_speed, n.default_vertical_speed, vertical_limit),
            pick_speed('turning', goal.max_yaw_rate, n.default_yaw_rate, limits.max_yaw_rate),
        )
        angle = face = None
        match goal.heading_mode:
            case Heading.KEEP:
                pass
            case Heading.ANGLE:
                angle = wrap(turn + goal.heading)
            case Heading.FACE_POINT:
                face, _ = self._place(goal.face_point)
            case Heading.FACE_PATH:
                angle = math.atan2(y, x) if math.hypot(x, y) >= n.face_min_distance else None
            case _:
                raise Refused(Code.INVALID_REQUEST, f'unknown heading mode {goal.heading_mode}')
        settle = goal.settle_time or n.settle_time
        state = Moving(goal, target, angle, face, speeds, tolerance, settle)
        # Facing a point can take half a turn, when the drone flies past it.
        turning = math.pi if face else abs(wrap(self._heading_to_command(state) - self.position.heading))
        needs = math.hypot(x, y) / speeds[0] + abs(z) / speeds[1] + turning / speeds[2]
        state.give_up_at = self.now + (goal.timeout or self._time_for(needs, settle))
        return state

    def _plan_hold(self, goal):
        if math.isnan(goal.duration) or goal.duration < 0 or math.isinf(goal.duration):
            raise Refused(Code.INVALID_REQUEST, 'duration must be a number of seconds, not negative')
        if (goal.duration > 0) == goal.until_replaced:
            raise Refused(Code.INVALID_REQUEST, 'set exactly one of duration and until_replaced')
        if goal.until_replaced and self.numbers.mission_dead_after is None:
            text = 'until_replaced needs the limit for a dead mission program, and this vehicle turned it off'
            raise Refused(Code.INVALID_REQUEST, text)
        # The point it already has, and a braking limit that is running, stay.
        state = Holding(goal, getattr(self.state, 'stop', None) or self._stop())
        if not goal.until_replaced:
            slow_by = self.now if state.stop.until is None or self._slow() else state.stop.until
            state.give_up_at = slow_by + self._time_for(goal.duration, 0.0)
        return state

    def _time_for(self, seconds, settle_time):
        # INTERPRETED: the times for distance, climb and turn are added up, not run side by side.
        return self.numbers.timeout_factor * seconds + settle_time + self.numbers.timeout_extra

    def _place(self, point):
        """A point in ``mission``, and the angle of its frame's x axis there."""
        mission, frame = self.mission, point.frame if point else ''
        if frame == 'mission':
            origin, turn = (0.0, 0.0, 0.0), 0.0
        elif frame == 'takeoff':
            origin, turn = (0.0, 0.0, 0.0), mission.heading
        elif frame == 'body_level':
            age = math.nan if point.stamp is None else self.now - point.stamp
            if not 0 <= age < self.numbers.body_level_max_age:
                text = f'body_level needs a time stamp less than {self.numbers.body_level_max_age:g} s old'
                raise Refused(Code.UNKNOWN_FRAME, text)
            origin, turn = self._here(), self.position.heading
        else:
            raise Refused(Code.UNKNOWN_FRAME, f'unknown frame {frame!r}: use mission, takeoff or body_level')
        if not all(map(math.isfinite, (point.x, point.y, point.z))):
            raise Refused(Code.INVALID_REQUEST, 'a position must be finite')
        c, s = math.cos(turn), math.sin(turn)
        return add(origin, (c * point.x - s * point.y, s * point.x + c * point.y, point.z)), turn

    def _check_space(self, target):
        limits, (x, y, z) = self.mission.limits, target
        if above(math.hypot(x, y), limits.max_radius):
            text = f'{math.hypot(x, y):.1f} m from the start, max_radius is {limits.max_radius:g} m'
        elif above(z, limits.max_height):
            text = f'{z:.1f} m above the start, max_height is {limits.max_height:g} m'
        elif above(limits.min_height, z):
            text = f'{z:.1f} m above the start, min_height is {limits.min_height:g} m'
        else:
            return
        raise Refused(Code.OUTSIDE_LIMITS, text)

    # ---- other requests ----
    def _answer_request(self, item):
        phase, down = self.phase, self._safe() and isinstance(self.state, Idle | Waiting)
        match item:
            case EndMission():
                # It may overtake its BeginMission. That one must not start a mission that nobody runs any more.
                self.used_ids.add(item.mission_id)
                # Safe to repeat: without a mission, the last one may be ended again.
                known = item.mission_id == (self.mission.id if self.mission else self.last_mission[0]) != ''
                text = self.detail if known else f'{item.mission_id!r} is not the current mission'
                self._reply(item, known, Code.OK if known else Code.WRONG_MISSION, text, on_ground=down)
            case LandNow():
                refused, text = TABLE['land now'][phase] == 'refuse', self.detail
                if phase == Phase.IDLE and self.entered_at != self.now:  # else this order may have ended the mission
                    text = 'no mission is running, so there is nothing to land'
                    if not down:
                        text += f'. But nobody knows whether the drone is on the ground: {self._why_not_ready()}'
                self._reply(item, not refused, Code.NOT_IN_CONTROL if refused else Code.OK, text, on_ground=down)
            case Cancel():
                current = self.goal is not None and self.goal.sequence == item.sequence
                if self.mission is None or item.mission_id != self.mission.id:
                    self._reply(item, False, Code.WRONG_MISSION, f'{item.mission_id!r} is not the current mission')
                elif current and TABLE['cancel'][phase] == 'refuse':
                    self._reply(item, False, Code.WRONG_PHASE, 'a landing cannot be cancelled')
                else:
                    self._reply(item, True, Code.OK, f'goal {item.sequence} is cancelled, or was over already')

    def _answer_begin(self, request):
        try:
            limits = self._begin(request)
        except Refused as refused:
            self._reply(request, False, refused.code, str(refused), on_ground=self._safe())
            return False
        self._reply(request, True, Code.OK, 'the mission has started', on_ground=True, limits=limits)
        return True

    def _begin(self, request):
        n, asked = self.numbers, request.limits
        if not request.mission_id:
            raise Refused(Code.INVALID_REQUEST, 'a mission needs an ID')
        if request.mission_id in self.used_ids:
            raise Refused(Code.WRONG_MISSION, f'{request.mission_id!r} was used before')
        self.used_ids.add(request.mission_id)  # also when it is refused below
        if TABLE['new mission'][self.phase] == 'refuse':
            silent = isinstance(self.state, HandedOver)
            raise Refused(Code.NOT_IN_CONTROL if silent else Code.WRONG_PHASE, f'not possible now: {self.detail}')
        why = self._why_not_ready()
        if why == OLD_ARM:
            # The one disarm that may follow somebody else's flight: only a mission that asks to begin causes it.
            self._send_disarm()
            why = 'clearing an old arm command, try again'
        if why:
            raise Refused(Code.NOT_READY, why)
        names = ('max_horizontal_speed', 'max_climb_speed', 'max_descent_speed', 'max_yaw_rate', 'max_radius')
        need_numbers(**{name: getattr(asked, name) for name in names})
        for name in names:
            if above(getattr(asked, name), getattr(n, name)):
                raise Refused(Code.OUTSIDE_LIMITS, f'{name} may be at most {getattr(n, name):g}')
        low, high = (asked.min_height, asked.max_height) if asked.set_heights else (n.min_height, n.max_height)
        if not (math.isfinite(low) and math.isfinite(high) and low <= high):
            raise Refused(Code.INVALID_REQUEST, 'min_height must not be above max_height')
        if above(n.min_height, low) or above(high, n.max_height):
            raise Refused(Code.OUTSIDE_LIMITS, f'heights must stay within {n.min_height:g} to {n.max_height:g} m')
        limits = Limits(*(getattr(asked, name) or getattr(n, name) for name in names), True, low, high)
        self.mission = Mission(request.mission_id, limits, self.position.position, self.position.heading, self.now)
        self._enter(Waiting(), 'the mission has started')
        return limits

    # ---- on the ground ----
    def _why_not_ready(self):
        """Why the drone cannot be prepared for a takeoff, or an empty string."""
        if why := self._data_lost():
            return why
        if not self._safe():
            return 'PX4 does not report landed and disarmed'
        if isinstance(self.flight, Asked):
            return OLD_ARM if self.flight.others else 'an arm command is still open: PX4 has not answered it'
        if self._position_lost():
            return 'PX4 has no valid position, height, speed or heading'
        if not self.position.heading_aligned:
            return 'PX4 has not aligned its heading yet'
        if self._battery_critical():
            return 'the battery is critical'
        return ''

    def _offboard_selected(self):
        s = self.status
        return s is not None and s.nav == Nav.OFFBOARD and s.stamp > self.state.asked_after

    def _why_px4_will_not_arm(self):
        if why := self._why_not_ready():
            return why
        if self.state.asked_at is None or not self._offboard_selected():
            return f'PX4 is in mode {self.status.nav}, not Offboard'
        return '' if self.status.checks_pass else "PX4's own checks do not pass"

    def _prepare(self, state):
        """Heartbeat, Offboard, PX4's checks, a goal where it stands, arm. One step at a tick, and a command alone."""
        if state.heartbeat_since is None:
            state.heartbeat_since = self.now
            self.out.append(Heartbeat())
        elif state.asked_at is None:
            if self.now - state.heartbeat_since < self.numbers.heartbeat_before_offboard:
                self.out.append(Heartbeat())
            elif self._command_may_leave():
                state.asked_at, state.asked_after = self.now, self.newest
                self.out.append(SelectOffboard())
        elif self._why_px4_will_not_arm():
            state.aimed = False
            self.out.append(Heartbeat())
        elif not state.aimed:
            state.aimed = True
            self.out.append(Heartbeat())
            self._send_goto(self._here())
        elif self._command_may_leave():
            ground = self._here()  # now, because the estimate may have drifted since the last tick
            target = add(ground, (0.0, 0.0, state.goal.height))
            try:
                self._check_space(target)  # again, as it may have drifted since the goal was accepted
            except Refused as refused:
                self._answer(refused.code, str(refused))
                self._enter(Waiting(), str(refused))
                return
            self.out.append(Arm())
            self.flight = Asked(self.now, self.newest, self.status.mode_since)
            taking_off = TakingOff(state.goal, ground, target, state.climb_speed, state.timeout)
            self._enter(taking_off, 'taking off')

    def _settle_arm(self):
        """An accepted disarm and the reports after it prove that the arm command is no longer on its way:
        PX4 handles commands in order."""
        accepted = self.flight.disarm_accepted if isinstance(self.flight, Asked) else None
        if accepted is not None and self._safe() and min(self.status.stamp, self.landed.stamp) > accepted:
            self.flight = Nobody()
            if isinstance(self.state, Idle):
                self.detail = 'the open arm command is settled'

    def _send_disarm(self):
        flight = self.flight
        if flight.disarm_accepted is None and self.now >= flight.disarm_due and self._command_may_leave():
            flight.disarm_due = self.now + self.numbers.disarm_every
            flight.disarm_after = min(flight.disarm_after, self.newest)
            self.out.append(Disarm())

    # ---- braking ----
    def _stopping_point(self):
        n, (vx, vy, _) = self.numbers, self.position.velocity
        k = math.hypot(vx, vy) / n.brake_divisor + n.brake_lead
        return add(self._here(), (vx * k, vy * k, 0.0))

    def _stop(self):
        """Begin to brake. Braking that is already going on keeps its point and its time limit."""
        stop = getattr(self.state, 'stop', None)
        if stop and stop.until is not None:
            return stop
        return Stop(self._stopping_point(), self.now + self.numbers.brake_limit)

    def _brake(self):
        """Braking ends the first moment the drone is slow, or at its limit. Then hold here, or ask to land."""
        state = self.state
        stop = getattr(state, 'stop', None)
        if stop is None:
            return
        if stop.until is not None and (self._slow() or self.now >= stop.until):
            stop.point, stop.until = self._here(), None
        landing = isinstance(state, Landing) and state.asked_at is None and stop.until is None
        if landing and self._is_ours() and self._command_may_leave():
            self._ask_to_land(state)

    def _ask_to_land(self, state):
        """Once, and only while PX4 shows that we are in control. Otherwise our silence makes PX4 land."""
        if self._age(self.status) < self.numbers.status_max_age_to_land and not self._told_too_early(Status):
            self.out.append(AskToLand())
        state.asked_at = self.now

    # ---- 4. send ----
    def _send(self, new_position, tick):
        self._restart_after_jump(new_position)
        if not tick or self._command_just_left():
            return
        if isinstance(self.state, Idle) and isinstance(self.flight, Asked):
            # With somebody else around, or a report we could not read, a disarm of ours could stop a pilot.
            if self._arm_overdue() and self._safe() and not self._data_lost() and not self.flight.others:
                self._send_disarm()
        elif isinstance(self.state, Preparing):
            self._prepare(self.state)
        elif self._steers() or (isinstance(self.state, TakingOff) and isinstance(self.flight, Asked)):
            self.out.append(Heartbeat())
            if not self.restart:
                self._send_target()
        self._send_feedback()

    def _steers(self):
        """The adapter is the one that moves the drone now."""
        state = self.state
        # Once it has braked, it is silent until the command to land may leave. Else more messages could hold it up.
        braking = isinstance(state, Landing) and state.stop.until is not None
        return self._is_ours() and (braking or isinstance(state, TakingOff | Moving | Holding | Hovering))

    def _restart_after_jump(self, new_position):
        """PX4 does not correct its smoother after a jump. Give it the present state with three position
        messages, and no goal in between. The fourth brings whatever target is valid then."""
        if not self._steers() or self._touches_ground():
            self.restart = 0
            return
        if self.jump:
            self.restart = 4
        if self.restart and new_position and not self._command_just_left():
            self.restart -= 1
            if self.restart:
                p = self.position
                self.out.append(RestartSetpoint(p.position, p.velocity, p.heading))
            else:
                self._send_target()

    def _send_target(self):
        state = self.state
        match state:
            case TakingOff():
                on_ground = self._touches_ground()
                heading = None if on_ground else self._heading_to_command()
                target = state.target if self._is_ours() else state.ground
                speed = min(state.climb_speed, self._vertical_limit(target[2] - self._here()[2]))
                self._send_goto(target, heading, max_vertical_speed=speed)
            case Moving():
                speeds = *self._fitted_speeds(state), state.speeds[2]
                self._send_goto(state.target, self._heading_to_command(), *speeds)
            case _:
                self._send_goto(state.stop.point, self._heading_to_command())

    def _vertical_limit(self, way):
        """way: the height that is left, up or down. A drone that has passed its target has to turn round."""
        limits = self.mission.limits
        return limits.max_climb_speed if way >= 0 else limits.max_descent_speed

    def _fitted_speeds(self, state):
        """The movement that would end first, sideways or vertical, gets a lower speed, so that both end together.

        PX4 keeps two speeds and no line. This looks at what is left from here, each time, so a drone that was
        pushed away, was still moving when the goal came, or whose map has jumped, flies straight from there.
        """
        x, y, z = sub(state.target, self._here())
        gaps, highest = (math.hypot(x, y), abs(z)), (state.speeds[0], min(state.speeds[1], self._vertical_limit(z)))
        left = max(gap / speed for gap, speed in zip(gaps, highest, strict=True))
        fitted = (gap / left if left else 0.0 for gap in gaps)
        return [min(top, max(speed, SLOWEST)) for speed, top in zip(fitted, highest, strict=True)]

    def _send_goto(self, point, heading=None, *speeds, max_vertical_speed=None):
        limits = speeds or (None, max_vertical_speed, None if heading is None else self.mission.limits.max_yaw_rate)
        self.heading = self.heading if heading is None else heading
        self.out.append(GotoSetpoint(add(self.mission.origin, point), heading, *limits))

    def _heading_to_command(self, state=None):
        """Keep the last commanded heading, or the present one, unless the goal asks for another."""
        state = state or self.state
        angle, face = getattr(state, 'angle', None), getattr(state, 'face', None)
        if face:
            x, y, _ = sub(face, self._here())
            angle = math.atan2(y, x) if math.hypot(x, y) >= self.numbers.face_min_distance else None
        if angle is not None:
            return angle
        return self.position.heading if self.heading is None else self.heading

    def destination(self):
        """Where the running Takeoff or GoTo leads: x, y, z and heading in ``mission``, or None. Only for display."""
        target = getattr(self.state, 'target', None)
        return target and (*target, self._heading_to_command())

    def _send_feedback(self):
        state, speed = self.state, self._speed()
        if self.goal is None or self.position is None:
            return
        height, values = self._here()[2], None
        match state:
            case TakingOff():
                values = {'height': height - state.ground[2]}
            case Moving():
                values = {'distance_remaining': math.dist(self._here(), state.target), 'speed': speed}
            case Holding():
                done = 0.0 if state.settled_since is None else self.position.stamp - state.settled_since
                left = state.goal.duration - done
                values = {'remaining': -1.0 if state.goal.until_replaced else left, 'speed': speed}
            case Landing():
                values = {'height': height, 'descent_speed': -self.position.velocity[2]}
        if values:
            self.out.append(Feedback(self.goal, values))

    # ---- facts about the drone ----
    def _here(self):
        """Its place in ``mission``."""
        return sub(self.position.position, self.mission.origin)

    def _speed(self):
        return math.hypot(*self.position.velocity) if self.position else math.nan

    def _slow(self):
        return self._speed() < self.numbers.slow

    def _touches_ground(self):
        return self.landed is None or self.landed.landed

    # ---- answers ----
    def _answer(self, code, text):
        """End the current goal, if there is one. Whoever calls this leaves the phase."""
        if self.goal is not None:
            self._result(self.goal, code, text)

    def _result(self, goal, code, text):
        pose = None
        if self.mission and self.position and not self._position_lost():
            pose = (*self._here(), self.position.heading)
        self.out.append(Result(goal, code, text, pose))

    def _reply(self, request, accepted, code, text, *, on_ground=False, limits=None):
        self.out.append(Reply(request, accepted, code, text, on_ground, limits))

    def _report(self, level, code, text):
        self.out.append(Report(level, code, text))

    def vehicle_state(self):
        """What VehicleState says now. Call it after a step."""
        s, p, mission, state = self.status, self.position, self.mission, self.state
        running = self.now is not None and not self._clock_stopped()
        located = running and self._age(p) <= self.numbers.position_max_age
        preparing = isinstance(state, Preparing)
        why = 'nothing received from PX4' if self.now is None else self._why_not_ready()
        if not why and isinstance(state, HandedOver):
            why = f'the adapter is silent: {self.detail}'
        if self.now is None or not self._safe():
            ground = Ground.UNKNOWN
        elif why:
            ground = Ground.SAFE
        else:
            ready = preparing and not self._why_px4_will_not_arm()
            ground = Ground.READY_TO_ARM if ready else Ground.CAN_BE_PREPARED
        if not running or self._age(s) > self.numbers.status_max_age:
            control = Control.UNKNOWN
        elif not s.armed:
            control = Control.NOBODY
        elif self._is_ours():
            control = Control.ADAPTER if s.nav == Nav.OFFBOARD else Control.PX4  # PX4 lands it for us
        else:
            code, _ = self._who('')  # what PX4 shows now
            if code == Code.TAKEN_OVER and s.arm_reason in PILOT_REASONS:
                code = Code.PILOT_TOOK_OVER
            if code == Code.TAKEN_OVER:
                code = getattr(state, 'code', None)  # it does not say, so whoever took over
            control = {Code.PILOT_TOOK_OVER: Control.PILOT, Code.PX4_FAILSAFE: Control.PX4}.get(code, Control.UNKNOWN)
        return VehicleState(
            mission_id=mission.id if mission else '',
            last_mission_id=self.last_mission[0],
            last_mission_code=self.last_mission[1],
            phase=self.phase,
            mission_ending=bool(mission and mission.ending),
            mission_ending_code=mission.ending[0] if mission and mission.ending else Code.OK,
            ground=ground,
            not_ready_reason=self._why_px4_will_not_arm() if preparing and not why else why,
            control=control,
            px4_connected=self.now is not None and not self._data_lost(),
            armed=bool(s and s.armed),
            position_valid=located and not self._position_lost(),
            heading_valid=located and math.isfinite(p.heading) and p.heading_aligned,
            dead_reckoning=bool(p and p.dead_reckoning),
            estimate_epoch=self.epoch,
            last_jump=self.last_jump,
            battery=self.battery.level if self.battery else BatteryLevel.UNKNOWN,
            battery_remaining=self.battery.remaining if self.battery else math.nan,
            last_sequence=mission.last_sequence if mission else 0,
            detail=self.detail,
        )


# ---- small helpers ----
def add(a, b):
    return tuple(x + y for x, y in zip(a, b, strict=True))


def sub(a, b):
    return tuple(x - y for x, y in zip(a, b, strict=True))


def wrap(angle):
    return math.remainder(angle, 2 * math.pi)


RELATIVE_MARGIN = 1e-6


def above(value, limit):
    """Messages carry 32-bit numbers, so a value equal to the limit may arrive a hair above it."""
    return value > limit + RELATIVE_MARGIN * max(1.0, abs(limit))


def need_numbers(**values):
    """Refuse a field that is not finite, or negative where 0 means the default."""
    for name, value in values.items():
        if not math.isfinite(value) or (value < 0 and name != 'heading'):
            raise Refused(Code.INVALID_REQUEST, f'{name} is {value}')


def pick_speed(name, asked, default, limit):
    if above(asked, limit):
        raise Refused(Code.OUTSIDE_LIMITS, f'{name} speed {asked:g} is above the limit of {limit:g}')
    return asked or min(default, limit)
