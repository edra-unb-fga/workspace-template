"""Plain types for the flight core: its numbers, what goes in and what comes out. No ROS.

Every position, velocity and angle uses one of these frames. All are level: z points up.

- ``map``: PX4's local frame, turned to x east, y north, z up. It can jump.
- ``mission``: the same axes, starting where the drone stood when the mission began.
- ``takeoff``: the origin of ``mission``, x along the drone's heading at that moment, y left.
- ``body_level``: the drone itself, x forward, y left.

Angles are in radians, anticlockwise from x. Only the ROS shell knows PX4's north/east/down.
Times are seconds. A ``stamp`` is when PX4 (or the sender of a goal) measured something, in flight time.
"""

import math
from dataclasses import dataclass, field
from enum import IntEnum
from typing import ClassVar

Vector = tuple[float, float, float]


@dataclass(frozen=True)
class Numbers:
    """Every limit and default of the contract, for the x500. A vehicle replaces what differs, see vehicle.py.

    The same values are in vehicles/x500.yaml, and a test compares the two.
    """

    # Speeds of a goal that names none (m/s, rad/s).
    default_horizontal_speed: float = 2.0
    default_vertical_speed: float = 1.0
    default_yaw_rate: float = math.radians(45)

    # What the vehicle allows.
    max_horizontal_speed: float = 5.0
    max_climb_speed: float = 2.0
    max_descent_speed: float = 1.5
    max_yaw_rate: float = math.radians(60)  # PX4's default for MPC_YAWRAUTO_MAX
    max_radius: float = 50.0
    min_height: float = 0.3
    max_height: float = 20.0
    low_height: float = 1.0
    low_sideways: float = 1.0
    low_speed: float = 0.5
    min_takeoff_height: float = 1.0

    # Arriving.
    tolerance: float = 0.4
    max_tolerance: float = 1.0  # the loosest that a goal may ask for
    slow: float = 0.3
    settle_time: float = 1.0
    heading_tolerance: float = math.radians(6)
    timeout_factor: float = 2.0
    timeout_extra: float = 10.0
    face_min_distance: float = 0.5

    # Braking: stop at p + v * (speed / divisor + lead).
    brake_divisor: float = 6.0
    brake_lead: float = 0.6
    brake_limit: float = 10.0

    # How old PX4's data may be.
    position_max_age: float = 0.5
    status_max_age: float = 2.5
    status_max_age_to_land: float = 1.0
    landed_max_age: float = 3.5
    clock_stopped_after: float = 10.0  # on the computer's own clock
    stamp_max_lead: float = 0.25
    body_level_max_age: float = 0.5

    # Position jumps up to this size are small.
    small_jump_sideways: float = 1.0
    small_jump_height: float = 0.3

    # Starting and landing.
    heartbeat_before_offboard: float = 1.2
    prepare_limit: float = 10.0
    command_answer: float = 5.0
    disarm_every: float = 1.0
    quiet_after_start: float = 5.0
    land_mode_limit: float = 3.0
    land_log_after: float = 60.0

    # Waiting limits. None turns one off.
    mission_dead_after: float | None = 5.0
    hover_limit: float | None = 30.0
    hover_warning: float = 20.0
    supervisor: str = 'nobody'

    CAN_BE_OFF: ClassVar[tuple[str, ...]] = ('mission_dead_after', 'hover_limit')

    @classmethod
    def of(cls, parameters):
        """From ROS parameters. One of those cannot be empty, so 0 turns a waiting limit off."""
        return cls(**parameters | {name: parameters[name] or None for name in cls.CAN_BE_OFF})


class Phase(IntEnum):
    """VehicleState.PHASE_*"""

    IDLE = 0
    WAITING = 1
    PREPARING = 2
    TAKING_OFF = 3
    MOVING = 4
    HOLDING = 5
    HOVERING = 6
    LANDING = 7
    HANDED_OVER = 8


class Ground(IntEnum):
    """VehicleState.GROUND_*"""

    UNKNOWN = 0
    SAFE = 1
    CAN_BE_PREPARED = 2
    READY_TO_ARM = 3


class Control(IntEnum):
    """VehicleState.CONTROL_*"""

    NOBODY = 0
    ADAPTER = 1
    PILOT = 2
    PX4 = 3
    UNKNOWN = 4


class BatteryLevel(IntEnum):
    """VehicleState.BATTERY_*"""

    UNKNOWN = 0
    OK = 1
    LOW = 2
    CRITICAL = 3


class Code(IntEnum):
    """FlightCode"""

    OK = 0
    INVALID_REQUEST = 100
    WRONG_MISSION = 101
    OUT_OF_ORDER = 102
    WRONG_PHASE = 103
    UNKNOWN_FRAME = 104
    OUTSIDE_LIMITS = 105
    NOT_READY = 106
    NOT_IN_CONTROL = 107
    CANCELLED = 200
    REPLACED = 201
    TIMEOUT = 202
    POSITION_JUMP = 203
    PREPARATION_FAILED = 204
    DID_NOT_TAKE_OFF = 205
    PILOT_TOOK_OVER = 300
    PX4_FAILSAFE = 301
    TAKEN_OVER = 302
    PX4_DATA_LOST = 303
    POSITION_LOST = 304
    LANDED_UNEXPECTEDLY = 305
    LAND_NOW = 306
    MISSION_ENDED = 307
    MISSION_PROGRAM_DEAD = 308
    HOVERED_TOO_LONG = 309
    ARM_NOT_ANSWERED = 310
    LAND_NOT_CONFIRMED = 311
    MAP_LOST = 312


# ---- time ----
@dataclass(frozen=True)
class Clock:
    """now: flight time, for every limit. real: the computer's steady clock, to see that now has stopped, and for the
    distance between a command and other messages.

    unreadable: why the shell cannot turn PX4's stamps into flight time, or empty. It gives none of them then.
    """

    now: float
    real: float
    unreadable: str = ''


@dataclass(frozen=True)
class Tick:
    """Input: time to send. The shell gives one about 20 times a second, on the computer's own clock."""


# ---- PX4 data. Each message gets a step of its own ----
class Nav(IntEnum):
    """The values of VehicleStatus.nav_state that the core knows. Any other one means somebody else flies."""

    OFFBOARD = 14
    DESCEND = 12
    LAND = 18


class Why(IntEnum):
    """VehicleStatus.ARM_DISARM_REASON_*"""

    STICK_GESTURE = 1
    RC_SWITCH = 2
    COMMAND_INTERNAL = 3
    COMMAND_EXTERNAL = 4  # a command from outside PX4, as ours are
    LANDING = 6
    UNUSED = 7  # armed, but never left the ground
    KILL_SWITCH = 8
    RC_BUTTON = 13
    FAILSAFE = 14


@dataclass(frozen=True)
class Status:
    """VehicleStatus. selected_mode is nav_state_user_intention.

    armed_since and mode_since are armed_time and nav_state_timestamp as PX4 sends them, not converted to flight
    time. They are only compared with themselves: another value means that PX4 armed again, or left the mode and
    came back, also if no status said so.
    boot changes when PX4 has started again, and means nothing else. PX4 does not send it: the shell counts it, from
    PX4's own clock running backwards, or from an arming reason that PX4 has forgotten.
    """

    stamp: float
    armed: bool
    nav: int
    selected_mode: int = 0
    failsafe: bool = False
    pilot_took_over: bool = False  # failsafe_and_user_took_over
    checks_pass: bool = False
    arm_reason: int = 0
    disarm_reason: int = 0
    armed_since: float = 0.0
    mode_since: float = 0.0
    boot: int = 0


@dataclass(frozen=True)
class Landed:
    """VehicleLandDetected"""

    stamp: float
    landed: bool


@dataclass(frozen=True)
class Position:
    """VehicleLocalPosition, turned to ``map``. A delta is new minus old, and belongs to the newest reset.

    valid: PX4 marks position, height and both speeds as valid.
    heading_aligned: EstimatorStatusFlags.cs_yaw_align.
    ros_stamp: the same moment as other programs name it. The core only keeps it, for the shell.
    """

    stamp: float
    position: Vector
    velocity: Vector
    heading: float
    valid: bool = True
    heading_aligned: bool = True
    dead_reckoning: bool = False
    sideways_resets: int = 0
    sideways_delta: tuple[float, float] = (0.0, 0.0)
    height_resets: int = 0
    height_delta: float = 0.0
    heading_resets: int = 0
    ros_stamp: float = 0.0


@dataclass(frozen=True)
class Battery:
    """PX4's combined warning. The shell passes CRITICAL for every level above it, and for an unhealthy battery."""

    stamp: float
    level: BatteryLevel
    remaining: float = math.nan


class Sender(IntEnum):
    """Each command has a sender number of its own, and PX4's answer repeats it."""

    OFFBOARD = 191
    ARM = 192
    DISARM = 193
    LAND = 194


@dataclass(frozen=True)
class Ack:
    """VehicleCommandAck. sender: target_component. result: PX4's number."""

    ACCEPTED: ClassVar[int] = 0
    REFUSED: ClassVar[tuple[int, ...]] = (1, 2, 3, 4, 6)  # for now, for good, unknown command, failed, cancelled
    IN_PROGRESS: ClassVar[int] = 5  # no answer yet

    stamp: float
    sender: int
    result: int


FROM_PX4 = (Status, Landed, Position, Battery, Ack)


# ---- goals ----
@dataclass(frozen=True)
class Point:
    """PointStamped. frame: mission, takeoff or body_level. Only body_level needs the stamp."""

    frame: str
    x: float
    y: float
    z: float
    stamp: float | None = None


class Heading(IntEnum):
    """GoTo.HEADING_*"""

    KEEP = 0
    ANGLE = 1
    FACE_POINT = 2
    FACE_PATH = 3


@dataclass(frozen=True)
class Takeoff:
    mission_id: str
    sequence: int
    height: float
    max_climb_speed: float = 0.0
    timeout: float = 0.0


@dataclass(frozen=True)
class GoTo:
    mission_id: str
    sequence: int
    target: Point
    heading_mode: int = Heading.KEEP
    heading: float = 0.0
    face_point: Point | None = None
    max_horizontal_speed: float = 0.0
    max_vertical_speed: float = 0.0
    max_yaw_rate: float = 0.0
    tolerance: float = 0.0
    settle_time: float = 0.0
    timeout: float = 0.0


@dataclass(frozen=True)
class Hold:
    mission_id: str
    sequence: int
    duration: float = 0.0
    until_replaced: bool = False


@dataclass(frozen=True)
class Land:
    mission_id: str
    sequence: int


Goal = Takeoff | GoTo | Hold | Land


# ---- other requests ----
@dataclass(frozen=True)
class Limits:
    """FlightLimits. 0 means the vehicle's."""

    max_horizontal_speed: float = 0.0
    max_climb_speed: float = 0.0
    max_descent_speed: float = 0.0
    max_yaw_rate: float = 0.0
    max_radius: float = 0.0
    set_heights: bool = False
    min_height: float = 0.0
    max_height: float = 0.0


@dataclass(frozen=True)
class BeginMission:
    mission_id: str
    limits: Limits = field(default_factory=Limits)


@dataclass(frozen=True)
class EndMission:
    mission_id: str
    completed: bool = True
    reason: str = ''


@dataclass(frozen=True)
class LandNow:
    reason: str = ''


@dataclass(frozen=True)
class Cancel:
    """The ROS action cancel of one goal."""

    mission_id: str
    sequence: int


@dataclass(frozen=True)
class MissionProgress:
    """stamp: when that tick was completed, in flight time. 0: not set, so it is no sign of life."""

    mission_id: str
    completed_ticks: int
    cancelled_through: int = 0
    stamp: float = 0.0


# ---- what the core sends to PX4 ----
@dataclass(frozen=True)
class Heartbeat:
    """OffboardControlMode, position control."""


@dataclass(frozen=True)
class GotoSetpoint:
    """GotoSetpoint in ``map``. None: not controlled, or no limit of our own."""

    position: Vector
    heading: float | None = None
    max_horizontal_speed: float | None = None
    max_vertical_speed: float | None = None
    max_yaw_rate: float | None = None


@dataclass(frozen=True)
class RestartSetpoint:
    """TrajectorySetpoint in ``map`` with the present state, so PX4 starts again after a jump. The rest is NaN."""

    position: Vector
    velocity: Vector
    heading: float


@dataclass(frozen=True)
class SelectOffboard:
    sender: ClassVar[int] = Sender.OFFBOARD


@dataclass(frozen=True)
class Arm:
    sender: ClassVar[int] = Sender.ARM


@dataclass(frozen=True)
class Disarm:
    """A normal disarm. There is no forced one."""

    sender: ClassVar[int] = Sender.DISARM


@dataclass(frozen=True)
class AskToLand:
    """NAV_LAND"""

    sender: ClassVar[int] = Sender.LAND


PX4_COMMANDS = (SelectOffboard, Arm, Disarm, AskToLand)
TO_PX4 = (Heartbeat, GotoSetpoint, RestartSetpoint, *PX4_COMMANDS)


# ---- what the core answers ----
@dataclass(frozen=True)
class Result:
    """The end of a goal, exactly once for each. final_pose: x, y, z and heading in ``mission``."""

    goal: Goal
    code: Code
    message: str
    final_pose: tuple[float, float, float, float] | None = None


@dataclass(frozen=True)
class Feedback:
    """values: the feedback fields of that action, by name."""

    goal: Goal
    values: dict[str, float]


@dataclass(frozen=True)
class Reply:
    """The answer to BeginMission, EndMission, LandNow or Cancel."""

    request: BeginMission | EndMission | LandNow | Cancel
    accepted: bool
    code: Code
    message: str
    on_ground: bool = False
    limits: Limits | None = None


@dataclass(frozen=True)
class Report:
    """Something people must see. level: warning or error. Automated tests fail on an error."""

    level: str
    code: Code
    message: str


@dataclass(frozen=True)
class VehicleState:
    """VehicleState.msg, without its header."""

    mission_id: str
    last_mission_id: str
    last_mission_code: Code
    phase: Phase
    mission_ending: bool
    mission_ending_code: Code
    ground: Ground
    not_ready_reason: str
    control: Control
    px4_connected: bool
    armed: bool
    position_valid: bool
    heading_valid: bool
    dead_reckoning: bool
    estimate_epoch: int
    last_jump: float | None
    battery: BatteryLevel
    battery_remaining: float
    last_sequence: int
    detail: str
