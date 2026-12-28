"""A stand-in for PX4 that speaks its real messages over ROS, and a mission program to fly it with.

PX4 itself is the simulated one of flight_world. This file only puts its topics around it. The conversions between
PX4's frames and ROS's are written out by hand here, on purpose: a mistake in the node's own conversion must not
cancel itself out. The node runs as the real program, in a process of its own.
"""

import math
import os
import signal
import subprocess
import sys
import time
from dataclasses import dataclass, field

import rclpy
from action_msgs.msg import GoalStatus
from flight_interfaces.action import GoTo, Hold, Land, Takeoff
from flight_interfaces.msg import MissionProgress, VehicleState
from flight_interfaces.srv import BeginMission, EndMission, LandNow
from flight_world import Px4, ft
from nav_msgs.msg import Odometry
from px4_msgs.msg import (
    BatteryStatus,
    EstimatorStatusFlags,
    FailsafeFlags,
    GotoSetpoint,
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleCommandAck,
    VehicleLandDetected,
    VehicleLocalPosition,
    VehicleOdometry,
    VehicleStatus,
)
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage

import edra_pytest

STEP = 0.01  # s of flight time
SOURCE = str(edra_pytest.repo_root() / 'src/px4_flight_adapter')
RUN = f'import sys; sys.path.insert(0, {SOURCE!r}); from px4_flight_adapter import flight_node; '
BEST_EFFORT = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)
OFFSET = 3000  # us between a measurement of PX4 and its message


def spoil(what):
    """Python that makes one place in the node fail, to put between the import and main()."""
    return f"""
def fail(*args, **kwargs):
    raise RuntimeError('broken on purpose')
{what}
"""


class NodeProcess:
    """flight_node, as it runs on a drone."""

    def __init__(self, domain, *parameters, before=''):
        command = [sys.executable, '-c', RUN + before + '\nflight_node.main()', '--ros-args']
        for argument in parameters:
            command += ['-p', argument]
        self.process = subprocess.Popen(
            command, env={**os.environ, 'ROS_DOMAIN_ID': str(domain)}, stderr=subprocess.PIPE, text=True
        )

    def stop(self, how=signal.SIGINT):
        """Returns its exit code and what it logged."""
        if self.process.poll() is None:
            self.process.send_signal(how)
        try:
            _, log = self.process.communicate(timeout=10)
        except subprocess.TimeoutExpired:
            self.process.kill()
            _, log = self.process.communicate()
        return self.process.returncode, log


def px4_heading(east_heading):
    """Clockwise from north."""
    return math.remainder(math.radians(90) - east_heading, 2 * math.pi)


def px4_quaternion(roll, pitch, yaw):
    """w x y z of yaw, then pitch, then roll, as in any book on aircraft."""
    cr, sr, cp, sp = math.cos(roll / 2), math.sin(roll / 2), math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return [
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ]


@dataclass
class Seen:
    """What came from the node, each with the flight time and the real time of its arrival."""

    sent: list = field(default_factory=list)  # to PX4
    states: list = field(default_factory=list)
    odometry: list = field(default_factory=list)
    tf: list = field(default_factory=list)


class StandIn:
    """PX4, the simulator's clock and a mission program. All of it runs in the test's own thread."""

    def __init__(self, domain, speed=3.0, simulated=True, *, quiet_after_start=None):
        self.quiet_after_start = quiet_after_start
        self.domain, self.speed = domain, speed  # speed: flight seconds in one real second
        # Otherwise as on a real drone: no /clock, PX4 stamps with the time since its start, and speed must be 1.
        self.simulated = simulated
        self.stamps_from = 0.0  # s. PX4's own clock is right at 0
        self.flight_node = None
        self.context = rclpy.Context()
        rclpy.init(context=self.context, domain_id=domain)
        self.node = rclpy.create_node('px4_stand_in', context=self.context)
        self.executor = rclpy.executors.SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.px4, self.seen = Px4(), Seen()
        self.silent = set()  # message types that PX4 does not send
        self.clock_runs = True
        self.roll = self.pitch = 0.0
        self.on_step = None  # called after each step of the world, for whoever wants to remember the truth
        self.beat, self.due = 0, time.monotonic()
        self.mission_id, self.sequence, self.ticks, self.alive = '', 0, 0, True
        self._topics()

    def _topics(self):
        node = self.node

        def out(kind, name):
            return node.create_publisher(kind, f'/fmu/out/{name}', BEST_EFFORT)

        self.pubs = {
            VehicleStatus: out(VehicleStatus, 'vehicle_status_v4'),
            VehicleLocalPosition: out(VehicleLocalPosition, 'vehicle_local_position_v1'),
            VehicleLandDetected: out(VehicleLandDetected, 'vehicle_land_detected'),
            VehicleOdometry: out(VehicleOdometry, 'vehicle_odometry'),
            VehicleCommandAck: out(VehicleCommandAck, 'vehicle_command_ack_v1'),
            EstimatorStatusFlags: out(EstimatorStatusFlags, 'estimator_status_flags'),
            FailsafeFlags: out(FailsafeFlags, 'failsafe_flags'),
            BatteryStatus: out(BatteryStatus, 'battery_status_v1'),
            Clock: node.create_publisher(Clock, '/clock', 10),
        }
        for kind, name, read in (
            (OffboardControlMode, 'offboard_control_mode', self._read_heartbeat),
            (GotoSetpoint, 'goto_setpoint', self._read_goto),
            (TrajectorySetpoint, 'trajectory_setpoint', self._read_trajectory),
            (VehicleCommand, 'vehicle_command', self._read_command),
        ):
            node.create_subscription(kind, f'/fmu/in/{name}', self._reader(read), BEST_EFFORT)
        for kind, name, kept in (
            (VehicleState, 'flight/state', self.seen.states),
            (Odometry, 'flight/odometry', self.seen.odometry),
            (TFMessage, '/tf', self.seen.tf),
        ):
            node.create_subscription(kind, name, lambda msg, kept=kept: self._keep(kept, msg), 50)
        self.progress = node.create_publisher(MissionProgress, 'flight/mission_progress', 10)
        self.actions = {
            kind: ActionClient(node, kind, f'flight/{name}')
            for kind, name in ((Takeoff, 'takeoff'), (GoTo, 'go_to'), (Hold, 'hold'), (Land, 'land'))
        }
        self.services = {
            kind: node.create_client(kind, f'flight/{name}')
            for kind, name in ((BeginMission, 'begin_mission'), (EndMission, 'end_mission'), (LandNow, 'land_now'))
        }

    def start(self, *parameters, before=''):
        """Start the node, and wait until it says something."""
        clock = f'use_sim_time:={str(self.simulated).lower()}'
        if self.quiet_after_start is not None:
            parameters = (*parameters, f'quiet_after_start:={self.quiet_after_start}')
        self.flight_node = NodeProcess(self.domain, clock, *parameters, before=before)
        heard = len(self.seen.states)

        def said():
            assert self.flight_node.process.poll() is None, 'the node has ended'
            return len(self.seen.states) > heard

        self.run(60.0, until=said)

    def close(self):
        code, log = self.flight_node.stop() if self.flight_node else (0, '')
        self.flight_node = None
        self.executor.shutdown()
        self.node.destroy_node()
        rclpy.shutdown(context=self.context)
        assert code == 0, log

    # ---- what the node sends ----
    def _keep(self, kept, msg):
        kept.append((self.px4.time, time.monotonic(), msg))

    def _reader(self, read):
        def received(msg):
            assert msg.timestamp == 0, msg  # PX4 puts in the moment of arrival
            self._keep(self.seen.sent, msg)
            if self.px4.answers_commands:
                self.px4.receive(read(msg))

        return received

    def _read_heartbeat(self, msg):
        others = (
            msg.velocity,
            msg.acceleration,
            msg.attitude,
            msg.body_rate,
            msg.thrust_and_torque,
            msg.direct_actuator,
        )
        assert msg.position and not any(others), msg
        return ft.Heartbeat()

    def _read_goto(self, msg):
        north, east, down = map(float, msg.position)
        return ft.GotoSetpoint(
            (east, north, -down),
            math.radians(90) - msg.heading if msg.flag_control_heading else None,
            msg.max_horizontal_speed if msg.flag_set_max_horizontal_speed else None,
            msg.max_vertical_speed if msg.flag_set_max_vertical_speed else None,
            msg.max_heading_rate if msg.flag_set_max_heading_rate else None,
        )

    def _read_trajectory(self, msg):
        assert all(map(math.isnan, (*msg.acceleration, *msg.jerk, msg.yawspeed))), msg
        north, east, down = map(float, msg.position)
        v_north, v_east, v_down = map(float, msg.velocity)
        return ft.RestartSetpoint((east, north, -down), (v_east, v_north, -v_down), math.radians(90) - msg.yaw)

    def _read_command(self, msg):
        assert (msg.target_system, msg.target_component, msg.from_external) == (1, 1, True), msg
        match msg.command, msg.param1, msg.param2:
            case VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0:
                order = ft.SelectOffboard()
            case VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0, 0.0:
                order = ft.Arm()
            case VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0, 0.0:
                order = ft.Disarm()
            case VehicleCommand.VEHICLE_CMD_NAV_LAND, 0.0, 0.0:
                order = ft.AskToLand()
            case _:
                raise AssertionError(f'PX4 does not know this one: {msg}')
        assert msg.source_component == order.sender
        return order

    def sent(self, *kinds, since=0.0):
        """(flight time, message) of what the node sent to PX4."""
        return [(at, msg) for at, _, msg in self.seen.sent if at >= since and isinstance(msg, kinds or object)]

    # ---- what PX4 sends ----
    def send(self, msg):
        if type(msg) not in self.silent:
            for name in ('timestamp', 'timestamp_sample'):
                if getattr(msg, name, 0):
                    setattr(msg, name, getattr(msg, name) + round(self.stamps_from * 1e6))
            self.pubs[type(msg)].publish(msg)

    def stamp(self):
        return round(self.px4.time * 1e6)

    def as_px4(self, item):
        """The PX4 message that says this."""
        us = round(item.stamp * 1e6)
        match item:
            case ft.Status():
                return VehicleStatus(
                    timestamp=us,
                    arming_state=2 if item.armed else 1,
                    nav_state=item.nav,
                    nav_state_user_intention=item.selected_mode,
                    failsafe=item.failsafe,
                    failsafe_and_user_took_over=item.pilot_took_over,
                    pre_flight_checks_pass=item.checks_pass,
                    latest_arming_reason=item.arm_reason,
                    latest_disarming_reason=item.disarm_reason,
                    armed_time=round(item.armed_since * 1e6),
                    nav_state_timestamp=round(item.mode_since * 1e6),
                )
            case ft.Landed():
                return VehicleLandDetected(timestamp=us, landed=item.landed)
            case ft.Ack():
                asked = {191: 176, 192: 400, 193: 400, 194: 21}[item.sender]
                return VehicleCommandAck(
                    timestamp=us, command=asked, target_system=1, target_component=item.sender, result=item.result
                )
            case ft.Battery():
                level = {ft.BatteryLevel.OK: 0, ft.BatteryLevel.LOW: 1, ft.BatteryLevel.CRITICAL: 2}[item.level]
                return FailsafeFlags(timestamp=us, battery_warning=level)
            case ft.Position():
                east, north, up = item.position
                v_east, v_north, v_up = item.velocity
                return VehicleLocalPosition(
                    timestamp=us + OFFSET,
                    timestamp_sample=us,
                    xy_valid=item.valid,
                    z_valid=item.valid,
                    v_xy_valid=item.valid,
                    v_z_valid=item.valid,
                    x=north,
                    y=east,
                    z=-up,
                    vx=v_north,
                    vy=v_east,
                    vz=-v_up,
                    heading=px4_heading(item.heading),
                    xy_reset_counter=item.sideways_resets,
                    delta_xy=[item.sideways_delta[1], item.sideways_delta[0]],
                    z_reset_counter=item.height_resets,
                    delta_z=-item.height_delta,
                    heading_reset_counter=item.heading_resets,
                )

    def odometry(self):
        px4 = self.px4
        (east, north, up), (v_east, v_north, v_up) = px4.estimate(), px4.velocity
        return VehicleOdometry(
            timestamp=self.stamp() + OFFSET,
            timestamp_sample=self.stamp(),
            pose_frame=VehicleOdometry.POSE_FRAME_NED,
            position=[north, east, -up],
            q=px4_quaternion(self.roll, self.pitch, px4_heading(px4.heading_estimate())),
            velocity_frame=VehicleOdometry.VELOCITY_FRAME_NED,
            velocity=[v_north, v_east, -v_up],
            angular_velocity=[0.0, 0.0, 0.0],
            position_variance=[0.01, 0.02, 0.03],
            orientation_variance=[0.001, 0.002, 0.003],
            velocity_variance=[0.04, 0.05, 0.06],
        )

    # ---- time ----
    def ros_time(self):
        """As the mission program sees it."""
        return Time(seconds=self.px4.time if self.simulated else time.time()).to_msg()

    def step(self):
        """One step of the world, at its real moment. In between, whatever arrives is handled."""
        self.beat += 1
        if self.clock_runs:
            self.px4.advance(STEP)
            if self.simulated:
                self.send(Clock(clock=self.ros_time()))
            if self.on_step:
                self.on_step()
            self.send(self.odometry())
            if self.beat % 2 == 0:  # PX4 sends its position half as often
                if self.beat % 20 == 0:
                    self.send(EstimatorStatusFlags(timestamp=self.stamp(), cs_yaw_align=self.px4.aligned))
                    self.send(BatteryStatus(timestamp=self.stamp(), connected=True, remaining=0.75))
                for item in self.px4.reports():
                    self.send(self.as_px4(item))
        if self.beat % 10 == 0 and self.alive and self.mission_id:
            self.ticks += 1
            msg = MissionProgress(mission_id=self.mission_id, completed_ticks=self.ticks)
            msg.header.stamp = self.ros_time()
            self.progress.publish(msg)
        # On a busy computer the world runs slower. Without time to read, what the node sends would pile up here.
        # Not on a real drone, whose clock runs on.
        least = STEP / self.speed / 2 if self.simulated else -0.05
        self.due = max(self.due + STEP / self.speed, time.monotonic() + least)
        while (left := self.due - time.monotonic()) > 0:
            self.executor.spin_once(timeout_sec=left)
        self.executor.spin_once(timeout_sec=0)

    def run(self, seconds, until=None):
        """Flight seconds. With until: at most so many, and it must happen."""
        for _ in range(round(seconds / STEP)):
            self.step()
            if until and until():
                return
        assert until is None, f'did not happen within {seconds} s: {self.state}'

    # ---- the mission program ----
    @property
    def state(self):
        return self.seen.states[-1][2] if self.seen.states else None

    def phase(self, name):
        return lambda: self.state is not None and self.state.phase == getattr(VehicleState, f'PHASE_{name}')

    def answer(self, future, seconds=10.0):
        self.run(seconds, until=future.done)
        return future.result()

    def call(self, kind, **fields):
        return self.answer(self.services[kind].call_async(kind.Request(**fields)))

    def begin(self, mission_id='m1', **limits):
        """Wait until the drone can be prepared, then begin."""
        self.run(
            30.0, until=lambda: self.state is not None and self.state.ground == VehicleState.GROUND_CAN_BE_PREPARED
        )
        request = BeginMission.Request(mission_id=mission_id)
        for name, value in limits.items():
            setattr(request.limits, name, value)
        reply = self.answer(self.services[BeginMission].call_async(request))
        assert reply.accepted, reply
        self.mission_id, self.sequence, self.ticks = mission_id, 0, 0
        return reply

    def goal(self, kind, sequence=None, **fields):
        """Send a goal. Returns its Flown as soon as ROS has accepted it."""
        self.sequence = sequence or self.sequence + 1
        goal = kind.Goal(mission_id=self.mission_id, sequence=self.sequence, **fields)
        flown = Flown(self, goal)
        future = self.actions[kind].send_goal_async(goal, feedback_callback=flown.on_feedback)
        flown.handle = self.answer(future)
        assert flown.handle.accepted
        flown.result = flown.handle.get_result_async()
        return flown

    def go_to(self, x, y, z, frame='mission', stamp=0.0, sequence=None, **fields):
        goal = GoTo.Goal()
        goal.target.header.frame_id = frame
        goal.target.header.stamp.sec, goal.target.header.stamp.nanosec = divmod(round(stamp * 1e9), 1_000_000_000)
        goal.target.point.x, goal.target.point.y, goal.target.point.z = map(float, (x, y, z))
        return self.goal(GoTo, sequence, target=goal.target, **fields)

    def take_off(self, height=3.0):
        flown = self.goal(Takeoff, height=height)
        flown.ends('OK')
        return flown


class Flown:
    """One goal of the mission program."""

    def __init__(self, world, goal):
        self.world, self.goal, self.feedback = world, goal, []
        self.handle = self.result = None

    def on_feedback(self, msg):
        self.feedback.append(msg.feedback)

    def ends(self, code, seconds=60.0):
        """Wait for its end and compare the code. ROS's own word for the end has to fit."""
        answer = self.world.answer(self.result, seconds)
        assert answer.result.code == ft.Code[code], answer
        assert answer.result.message
        words = {
            'OK': (GoalStatus.STATUS_SUCCEEDED,),
            'CANCELLED': (GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED),
        }
        assert answer.status in words.get(code, (GoalStatus.STATUS_ABORTED,)), answer
        return answer

    def cancel(self):
        return self.world.answer(self.handle.cancel_goal_async())
