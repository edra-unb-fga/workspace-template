"""The single owner of PX4 Offboard messages and the bounded flight actions."""

import math
import time
from dataclasses import dataclass
from threading import Lock

import rclpy
from flight_interfaces.action import GoTo, Land, Takeoff
from flight_interfaces.msg import FlightState
from flight_interfaces.srv import BeginExecution, FinishExecution
from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleCommandAck,
    VehicleLandDetected,
    VehicleLocalPosition,
    VehicleStatus,
)
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.task import Future

from .control_lease import (
    action_live,
    coherent_disarm,
    handoff_live,
    landed_fresh,
    offboard_stream_ready,
    source_fresh,
    telemetry_fresh,
)
from .execution import ExecutionContext
from .frames import ned_to_enu
from .goals import valid_goto, valid_land, valid_takeoff

PX4_RECOVERY_NAV_STATES = (
    VehicleStatus.NAVIGATION_STATE_AUTO_LAND,
    VehicleStatus.NAVIGATION_STATE_AUTO_RTL,
    VehicleStatus.NAVIGATION_STATE_DESCEND,
    VehicleStatus.NAVIGATION_STATE_TERMINATION,
)


def versioned_px4_topic(base_topic, msg_cls):
    version = getattr(msg_cls, 'MESSAGE_VERSION', 0)
    return f'{base_topic}_v{version}' if version else base_topic


OFFBOARD_CONTROL_MODE_TOPIC = versioned_px4_topic('/fmu/in/offboard_control_mode', OffboardControlMode)
TRAJECTORY_SETPOINT_TOPIC = versioned_px4_topic('/fmu/in/trajectory_setpoint', TrajectorySetpoint)
VEHICLE_COMMAND_TOPIC = versioned_px4_topic('/fmu/in/vehicle_command', VehicleCommand)
VEHICLE_COMMAND_ACK_TOPIC = versioned_px4_topic('/fmu/out/vehicle_command_ack', VehicleCommandAck)
VEHICLE_STATUS_TOPIC = versioned_px4_topic('/fmu/out/vehicle_status', VehicleStatus)
VEHICLE_LOCAL_POSITION_TOPIC = versioned_px4_topic('/fmu/out/vehicle_local_position', VehicleLocalPosition)
VEHICLE_LAND_DETECTED_TOPIC = versioned_px4_topic('/fmu/out/vehicle_land_detected', VehicleLandDetected)


ARM = VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM
SET_MODE = VehicleCommand.VEHICLE_CMD_DO_SET_MODE
# Use a dedicated sender for entry. An idle Hold ACK is also DO_SET_MODE.
ENTRY_COMPONENT = 191
REJECTED = (
    VehicleCommandAck.VEHICLE_CMD_RESULT_TEMPORARILY_REJECTED,
    VehicleCommandAck.VEHICLE_CMD_RESULT_DENIED,
    VehicleCommandAck.VEHICLE_CMD_RESULT_UNSUPPORTED,
)


@dataclass
class EntryEvidence:
    """One outstanding entry command. Retain its evidence through recovery."""

    pending: int = ARM
    sent_at: float = 0.0
    ack_boundary_us: int = 0
    boundary_us: int = 0
    arm_seen: bool = False
    arm_rejected: bool = False
    mode_sent: bool = False

    def processed(self):
        return not self.pending and (self.arm_seen or self.arm_rejected)


class FlightAdapter(Node):
    def __init__(self):
        super().__init__('flight_adapter')
        self.lock = Lock()
        self.group = ReentrantCallbackGroup()
        out_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.status = self.position = self.landed = None
        self.status_at = self.position_at = self.landed_at = 0.0
        self.execution = None
        self.execution_invalid = False
        self.finish_requested = False
        self.last_released_execution_id = ''
        self.recovery = None
        self.fault = False
        self.detail = 'waiting for PX4'
        self.recovery_timeout = self.declare_parameter('recovery_timeout_s', 60.0).value
        self.state_pub = self.create_publisher(FlightState, '/flight/state', 10)
        self.create_service(BeginExecution, '/flight/begin_execution', self.begin_execution, callback_group=self.group)
        self.create_service(
            FinishExecution, '/flight/finish_execution', self.finish_execution, callback_group=self.group
        )
        self.active = None
        self.reserved = False
        self.hover_target = None
        self.hover_until = 0.0
        self.entry = None
        self.land_sent_at = 0.0
        self.waiters = []
        self.mode_pub = self.create_publisher(OffboardControlMode, OFFBOARD_CONTROL_MODE_TOPIC, 10)
        self.setpoint_pub = self.create_publisher(TrajectorySetpoint, TRAJECTORY_SETPOINT_TOPIC, 10)
        self.command_pub = self.create_publisher(VehicleCommand, VEHICLE_COMMAND_TOPIC, 10)
        self.create_subscription(
            VehicleCommandAck, VEHICLE_COMMAND_ACK_TOPIC, self.on_ack, out_qos, callback_group=self.group
        )
        self.create_subscription(
            VehicleStatus, VEHICLE_STATUS_TOPIC, self.on_status, out_qos, callback_group=self.group
        )
        self.create_subscription(
            VehicleLocalPosition, VEHICLE_LOCAL_POSITION_TOPIC, self.on_position, out_qos, callback_group=self.group
        )
        self.create_subscription(
            VehicleLandDetected, VEHICLE_LAND_DETECTED_TOPIC, self.on_landed, out_qos, callback_group=self.group
        )
        common = {
            'goal_callback': self.goal_callback,
            'cancel_callback': self.cancel_callback,
            'callback_group': self.group,
        }
        self.takeoff_server = ActionServer(self, Takeoff, '/flight/takeoff', self.takeoff, **common)
        self.goto_server = ActionServer(self, GoTo, '/flight/go_to', self.goto, **common)
        self.land_server = ActionServer(self, Land, '/flight/land', self.land, **common)
        # Safety deadlines and cancellation must still advance if Gazebo pauses.
        self.wall_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.1, self.control_tick, clock=self.wall_clock, callback_group=self.group)
        self.create_timer(0.1, self.wake_actions, clock=self.wall_clock, callback_group=self.group)
        self.create_timer(0.2, self.publish_state, clock=self.wall_clock, callback_group=self.group)

    def destroy_node(self):
        for server in (self.takeoff_server, self.goto_server, self.land_server):
            server.destroy()
        return super().destroy_node()

    def wake_actions(self):
        with self.lock:
            waiters, self.waiters = self.waiters, []
        for waiter in waiters:
            if not waiter.done():
                waiter.set_result(None)

    def on_ack(self, msg):
        arrived_at = time.monotonic()
        with self.lock:
            entry = self.entry
            if (
                entry is None
                or not entry.pending
                or msg.command != entry.pending
                or msg.target_system != 1
                or msg.target_component != ENTRY_COMPONENT
                or msg.from_external
                or arrived_at <= entry.sent_at
                or msg.timestamp < entry.ack_boundary_us
                or not source_fresh(msg.timestamp, self.stamp_us())
            ):
                return
            if msg.result in REJECTED:
                entry.arm_rejected = msg.command == ARM
                if self.recovery is None and not self.fault:
                    self.start_recovery(f'PX4 rejected entry command {msg.command}')
            elif msg.result != VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED:
                return  # In progress, failed after execution, or unknown.
            entry.pending = 0
            entry.ack_boundary_us = max(entry.ack_boundary_us, msg.timestamp)
            entry.boundary_us = max(entry.boundary_us, msg.timestamp)

    def on_status(self, msg):
        arrived_at = time.monotonic()
        with self.lock:
            if (
                arrived_at < self.status_at
                or (self.status is not None and msg.timestamp <= self.status.timestamp)
                or not source_fresh(msg.timestamp, self.stamp_us())
            ):
                return
            self.status, self.status_at = msg, arrived_at
            entry = self.entry
            # A positive state transition also proves processing if a best-effort
            # ACK was dropped. Disarmed alone can never resolve a pending ARM.
            if entry and arrived_at > entry.sent_at and msg.timestamp > entry.ack_boundary_us and self.armed():
                if not entry.arm_seen:
                    entry.arm_seen = True
                    entry.ack_boundary_us = max(entry.ack_boundary_us, msg.timestamp)
                    entry.boundary_us = max(entry.boundary_us, msg.timestamp)
                    if entry.pending == ARM:
                        entry.pending = 0
                if entry.pending == SET_MODE and self.in_offboard():
                    entry.pending = 0
                    entry.ack_boundary_us = max(entry.ack_boundary_us, msg.timestamp)
                    entry.boundary_us = max(entry.boundary_us, msg.timestamp)
            self._check_authority_locked()

    def on_position(self, msg):
        arrived_at = time.monotonic()
        with self.lock:
            if arrived_at >= self.position_at:
                self.position, self.position_at = msg, arrived_at
                self._check_execution_locked()

    def on_landed(self, msg):
        arrived_at = time.monotonic()
        with self.lock:
            if (
                arrived_at >= self.landed_at
                and (self.landed is None or msg.timestamp > self.landed.timestamp)
                and source_fresh(msg.timestamp, self.stamp_us())
            ):
                self.landed, self.landed_at = msg, arrived_at

    def _source_current(self, msg):
        # Both clocks are validated on receipt. Only recheck the shared
        # simulation clock at use. Wall-clock corrections cannot age a hold.
        return not self.get_clock().ros_time_is_active or source_fresh(msg.timestamp, self.stamp_us())

    def _position_finite(self):
        return (
            self.position is not None
            and math.isfinite(self.position.x)
            and math.isfinite(self.position.y)
            and math.isfinite(self.position.z)
        )

    def ready(self):
        now = time.monotonic()
        return (
            self.status is not None
            and self.position is not None
            and self.get_clock().now().nanoseconds > 0
            and telemetry_fresh(now, self.status_at, self.position_at)
            and self._source_current(self.status)
            and self._position_finite()
            and self.position.xy_valid
            and self.position.z_valid
        )

    def armed(self):
        return self.status is not None and self.status.arming_state == VehicleStatus.ARMING_STATE_ARMED

    def in_offboard(self):
        return self.armed() and self.status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD

    def safe(self):
        entry = self.entry
        return (
            self.ready()
            and self.landed is not None
            and self.landed.landed
            and landed_fresh(time.monotonic(), self.landed_at)
            and self._source_current(self.landed)
            and self.status.arming_state == VehicleStatus.ARMING_STATE_DISARMED
            and (entry is None or (entry.processed() and min(self.status_at, self.landed_at) > entry.sent_at))
            and coherent_disarm(self.status.timestamp, self.landed.timestamp, entry.boundary_us if entry else 0)
        )

    def _check_authority_locked(self):
        op = self.active
        if self.recovery or self.fault or (op is not None and op['done'] and not op['done'][0]):
            return
        established = self.hover_target is not None or (op is not None and op['kind'] == 'goto')
        if op is not None and op['kind'] == 'takeoff':
            commanded = op.get('arm_commanded', False)
            if op.get('recovery_nav_seen') or (
                (commanded or self.armed()) and self.status.nav_state in PX4_RECOVERY_NAV_STATES
            ):
                op['recovery_nav_seen'] = True
                self.start_recovery('PX4 entered landing or failsafe mode during takeoff')
                return
            if commanded and self.in_offboard() and (self.entry is None or self.entry.arm_seen):
                op['offboard_acquired'] = True
            established = established or op.get('offboard_acquired', False)
            if commanded and self.entry and self.entry.arm_seen and not self.armed():
                self.start_recovery('PX4 disarmed during entry')
                return
        if established and not self.in_offboard():
            self.start_recovery('PX4 did not retain armed Offboard')

    def counters(self):
        return (self.position.xy_reset_counter, self.position.z_reset_counter)

    def execution_clock(self):
        # ROS time still stamps messages. NTP corrections must not change
        # target dwell or invalidate a non-simulated coordinate context.
        clock = self.get_clock()
        if clock.ros_time_is_active:
            return clock.now().nanoseconds, True
        return time.monotonic_ns(), False

    def _check_execution_locked(self):
        clock_ns, use_sim_time = self.execution_clock()
        if (
            self.execution
            and self.position
            and not self.execution_invalid
            and not self.execution.update_clock(clock_ns, self.counters(), use_sim_time=use_sim_time)
        ):
            self.execution_invalid = True
            if not self.safe() or self.active is not None or self.hover_target is not None or self.reserved:
                self.start_recovery('position reset, clock reset or clock source changed')
            else:
                self.detail = 'position reset, clock reset or clock source changed; execution invalidated'
                self._publish_state_locked()
        return clock_ns

    def begin_execution(self, request, response):
        with self.lock:
            now = time.monotonic()
            safe = self.safe()
            ready = self.ready()
            preflight = bool(self.status and self.status.pre_flight_checks_pass)
            if self.execution or self.active or self.reserved or self.recovery or not safe or not preflight:
                status_age = now - self.status_at if self.status_at > 0 else float('inf')
                pos_age = now - self.position_at if self.position_at > 0 else float('inf')
                landed_age = now - self.landed_at if self.landed_at > 0 else float('inf')
                self.get_logger().warning(
                    f'begin_execution rejected for {request.execution_id!r}: '
                    f'exec={self.execution is not None} active={self.active is not None} '
                    f'reserved={bool(self.reserved)} recovery={self.recovery is not None} '
                    f'ready={ready} safe={safe} preflight={preflight} '
                    f'ages(status={status_age:.2f}s pos={pos_age:.2f}s landed={landed_age:.2f}s)'
                )
                response.message = 'busy, recovering, or not landed/disarmed and ready'
                return response
            # Fresh telemetry confirming safe state explicitly re-establishes readiness.
            try:
                clock_ns, use_sim_time = self.execution_clock()
                self.execution = ExecutionContext.begin(
                    request.execution_id,
                    (self.position.x, self.position.y, self.position.z),
                    self.counters(),
                    clock_ns,
                    use_sim_time=use_sim_time,
                )
            except ValueError as exc:
                response.message = str(exc)
                return response
            self.fault = False
            self.execution_invalid = False
            self.finish_requested = False
            self.entry = None
            self.detail = 'execution ready'
            response.accepted = True
            response.message = self.detail
            xyz = ned_to_enu(*self.execution.origin_ned)
            response.origin_enu_m.x, response.origin_enu_m.y, response.origin_enu_m.z = xyz
            return response

    def _release_execution(self, detail):
        self.restore_idle_mode()
        if self.execution is not None:
            self.last_released_execution_id = self.execution.execution_id
        self.execution = None
        self.execution_invalid = False
        self.finish_requested = False
        self.hover_target = None
        self.recovery = None
        self.fault = False
        self.detail = detail
        self._publish_state_locked()

    def _complete_pending_finish_locked(self):
        if (
            self.finish_requested
            and self.execution is not None
            and self.active is None
            and not self.reserved
            and not self.fault
        ):
            if self.recovery is None and self.safe():
                self._release_execution('landed and disarmed; execution released')
                return True
            if self.recovery is None and not self.safe():
                self.start_recovery('mission ended before safe landing')
        return False

    def finish_execution(self, request, response):
        with self.lock:
            if self.execution is None or self.execution.execution_id != request.execution_id:
                response.status = FinishExecution.Response.STATUS_REJECTED
                response.message = 'execution ownership mismatch'
                return response
            response.accepted = True
            self._check_execution_locked()
            self.finish_requested = True
            active_unfinished = self.active is not None and self.active['done'] is None
            if self.safe() and not active_unfinished and self.active is None and not self.reserved:
                # Reject success against an invalid origin, while reporting the
                # actual safe release independently via status and safe.
                response.accepted = not (request.success and self.execution_invalid)
                self._release_execution(
                    'landed and disarmed; execution released'
                    if response.accepted
                    else 'execution invalidated; landed and disarmed; execution released'
                )
                response.safe = True
                response.status = FinishExecution.Response.STATUS_RELEASED
            elif self.fault and self.recovery is None and not self.safe():
                response.status = FinishExecution.Response.STATUS_UNCONFIRMED
            elif self.safe() and not active_unfinished:
                # Reserved goal or already-finished action unwinding while already safe; release on drain.
                self.hover_target = None
                self.detail = 'waiting for in-flight action completion before releasing execution'
                response.status = FinishExecution.Response.STATUS_RECOVERING
            else:
                if self.recovery is None:
                    self.start_recovery(request.reason or 'mission ended before safe landing')
                response.status = FinishExecution.Response.STATUS_RECOVERING
            response.message = self.detail
            return response

    def start_recovery(self, reason):
        if self.active and self.active['done'] and self.active['done'][0]:
            self.active['done'] = None
        if self.recovery is None:
            self.recovery = {'start': time.monotonic(), 'reason': reason}
        self.hover_target = None
        self.detail = reason + '; recovering by landing'
        self.send_land()

    def _publish_state_locked(self):
        msg = FlightState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'px4_local_enu'
        msg.execution_id = self.execution.execution_id if self.execution else ''
        msg.last_released_execution_id = self.last_released_execution_id
        safe = bool(self.safe())
        msg.safe = safe
        msg.ready = bool(
            safe
            and not self.execution
            and not self.reserved
            and not self.recovery
            and not self.fault
            and self.status.pre_flight_checks_pass
        )
        msg.active = self.active is not None or self.execution is not None
        msg.recovering = self.recovery is not None
        msg.landed = bool(self.landed and self.landed.landed)
        msg.armed = self.armed()
        msg.fault, msg.detail = self.fault, self.detail
        if self._position_finite() and self.position.xy_valid and self.position.z_valid:
            xyz = ned_to_enu(self.position.x, self.position.y, self.position.z)
            msg.position_enu_m.x, msg.position_enu_m.y, msg.position_enu_m.z = xyz
        self.state_pub.publish(msg)

    def publish_state(self):
        with self.lock:
            self._publish_state_locked()

    def goal_callback(self, request):
        with self.lock:
            self._check_execution_locked()
            if (
                self.active is not None
                or self.reserved
                or self.recovery is not None
                or self.fault
                or self.execution_invalid
                or self.finish_requested
                or not self.ready()
                or self.execution is None
                or request.execution_id != self.execution.execution_id
            ):
                return GoalResponse.REJECT
            self.reserved = True
            return GoalResponse.ACCEPT

    def cancel_callback(self, goal):
        wake = False
        with self.lock:
            op = self.active
            if op is not None and op.get('goal') is goal:
                wake = True
                op['cancelled'] = True
                if op['done'] is None or op['done'][0]:
                    op['done'] = None
                    self.hover_target = None
                    if self.recovery is None:
                        self.start_recovery('action cancelled')
        if wake:
            self.wake_actions()
        return CancelResponse.ACCEPT

    async def takeoff(self, goal):
        return await self.execute(goal, 'takeoff', Takeoff)

    async def goto(self, goal):
        return await self.execute(goal, 'goto', GoTo)

    async def land(self, goal):
        return await self.execute(goal, 'land', Land)

    async def execute(self, goal, kind, action_type):
        req = goal.request
        now = time.monotonic()
        with self.lock:
            self.reserved = False
            self._check_execution_locked()
            if (
                self.active is not None
                or self.recovery is not None
                or self.fault
                or self.execution_invalid
                or self.finish_requested
                or not self.ready()
                or self.execution is None
                or req.execution_id != self.execution.execution_id
            ):
                goal.abort()
                result = action_type.Result()
                result.success, result.message = False, 'invalid execution state'
                self._complete_pending_finish_locked()
                return result
            armed = self.status.arming_state == VehicleStatus.ARMING_STATE_ARMED
            if kind == 'takeoff':
                valid = valid_takeoff(req.altitude_m, req.timeout_s, armed)
                target = (self.position.x, self.position.y, self.position.z - req.altitude_m)
                valid = valid and self.safe()
            elif kind == 'goto':
                xyz = (req.position_enu_m.x, req.position_enu_m.y, req.position_enu_m.z)
                valid = valid_goto(xyz, req.tolerance_m, req.hold_s, req.timeout_s, armed)
                target = self.execution.target_ned(xyz) if valid else None
            else:
                valid = valid_land(req.timeout_s, armed)
                target = None
            if not valid:
                goal.abort()
                result = action_type.Result()
                result.success, result.message = False, 'invalid goal or vehicle state'
                self._complete_pending_finish_locked()
                return result
            self.active = {
                'goal': goal,
                'kind': kind,
                'target': target,
                'start': now,
                'px4_start_us': 0,
                'stream_started_at': 0.0,
                'offboard_acquired': False,
                'arm_commanded': False,
                'recovery_nav_seen': False,
                'cancelled': False,
                'ground_z': self.position.z,
                'timeout': req.timeout_s,
                'hold': None,
                'done': None,
                'tolerance': getattr(req, 'tolerance_m', 0.35),
                'hold_s': getattr(req, 'hold_s', 1.0),
            }
            if kind == 'land':
                self.hover_target = None
                self.send_land()
        while True:
            waiter = Future()
            with self.lock:
                self.waiters.append(waiter)
            await waiter
            with self.lock:
                op = self.active
                if op is None or op['goal'] is not goal:
                    result = action_type.Result()
                    result.success, result.message = False, 'action ownership lost'
                    goal.abort()
                    return result
                cancel_requested = bool(goal.is_cancel_requested or op.get('cancelled'))
                if cancel_requested:
                    op['cancelled'] = True
                    if op['done'] is not None and op['done'][0]:
                        op['done'] = None
                        self.hover_target = None
                    if self.recovery is None and op['done'] is None:
                        self.hover_target = None
                        self.start_recovery('action cancelled')
                self._check_execution_locked()
                self._check_authority_locked()
                if op['done'] is not None:
                    success, message = op['done']
                    if cancel_requested:
                        if not goal.is_cancel_requested:
                            continue
                        success = False
                        self.hover_target = None
                    self.active = None
                    self._complete_pending_finish_locked()
                    result = action_type.Result()
                    result.success, result.message = success, message
                    if cancel_requested:
                        goal.canceled()
                    elif success:
                        goal.succeed()
                    else:
                        goal.abort()
                    return result

    def stamp_us(self):
        return self.get_clock().now().nanoseconds // 1000

    def command(self, command, p1=0.0, p2=0.0, p3=0.0, *, source_component=1):
        msg = VehicleCommand()
        msg.timestamp = self.stamp_us()
        msg.command = command
        msg.param1, msg.param2 = float(p1), float(p2)
        msg.param3 = float(p3)
        msg.target_system = msg.source_system = 1
        msg.target_component = 1
        msg.source_component = source_component
        msg.from_external = True
        self.command_pub.publish(msg)

    def _send_entry(self, command, *params):
        entry = self.entry
        entry.pending = command
        entry.mode_sent = command == SET_MODE
        entry.ack_boundary_us = max(entry.ack_boundary_us, self.status.timestamp)
        entry.boundary_us = max(entry.boundary_us, self.stamp_us(), self.status.timestamp)
        self.command(command, *params, source_component=ENTRY_COMPONENT)
        entry.sent_at = time.monotonic()

    def send_land(self):
        self.command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
        self.land_sent_at = time.monotonic()

    def restore_idle_mode(self):
        # PX4 can return to the user's intended Offboard mode after disarming.
        # Leaving it there without proof-of-life prevents the next preflight check.
        # Autonomous Hold also avoids requiring RC input in this SITL baseline.
        if self.safe() and self.status.nav_state != VehicleStatus.NAVIGATION_STATE_AUTO_LOITER:
            self.command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1, 4, 3)  # AUTO/LOITER

    def publish_heartbeat(self):
        mode = OffboardControlMode()
        mode.timestamp, mode.position = self.stamp_us(), True
        self.mode_pub.publish(mode)

    def publish_setpoint(self, target):
        sp = TrajectorySetpoint()
        sp.timestamp = self.stamp_us()
        sp.position = list(target)
        sp.velocity = [math.nan] * 3
        sp.acceleration = [math.nan] * 3
        sp.jerk = [math.nan] * 3
        sp.yaw = 0.0
        sp.yawspeed = math.nan
        self.setpoint_pub.publish(sp)

    def control_tick(self):
        with self.lock:
            now = time.monotonic()
            op = self.active
            clock_ns = self._check_execution_locked()
            if self.recovery is not None:
                recovery = self.recovery
                if self.safe():
                    if op is not None or self.reserved:
                        self.restore_idle_mode()
                        if op is not None and op['done'] is None:
                            op['done'] = (False, recovery['reason'] + '; landed and disarmed')
                        self.recovery = None
                        self.fault = False
                        self.detail = 'recovery confirmed landed and disarmed'
                    else:
                        self._release_execution('recovery confirmed landed and disarmed')
                elif now - recovery['start'] >= self.recovery_timeout:
                    if op is not None:
                        op['done'] = (False, recovery['reason'] + '; recovery unconfirmed')
                    self.recovery = None
                    self.fault = True
                    self.detail = 'recovery unconfirmed; reset or explicit readiness recovery required'
                    self._publish_state_locked()
                elif now - self.land_sent_at > 1.0:
                    self.send_land()
                return
            if op is not None and not self.fault:
                goal = op.get('goal')
                if op.get('cancelled') or (goal is not None and getattr(goal, 'is_cancel_requested', False)):
                    op['cancelled'] = True
                    self.hover_target = None
                    if op['done'] is not None and op['done'][0]:
                        op['done'] = None
                    if op['done'] is None:
                        self.start_recovery('action cancelled')
                        return
            self._check_authority_locked()
            if self.recovery:
                return
            if self.fault or (op is not None and op['done'] is not None):
                return
            if op is None:
                if self._complete_pending_finish_locked():
                    return
                if (
                    self.hover_target is not None
                    and self.in_offboard()
                    and self.ready()
                    and handoff_live(now, self.hover_until, self.status_at, self.position_at)
                ):
                    self.publish_heartbeat()
                    self.publish_setpoint(self.hover_target)
                else:
                    self.hover_target = None
                    if self.execution and self.armed():
                        self.start_recovery('mission command lease expired')
                return
            if self.finish_requested:
                self.start_recovery('mission ended before safe landing')
                return
            if not action_live(now, op['start'], op['timeout'], self.status_at, self.position_at) or not self.ready():
                self.start_recovery('timeout, stale, or invalid PX4 telemetry')
                return
            if op['kind'] == 'land':
                if now - self.land_sent_at > 1.0 and (self.landed is None or not self.landed.landed):
                    self.send_land()
                if self.safe():
                    self.restore_idle_mode()
                    op['done'] = (True, 'landed and disarmed')
                return
            self.publish_heartbeat()
            if op['kind'] == 'takeoff' and not op.get('offboard_acquired'):
                if now - op['start'] > 30:
                    self.start_recovery('PX4 did not enter Offboard')
                    return
                if not op.get('stream_started_at'):
                    op['stream_started_at'] = time.monotonic()
                    op['stream_started_us'] = self.stamp_us()
                if (
                    op['px4_start_us'] == 0
                    and self.status_at > op['stream_started_at']
                    and self.status.timestamp > op['stream_started_us']
                ):
                    op['px4_start_us'] = self.status.timestamp
                if (
                    not op.get('arm_commanded')
                    and self.safe()
                    and offboard_stream_ready(op['px4_start_us'], self.status.timestamp)
                ):
                    self.entry = EntryEvidence()
                    self._send_entry(ARM, 1)
                    op['arm_commanded'] = True
                elif (
                    op.get('arm_commanded')
                    and self.entry
                    and self.entry.arm_seen
                    and not self.entry.mode_sent
                    and self.armed()
                ):
                    self._send_entry(SET_MODE, 1, 6)
                return
            if not self.in_offboard():
                self.start_recovery('PX4 did not retain armed Offboard')
                return
            target = op['target']
            self.publish_setpoint(target)
            current = (self.position.x, self.position.y, self.position.z)
            distance = math.dist(current, target)
            feedback = Takeoff.Feedback() if op['kind'] == 'takeoff' else GoTo.Feedback()
            if op['kind'] == 'takeoff':
                feedback.altitude_m = op['ground_z'] - self.position.z
            else:
                feedback.distance_m = distance
            op['goal'].publish_feedback(feedback)
            if distance <= op['tolerance']:
                if op['hold'] is None:
                    op['hold'] = clock_ns
                elif (clock_ns - op['hold']) / 1e9 >= op['hold_s']:
                    op['done'] = (True, 'target held')
                    self.hover_target, self.hover_until = target, now + 5.0
            else:
                op['hold'] = None


def main():
    rclpy.init()
    node = FlightAdapter()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
