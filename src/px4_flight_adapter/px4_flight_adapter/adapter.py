"""The single owner of PX4 Offboard messages and the bounded flight actions."""
import math
import time
from threading import Lock

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from rclpy.task import Future
from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint, VehicleCommand,
                          VehicleLocalPosition, VehicleStatus, VehicleLandDetected)
from flight_interfaces.action import Takeoff, GoTo, Land
from .frames import enu_to_ned, ned_to_enu, distance_enu
from .control_lease import telemetry_fresh, action_live, handoff_live, offboard_stream_ready
from .goals import valid_takeoff, valid_goto, valid_land


class FlightAdapter(Node):
    def __init__(self):
        super().__init__('flight_adapter')
        self.lock = Lock()
        self.group = ReentrantCallbackGroup()
        out_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=5,
                             reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.VOLATILE)
        self.status = self.position = self.landed = None
        self.status_at = self.position_at = 0.0
        self.active = None
        self.reserved = False
        self.hover_target = None
        self.hover_until = 0.0
        self.mode_sent_at = 0.0
        self.land_sent_at = 0.0
        self.waiters = []
        self.mode_pub = self.create_publisher(OffboardControlMode, '/fmu/in/offboard_control_mode', 10)
        self.setpoint_pub = self.create_publisher(TrajectorySetpoint, '/fmu/in/trajectory_setpoint', 10)
        self.command_pub = self.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', 10)
        self.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v1', self.on_status, out_qos, callback_group=self.group)
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1', self.on_position, out_qos, callback_group=self.group)
        self.create_subscription(VehicleLandDetected, '/fmu/out/vehicle_land_detected', self.on_landed, out_qos, callback_group=self.group)
        common = dict(goal_callback=self.goal_callback, cancel_callback=self.cancel_callback,
                      callback_group=self.group)
        self.takeoff_server = ActionServer(self, Takeoff, '/flight/takeoff', self.takeoff, **common)
        self.goto_server = ActionServer(self, GoTo, '/flight/go_to', self.goto, **common)
        self.land_server = ActionServer(self, Land, '/flight/land', self.land, **common)
        self.create_timer(0.1, self.control_tick, callback_group=self.group)
        self.create_timer(0.1, self.wake_actions, callback_group=self.group)

    def wake_actions(self):
        with self.lock:
            waiters, self.waiters = self.waiters, []
        for waiter in waiters:
            if not waiter.done():
                waiter.set_result(None)

    def on_status(self, msg):
        with self.lock:
            self.status, self.status_at = msg, time.monotonic()

    def on_position(self, msg):
        with self.lock:
            self.position, self.position_at = msg, time.monotonic()

    def on_landed(self, msg):
        with self.lock:
            self.landed = msg

    def ready(self):
        now = time.monotonic()
        return (self.status is not None and self.position is not None
                and self.get_clock().now().nanoseconds > 0
                and telemetry_fresh(now, self.status_at, self.position_at)
                and self.position.xy_valid and self.position.z_valid)

    def goal_callback(self, request):
        with self.lock:
            if self.active is not None or self.reserved or not self.ready():
                return GoalResponse.REJECT
            self.reserved = True
            return GoalResponse.ACCEPT

    def cancel_callback(self, _goal):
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
            armed = self.status.arming_state == VehicleStatus.ARMING_STATE_ARMED
            if kind == 'takeoff':
                valid = valid_takeoff(req.altitude_m, req.timeout_s, armed)
                target = (self.position.x, self.position.y, -req.altitude_m)
            elif kind == 'goto':
                xyz = (req.position_enu_m.x, req.position_enu_m.y, req.position_enu_m.z)
                valid = valid_goto(xyz, req.tolerance_m, req.hold_s, req.timeout_s, armed)
                target = enu_to_ned(*xyz) if valid else None
            else:
                valid = valid_land(req.timeout_s, armed)
                target = None
            if not valid:
                goal.abort()
                result = action_type.Result()
                result.success, result.message = False, 'invalid goal or vehicle state'
                return result
            self.active = {'goal': goal, 'kind': kind, 'target': target, 'start': now,
                           'px4_start_us': self.status.timestamp,
                           'timeout': req.timeout_s, 'hold': None, 'done': None,
                           'tolerance': getattr(req, 'tolerance_m', 0.35),
                           'hold_s': getattr(req, 'hold_s', 1.0)}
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
                if goal.is_cancel_requested:
                    self.send_land()
                    self.active = None
                    self.hover_target = None
                    goal.canceled()
                    result = action_type.Result()
                    result.success, result.message = False, 'cancelled; land requested'
                    return result
                if op['done'] is not None:
                    success, message = op['done']
                    self.active = None
                    result = action_type.Result()
                    result.success, result.message = success, message
                    if success:
                        goal.succeed()
                    else:
                        goal.abort()
                    return result

    def stamp_us(self):
        return self.get_clock().now().nanoseconds // 1000

    def command(self, command, p1=0.0, p2=0.0):
        msg = VehicleCommand()
        msg.timestamp = self.stamp_us()
        msg.command = command
        msg.param1, msg.param2 = float(p1), float(p2)
        msg.target_system = msg.source_system = 1
        msg.target_component = msg.source_component = 1
        msg.from_external = True
        self.command_pub.publish(msg)

    def send_land(self):
        self.command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
        self.land_sent_at = time.monotonic()

    def publish_setpoint(self, target):
        mode = OffboardControlMode()
        mode.timestamp, mode.position = self.stamp_us(), True
        self.mode_pub.publish(mode)
        sp = TrajectorySetpoint()
        sp.timestamp = mode.timestamp
        sp.position = list(target)
        sp.velocity = [math.nan] * 3
        sp.acceleration = [math.nan] * 3
        sp.jerk = [math.nan] * 3
        sp.yaw = 0.0
        sp.yawspeed = math.nan
        self.setpoint_pub.publish(sp)

    def control_tick(self):
        now = time.monotonic()
        with self.lock:
            op = self.active
            if op is None:
                if self.hover_target is not None and handoff_live(now, self.hover_until, self.status_at, self.position_at) and self.ready():
                    self.publish_setpoint(self.hover_target)
                else:
                    self.hover_target = None  # PX4 Offboard-loss failsafe owns the outcome.
                return
            if not action_live(now, op['start'], op['timeout'], self.status_at, self.position_at) or not self.ready():
                self.send_land()
                self.hover_target = None
                op['done'] = (False, 'timeout or stale PX4 telemetry; land requested')
                return
            if op['kind'] == 'land':
                if now - self.land_sent_at > 1.0 and (self.landed is None or not self.landed.landed):
                    self.send_land()
                if self.landed is not None and self.landed.landed and self.status.arming_state != VehicleStatus.ARMING_STATE_ARMED:
                    op['done'] = (True, 'landed and disarmed')
                return
            target = op['target']
            self.publish_setpoint(target)
            if op['kind'] == 'takeoff':
                if (offboard_stream_ready(op['px4_start_us'], self.status.timestamp)
                        and now - self.mode_sent_at > 1.0
                        and self.status.nav_state != VehicleStatus.NAVIGATION_STATE_OFFBOARD):
                    self.command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1)
                    self.command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1, 6)
                    self.mode_sent_at = now
            if self.status.nav_state != VehicleStatus.NAVIGATION_STATE_OFFBOARD:
                if op['kind'] == 'goto' or now - op['start'] > 30:
                    self.send_land()
                    op['done'] = (False, 'PX4 did not enter or retain Offboard')
                return
            current = (self.position.x, self.position.y, self.position.z)
            distance = math.dist(current, target)
            feedback = Takeoff.Feedback() if op['kind'] == 'takeoff' else GoTo.Feedback()
            if op['kind'] == 'takeoff':
                feedback.altitude_m = -self.position.z
            else:
                feedback.distance_m = distance
            op['goal'].publish_feedback(feedback)
            if distance <= op['tolerance']:
                if op['hold'] is None:
                    op['hold'] = now
                elif now - op['hold'] >= op['hold_s']:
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
        rclpy.shutdown()
