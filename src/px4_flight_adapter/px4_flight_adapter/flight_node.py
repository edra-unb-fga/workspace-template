"""The ROS node around the flight core. NOT IN USE YET: adapter.py still flies the drone.

It translates, keeps the time and passes on. Every flight decision is in flight_core. What it owes the core:

- one thread. A callback runs to its end before the next one begins, and each message from PX4 is one ``step``;
- PX4's messages in the order they arrived. That is why this uses EventsExecutor: the usual executor collects what
  has arrived and then takes one message per topic, in the order the topics were created. The order holds among
  topics only. A goal, a cancel or a request can be handled before or after a message that arrived with it. Nothing
  relies on that: the core decides on what it knows by then, and goals and signs of life carry their own time;
- every order. A queue with a fixed length drops the oldest request without a word, and that may be the one that
  ends the mission. See ORDERS;
- a ``Tick`` 20 times a second, on the computer's steady clock, so that it also comes when the simulation stands still;
- silence when anything here fails. PX4 lands a drone about 1 s after the heartbeat stops, so an exception ends the
  process at once. A heartbeat from a node that no longer thinks would be worse.
"""

import functools
import math
import os
import signal
import time
import traceback
from collections import deque
from dataclasses import dataclass, fields

import rclpy
from flight_interfaces_next.action import GoTo, Hold, Land, Takeoff
from flight_interfaces_next.msg import MissionProgress, VehicleState
from flight_interfaces_next.srv import BeginMission, EndMission, LandNow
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
from rcl_interfaces.msg import ParameterDescriptor, ParameterType
from rclpy.action import ActionServer, CancelResponse
from rclpy.clock import Clock, ClockType
from rclpy.experimental import EventsExecutor
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.task import Future
from tf2_ros import TransformBroadcaster

from . import flight_messages as translate, flight_types as ft, topics
from .flight_core import FlightCore
from .flight_time import ComputerTime, SimulatorTime

TICK = 0.05  # s
STATE_EVERY = 0.15  # s, also when nothing changed. The contract asks for 5 a second at least
CAN_BE_OFF = ('mission_dead_after', 'hover_limit')
STOP = (signal.SIGINT, signal.SIGTERM)

# For everything that can end a mission, land or cancel. Only the computer's memory bounds this queue. It grows only
# while this node takes longer than the orders need to arrive. PX4's messages wait in the same line then. On a real
# drone they are too old when their turn comes, so the core falls silent and PX4 lands. A sender has a queue of its
# own for the answers. With ROS's usual 10, it loses the answers to more open requests than that, not the requests.
ORDERS = QoSProfile(history=HistoryPolicy.KEEP_ALL)

ACTIONS = {'takeoff': Takeoff, 'go_to': GoTo, 'hold': Hold, 'land': Land}
ACTION_OF = {ft.Takeoff: Takeoff, ft.GoTo: GoTo, ft.Hold: Hold, ft.Land: Land}  # by the core's goal


@dataclass(frozen=True)
class Known:
    """What the core knew after one position message of PX4. sample: PX4's own stamp of it."""

    sample: int
    epoch: int
    valid: bool
    mission: tuple | None  # where the mission and takeoff frames begin in map, and the takeoff frame's heading


class FlightNode(Node):
    def __init__(self):
        super().__init__('flight_node')
        self.actions = []
        self.core = FlightCore(self._numbers())

        def ros_now():
            return self.get_clock().now().nanoseconds / 1e9

        # The clocks below are chosen once.
        fixed = ParameterDescriptor(type=ParameterType.PARAMETER_BOOL, read_only=True)
        self.set_descriptor('use_sim_time', fixed)
        simulated = self.get_parameter('use_sim_time').value
        self.time = SimulatorTime(ros_now) if simulated else ComputerTime(ros_now)
        self.goals = {}  # id of the core's goal: (that goal, its ROS handle, the future of its result)
        self.heading_aligned = False
        self.newest_battery = None
        self.odometry = deque(maxlen=100)  # waiting for the position message that says whether the map has jumped
        self.known = deque(maxlen=2)
        self.state, self.state_at = None, -math.inf

        self.to_px4 = {
            kind: self.create_publisher(kind, topic, 10)
            for kind, topic in (
                (OffboardControlMode, topics.OFFBOARD_CONTROL_MODE_TOPIC),
                (GotoSetpoint, topics.GOTO_SETPOINT_TOPIC),
                (TrajectorySetpoint, topics.TRAJECTORY_SETPOINT_TOPIC),
                (VehicleCommand, topics.VEHICLE_COMMAND_TOPIC),
            )
        }
        self.state_pub = self.create_publisher(VehicleState, 'flight/state', 10)
        self.odometry_pub = self.create_publisher(Odometry, 'flight/odometry', 10)
        self.tf = TransformBroadcaster(self)

        from_px4 = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)
        for kind, topic, callback in (
            (VehicleStatus, topics.VEHICLE_STATUS_TOPIC, self._on_status),
            (VehicleLandDetected, topics.VEHICLE_LAND_DETECTED_TOPIC, self._on_landed),
            (VehicleLocalPosition, topics.VEHICLE_LOCAL_POSITION_TOPIC, self._on_position),
            (VehicleOdometry, topics.VEHICLE_ODOMETRY_TOPIC, self._on_odometry),
            (VehicleCommandAck, topics.VEHICLE_COMMAND_ACK_TOPIC, self._on_ack),
            (EstimatorStatusFlags, topics.ESTIMATOR_STATUS_FLAGS_TOPIC, self._on_estimator),
            (FailsafeFlags, topics.FAILSAFE_FLAGS_TOPIC, self._on_failsafe_flags),
            (BatteryStatus, topics.BATTERY_STATUS_TOPIC, self._on_battery),
        ):
            self.create_subscription(kind, topic, self._or_silence(callback), from_px4)
        self.create_subscription(
            MissionProgress, 'flight/mission_progress', self._or_silence(self._on_progress), ORDERS
        )
        for kind, name, callback in (
            (BeginMission, 'begin_mission', self._begin_mission),
            (EndMission, 'end_mission', self._end_mission),
            (LandNow, 'land_now', self._land_now),
        ):
            self.create_service(kind, f'flight/{name}', self._or_silence(callback), qos_profile=ORDERS)
        self.actions = [
            ActionServer(
                self,
                action,
                f'flight/{name}',
                execute_callback=self._end_goal,  # never called by ROS: _on_goal hands over its own
                handle_accepted_callback=self._or_silence(self._on_goal),
                cancel_callback=self._or_silence(self._on_cancel),
                goal_service_qos_profile=ORDERS,
                cancel_service_qos_profile=ORDERS,
                result_service_qos_profile=ORDERS,
            )
            for name, action in ACTIONS.items()
        ]
        self.create_timer(TICK, self._or_silence(self._tick), clock=Clock(clock_type=ClockType.STEADY_TIME))

    def destroy_node(self):
        for server in self.actions:
            server.destroy()
        return super().destroy_node()

    def _numbers(self):
        """The vehicle's own numbers, as parameters with the names of flight_types.Numbers. Fixed at the start."""
        values = {
            f.name: self.declare_parameter(f.name, f.default, ParameterDescriptor(read_only=True)).value
            for f in fields(ft.Numbers)
        }
        for name in CAN_BE_OFF:
            values[name] = values[name] or None  # a ROS parameter cannot be empty: 0 turns the limit off
        return ft.Numbers(**values)

    # ---- the core ----
    def _or_silence(self, callback):
        """An exception in a callback ends the process, here and now. ROS would log some of them and go on, and
        tidying up first would mean that more of our code runs."""

        @functools.wraps(callback)  # rclpy looks at how many arguments it takes
        def run(*args):
            try:
                return callback(*args)
            except Exception:
                self.get_logger().fatal(f'the node ends, and PX4 lands the drone:\n{traceback.format_exc()}')
                os._exit(1)

        return run

    def step(self, *inputs):
        """The only way to the core. Sends and answers what it returns. Returns its Reply, if there is one."""
        now = self.time.now()
        outputs = self.core.step(ft.Clock(now, time.monotonic(), self.time.unreadable), *inputs)
        for item in outputs:
            if isinstance(item, ft.TO_PX4):
                msg = translate.to_px4(item)
                self.to_px4[type(msg)].publish(msg)
        reply = None
        for item in outputs:
            match item:
                case ft.Result():
                    _, _, result = self.goals.pop(id(item.goal))
                    # The pose in it is from this step, so its time has to be, too. The future waits for its turn.
                    measured = self.core.position.stamp if self.core.position else now
                    result.set_result((item, self.time.to_ros(measured)))
                case ft.Feedback():
                    _, handle, _ = self.goals[id(item.goal)]
                    feedback = {name: float(value) for name, value in item.values.items()}
                    handle.publish_feedback(ACTION_OF[type(item.goal)].Feedback(**feedback))
                case ft.Report():
                    # Two calls: rclpy raises if one place in the code logs a warning now and an error later.
                    if item.level == 'error':
                        self.get_logger().error(f'{item.code.name}: {item.message}')
                    else:
                        self.get_logger().warning(f'{item.code.name}: {item.message}')
                case ft.Reply():
                    reply = item
        self._publish_state(now)
        return reply

    def _tick(self):
        self.step(ft.Tick())

    def _publish_state(self, now):
        # vars: a dictionary compares equal to itself also when it holds NaN.
        state, at = self.core.vehicle_state(), time.monotonic()
        if self.state is None or vars(state) != vars(self.state) or at - self.state_at >= STATE_EVERY:
            self.state, self.state_at = state, at
            self.state_pub.publish(translate.vehicle_state(state, self.time.to_ros(now), self.time.to_ros))

    # ---- from PX4 ----
    def _on_status(self, msg):
        boots = self.time.boots
        self.time.see_status(msg)
        if self.time.boots != boots:
            self.heading_aligned, self.newest_battery = False, None  # the old PX4 said so
        self._hear(msg.timestamp, lambda stamp: translate.status(msg, stamp, self.time.boots))

    def _on_landed(self, msg):
        self._hear(msg.timestamp, lambda stamp: ft.Landed(stamp, msg.landed))

    def _on_ack(self, msg):
        self._hear(msg.timestamp, lambda stamp: translate.ack(msg, stamp))

    def _on_estimator(self, msg):
        self.heading_aligned = msg.cs_yaw_align

    def _on_battery(self, msg):
        self.newest_battery = msg

    def _on_failsafe_flags(self, msg):
        self._hear(msg.timestamp, lambda stamp: translate.battery(msg, stamp, self.newest_battery))

    def _on_position(self, msg):
        if self.known and msg.timestamp_sample < self.known[-1].sample:
            self.known.clear()  # the clock ran backwards
            self.odometry.clear()
        if self._hear(msg.timestamp_sample, lambda stamp: translate.position(msg, stamp, self.heading_aligned)):
            mission = self.core.mission and (self.core.mission.origin, self.core.mission.heading)
            valid = self.core.vehicle_state().position_valid
            self.known.append(Known(msg.timestamp_sample, self.core.epoch, valid, mission))
            self._publish_poses()

    def _on_odometry(self, msg):
        self.odometry.append(msg)
        self._publish_poses()

    def _hear(self, stamp, translated):
        """One message, one step. Returns False if nobody can tell yet when PX4 measured it."""
        flight = self.time.flight(stamp)
        if flight is None:
            return False
        self.step(translated(flight))
        return True

    def _publish_poses(self):
        """PX4 sends its pose twice as often as its position, and only the position says that the map has jumped.
        So a pose waits for the position after it. Between two positions with a jump in between, it is dropped."""
        while self.odometry and self.known and self.odometry[0].timestamp_sample <= self.known[-1].sample:
            msg = self.odometry.popleft()
            before, after = self.known[0], self.known[-1]
            if msg.timestamp_sample == before.sample:
                after = before
            elif msg.timestamp_sample == after.sample:
                before = after
            elif msg.timestamp_sample < before.sample or before.epoch != after.epoch:
                continue
            stamp = self.time.to_ros(self.time.flight(msg.timestamp_sample))
            pose = translate.odometry(msg, stamp, before.valid and after.valid)
            self.odometry_pub.publish(pose)
            if math.isfinite(pose.pose.pose.position.x):
                self.tf.sendTransform(translate.transforms(pose, after.mission))

    # ---- from the mission program ----
    def _on_progress(self, msg):
        stamp = translate.seconds(msg.header.stamp)
        stamp = self.time.from_ros(stamp) if stamp else 0.0
        self.step(ft.MissionProgress(msg.mission_id, msg.completed_ticks, msg.cancelled_through, stamp))

    def _begin_mission(self, request, response):
        reply = self.step(ft.BeginMission(request.mission_id, translate.limits(request.limits)))
        response.limits = translate.limits_msg(reply.limits)
        return self._answer(response, reply)

    def _end_mission(self, request, response):
        reply = self.step(ft.EndMission(request.mission_id, request.completed, request.reason))
        response.on_ground = reply.on_ground
        return self._answer(response, reply)

    def _land_now(self, request, response):
        return self._answer(response, self.step(ft.LandNow(request.reason)))

    def _answer(self, response, reply):
        response.accepted, response.code, response.message = reply.accepted, int(reply.code), reply.message
        return response

    # ---- goals. ROS accepts each one, and the core's answer ends it, because a ROS rejection has no words ----
    def _on_goal(self, handle):
        goal = translate.goal(handle.request, self.time.from_ros)
        result = Future()
        self.goals[id(goal)] = goal, handle, result
        self.step(goal)

        async def finish(handle):  # rclpy only waits for a real coroutine function
            return self._or_silence(self._end_goal)(handle, *await result)

        handle.execute(finish)

    def _on_cancel(self, handle):
        if not any(known is handle for _, known, _ in self.goals.values()):
            # It has its answer already, and gets it. The core must not hear of it: another goal may have the same
            # number. And no REJECT: when somebody cancels all goals, rclpy then skips the one after this.
            return CancelResponse.ACCEPT
        reply = self.step(ft.Cancel(handle.request.mission_id, handle.request.sequence))
        return CancelResponse.ACCEPT if reply.accepted else CancelResponse.REJECT

    def _end_goal(self, handle, item, measured):
        if item.code == ft.Code.OK:
            handle.succeed()
        elif item.code == ft.Code.CANCELLED and handle.is_cancel_requested:
            handle.canceled()
        else:
            handle.abort()
        action = ACTION_OF[type(item.goal)]
        response = action.Result(code=int(item.code), message=item.message)
        if action is GoTo:
            response.final_pose = translate.final_pose(item.final_pose, measured)
        return response


def main():
    """Fly until somebody stops it. SIGINT and SIGTERM only set a flag, and the callback that is running ends first.

    ROS's and Python's own handlers strike in the middle of it. Python's raises KeyboardInterrupt wherever the program
    is. While rclpy turns a message into a Python object, that becomes "Unable to convert call argument '0'". ROS's
    takes the topics away, and the next message we send raises.
    """
    stops = []
    for number in STOP:
        signal.signal(number, lambda *_: stops.append(True))
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node, executor, stopped = FlightNode(), EventsExecutor(), Future()
    # Python runs a signal handler only between two steps of Python code, so something has to happen now and then.
    node.create_timer(TICK, lambda: stops and stopped.set_result(None), clock=Clock(clock_type=ClockType.STEADY_TIME))
    executor.add_node(node)
    executor.spin_until_future_complete(stopped)
    # Python drops our handler while it ends, and a second signal would kill it then.
    for number in STOP:
        signal.signal(number, signal.SIG_IGN)
    node.destroy_node()
    rclpy.shutdown()
