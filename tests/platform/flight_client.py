"""A ROS action client and observer for the flight node in its own process."""

import signal
import subprocess
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from flight_interfaces.action import GoTo, Hold, Land, Takeoff
from flight_interfaces.msg import MissionProgress, VehicleState
from flight_interfaces.srv import BeginMission, EndMission, LandNow
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from px4_msgs.msg import (
    GotoSetpoint,
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
)
from rclpy.action import ActionClient
from rclpy.experimental import EventsExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_msgs.msg import TFMessage

import edra_pytest
from px4_flight_adapter import flight_types as ft, topics

SOURCE = str(edra_pytest.repo_root() / 'src/px4_flight_adapter')
RUN = f'import sys; sys.path.insert(0, {SOURCE!r}); from px4_flight_adapter import flight_node; '
BEST_EFFORT = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)


def spoil(what):
    """Python that makes one place in the node fail, to put between the import and main()."""
    return f"""
def fail(*args, **kwargs):
    raise RuntimeError('broken on purpose')
{what}
"""


class NodeProcess:
    """flight_node, as it runs on a drone."""

    def __init__(self, *parameters, before='', remaps=()):
        command = [sys.executable, '-c', RUN + before + '\nflight_node.main()', '--ros-args']
        for argument in parameters:
            command += ['-p', argument]
        for topic in remaps:
            command += ['-r', f'{topic}:=/test{topic}']
        self.process = subprocess.Popen(command, stderr=subprocess.PIPE, text=True)

    def stop(self, how=signal.SIGINT):
        return stop(self.process, how)


def stop(process, how):
    if process.poll() is None:
        process.send_signal(how)
    try:
        _, log = process.communicate(timeout=10)
    except subprocess.TimeoutExpired:
        process.kill()
        _, log = process.communicate()
    return process.returncode, log


class FlightClient:
    def __init__(self, domain):
        self.domain, self.quiet_after_start = domain, 0.5
        self.simulated, self.remaps = True, []
        self.time, self.due_progress = 0.0, 0.0
        self.on_step = None
        self.commands, self.states, self.odometry_log, self.transforms = [], [], [], []
        self.goal_log = []
        self.flight_node = None
        self.context = rclpy.Context()
        rclpy.init(context=self.context, domain_id=domain)
        self.node = rclpy.create_node('flight_client', context=self.context)
        # Messages of all topics in the order they arrived, as in flight_node.
        self.executor = EventsExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.mission_id, self.sequence, self.ticks, self.alive = '', 0, 0, True
        node = self.node
        for kind, topic in (
            (OffboardControlMode, topics.OFFBOARD_CONTROL_MODE_TOPIC),
            (GotoSetpoint, topics.GOTO_SETPOINT_TOPIC),
            (TrajectorySetpoint, topics.TRAJECTORY_SETPOINT_TOPIC),
            (VehicleCommand, topics.VEHICLE_COMMAND_TOPIC),
        ):
            node.create_subscription(kind, topic, self._sent, BEST_EFFORT)
        node.create_subscription(VehicleState, 'flight/state', self.states.append, 50)
        node.create_subscription(Odometry, 'flight/odometry', self.odometry_log.append, 50)
        node.create_subscription(PoseStamped, 'flight/goal', self.goal_log.append, 50)
        node.create_subscription(TFMessage, '/tf', self.transforms.append, 50)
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
        self.flight_node = NodeProcess(clock, *parameters, before=before, remaps=self.remaps)
        heard = len(self.states)

        self.run(60, until=lambda: len(self.states) > heard or self.flight_node.process.poll() is not None)
        assert len(self.states) > heard, self.stop()[1]

    def stop(self, how=signal.SIGINT):
        node, self.flight_node = self.flight_node, None
        return node.stop(how) if node else (0, '')

    def close(self):
        code, log = self.stop()
        self.executor.shutdown()
        self.node.destroy_node()
        rclpy.shutdown(context=self.context)
        assert code == 0, log

    def _sent(self, msg):
        if isinstance(msg, VehicleCommand) and msg.source_component == 190:
            return  # the trial's own mode request
        assert msg.timestamp == 0, msg
        self.commands.append((self.time, time.monotonic(), msg))

    def sent(self, *kinds, since=0.0):
        """(flight time, message) of what the node sent to PX4."""
        return [(at, msg) for at, _, msg in self.commands if at >= since and isinstance(msg, kinds or object)]

    def run(self, seconds, until=None):
        """Bound the wait on both clocks, even if the simulator stops."""
        end, deadline = self.time + seconds, time.monotonic() + max(20, seconds)
        while self.time < end:
            assert time.monotonic() < deadline, f'clock stalled at {self.time}: {self.state}'
            self.step()
            if self.on_step:
                self.on_step()
            if self.alive and self.mission_id and self.time >= self.due_progress:
                self.ticks += 1
                msg = MissionProgress(mission_id=self.mission_id, completed_ticks=self.ticks)
                msg.header.stamp = Time(seconds=self.time if self.simulated else time.time()).to_msg()
                self.progress.publish(msg)
                self.due_progress = self.time + 0.1
            if until and until():
                return
        assert until is None, f'did not happen within {seconds} s: {self.state}'

    # ---- the mission program ----
    @property
    def state(self):
        return self.states[-1] if self.states else None

    def phase(self, name):
        return lambda: self.state is not None and self.state.phase == getattr(VehicleState, f'PHASE_{name}')

    def answer(self, future, seconds=10.0):
        self.run(seconds, until=future.done)
        return future.result()

    def call(self, kind, **fields):
        return self.answer(self.services[kind].call_async(kind.Request(**fields)))

    def begin(self, mission_id='m1', **limits):
        """Wait until the drone can be prepared, then begin."""
        self.run(30, until=lambda: self.state and self.state.ground == VehicleState.GROUND_CAN_BE_PREPARED)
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
        assert self.actions[kind].wait_for_server(timeout_sec=5)
        future = self.actions[kind].send_goal_async(goal, feedback_callback=flown.on_feedback)
        flown.handle = self.answer(future)
        assert flown.handle.accepted
        flown.result = flown.handle.get_result_async()
        return flown

    def go_to(self, x, y, z, frame='mission', stamp=0.0, sequence=None, **fields):
        goal = GoTo.Goal()
        goal.target.header.frame_id = frame
        goal.target.header.stamp = Time(seconds=stamp).to_msg()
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
