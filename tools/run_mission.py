#!/usr/bin/env python3
"""Bounded client for the selected scenario's official ExecuteTree action."""

import argparse
import contextlib
import json
import math
import re
import sys
import time
import uuid
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import rclpy
from action_msgs.msg import GoalInfo, GoalStatus
from action_msgs.srv import CancelGoal
from btcpp_ros2_interfaces.action import ExecuteTree
from flight_interfaces.msg import FlightCode, MissionState, VehicleState
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from unique_identifier_msgs.msg import UUID

from camera_tools.freshness import Silence
from px4_flight_adapter.service import RepeatableRequest
from px4_settings import (
    VISION_FORBIDDEN_ESTIMATOR,
    VISION_FORBIDDEN_LOCAL,
    VISION_REQUIRED_ESTIMATOR,
    VISION_REQUIRED_FAILSAFE,
    check_vision_flight,
)
from scenario import (
    MISSION_CANCEL_TIMEOUT_S,
    MISSION_GOAL_ACCEPT_TIMEOUT_S,
    MISSION_READY_TIMEOUT_S,
    mission_result_timeout_s,
    recovery_timeout_s,
)

MISSION_STATE_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)
IDLE_MISSION_STATES = frozenset({'ready', 'succeeded', 'failed', 'cancelled', 'recovery_unconfirmed'})
FLIGHT_READY_MAX_AGE_S = 3.0
SERVICE_WAIT_TIMEOUT_S = 5.0
MISSION_LATE_ACCEPT_WAIT_S = MISSION_GOAL_ACCEPT_TIMEOUT_S
STATE_MAX_GAP_S = 1.0  # The adapter publishes at least 5 times a second.
# The adapter publishes on a wall timer. Its stamp dates the pose, which can stand still.
READY = Silence(FLIGHT_READY_MAX_AGE_S)
EVIDENCE = Silence(STATE_MAX_GAP_S)
STATE_WAIT_S = 3.0
JUMP_MAX_GAP_NS = 500_000_000  # between the heights before and after a jump
SERVER_GONE_GRACE_S = 0.5
SERVER_GONE_DETAIL_WAIT_S = 1.5
SERVER_GONE_CANCEL_TIMEOUT_S = 0.5
MISSION_DEAD_WATCH_S = 2.0

CANCEL_RESPONSE_TEXT = {
    CancelGoal.Response.ERROR_NONE: 'mission cancel accepted',
    CancelGoal.Response.ERROR_REJECTED: 'mission cancel refused',
    CancelGoal.Response.ERROR_UNKNOWN_GOAL_ID: 'no running mission to cancel',
    CancelGoal.Response.ERROR_GOAL_TERMINATED: 'the mission has already ended',
}


class MissionProgramStopped(RuntimeError):
    """The mission program exited while a mission was running."""


def _flight_ending_state(flight, active_mission_id):
    if flight is None:
        return False
    return (
        (bool(flight.mission_ending) and (not active_mission_id or flight.mission_id == active_mission_id))
        or released_by(flight, active_mission_id)
        or flight.phase == VehicleState.PHASE_HANDED_OVER
    )


def _mission_stopped_reason(flight, active_mission_id):
    if flight is not None and _flight_ending_state(flight, active_mission_id) and flight.detail:
        if released_by(flight, active_mission_id):
            return f'The mission program stopped unexpectedly ({flight.detail}); landed and disarmed confirmed.'
        if flight.phase == VehicleState.PHASE_HANDED_OVER:
            return f'The mission program stopped unexpectedly ({flight.detail}); another controller has the drone.'
        return f'The mission program stopped unexpectedly ({flight.detail}); the flight adapter is landing the drone.'
    return 'The mission program stopped unexpectedly while the mission was running; inspect tools/demo logs.'


def wait_for_result(node, client, future, seconds, state, launcher_token=None):
    end = time.monotonic() + seconds
    active_mission_id = None
    server_gone_since = None
    ending_unnoticed_since = None
    while rclpy.ok() and not future.done() and time.monotonic() < end:
        check_interrupt(launcher_token, dispatched=True)
        rclpy.spin_once(node, timeout_sec=0.1)
        if future.done():
            break
        now = time.monotonic()
        flight = state.get('msg')
        if flight is not None and flight.mission_id:
            active_mission_id = flight.mission_id
        flight_ending = _flight_ending_state(flight, active_mission_id)
        flight_fresh = flight is not None and READY.heard(now, state.get('at', -math.inf))
        mission_running = bool(flight_fresh and flight.mission_id and not flight_ending)
        if not client.server_is_ready() and not mission_running:
            if server_gone_since is None:
                server_gone_since = now
            else:
                elapsed = now - server_gone_since
                if elapsed >= SERVER_GONE_GRACE_S and (flight_ending or elapsed >= SERVER_GONE_DETAIL_WAIT_S):
                    raise MissionProgramStopped(_mission_stopped_reason(flight, active_mission_id))
        else:
            server_gone_since = None
        mstate = (state.get('mission_state') or {}).get('msg')
        if flight is not None and mstate is not None:
            runner_reacting = mstate.state in (
                'recovering',
                'succeeded',
                'failed',
                'cancelled',
                'recovery_unconfirmed',
            ) and (not active_mission_id or mstate.mission_id == active_mission_id)
            if flight_ending and not runner_reacting:
                if ending_unnoticed_since is None:
                    ending_unnoticed_since = now
                elif now - ending_unnoticed_since >= MISSION_DEAD_WATCH_S:
                    raise MissionProgramStopped(_mission_stopped_reason(flight, active_mission_id))
            else:
                ending_unnoticed_since = None
    if not future.done():
        raise TimeoutError('ROS request timed out')
    return future.result()


def check_interrupt(token, *, dispatched=False):
    if token is not None and not token.exists():
        if not dispatched:
            print('Interrupted before dispatch. Mission not sent.', file=sys.stderr, flush=True)
        raise KeyboardInterrupt


def wait(node, future, seconds, launcher_token=None):
    end = time.monotonic() + seconds
    while rclpy.ok() and not future.done() and time.monotonic() < end:
        check_interrupt(launcher_token, dispatched=True)
        rclpy.spin_once(node, timeout_sec=0.1)
    if not future.done():
        raise TimeoutError('ROS request timed out')
    return future.result()


def action_request(node, service, name, request, timeout_s):
    client = node.create_client(service, name)
    try:
        # Both operations name one UUID. Reading its result or cancelling it again cannot start another goal.
        return RepeatableRequest(node, client, request).call(timeout_s, SERVICE_WAIT_TIMEOUT_S)
    except (TimeoutError, RuntimeError):
        return None
    finally:
        node.destroy_client(client)


def cancel_goal_by_uuid(node, goal_uuid, timeout_s=MISSION_CANCEL_TIMEOUT_S, *, action='/mission/execute'):
    request = CancelGoal.Request(goal_info=GoalInfo(goal_id=goal_uuid))
    return action_request(node, CancelGoal, action + '/_action/cancel_goal', request, timeout_s)


def result_by_uuid(node, goal_uuid, timeout_s):
    # Dispatch may have reached the server even if no ClientGoalHandle survived.
    service = ExecuteTree.Impl.GetResultService
    return action_request(
        node, service, '/mission/execute/_action/get_result', service.Request(goal_id=goal_uuid), timeout_s
    )


def record_flight_state(state, msg):
    state['msg'] = msg
    state['at'] = time.monotonic()
    state['seq'] = state.get('seq', 0) + 1
    if 'evidence' in state:
        state['evidence'].observe(msg, state['at'])
    if 'vision' in state:
        state['vision'].observe_state(msg)


def record_height(state, msg):
    state['z'], state['z_at'] = msg.pose.pose.position.z, time.monotonic()
    state['z_stamp'] = state_stamp(msg) if msg.header.frame_id == 'map' else 0


def on_the_ground(msg):
    """Idle, landed and disarmed. Enough to ask for a mission: if it cannot begin, the answer says why."""
    return msg is not None and msg.phase == VehicleState.PHASE_IDLE and msg.ground != VehicleState.GROUND_UNKNOWN


def waiting_is_useless(msg):
    """Not ready, although nothing is missing that comes by itself. The adapter must be asked: that is what clears an
    old arm command. mission_executor.hpp has the same rule."""
    return on_the_ground(msg) and msg.px4_connected and msg.position_valid and msg.heading_valid


def released_by(msg, mission_id):
    """That mission was the last one, and the drone is down."""
    return bool(on_the_ground(msg) and mission_id and msg.last_mission_id == mission_id)


def execution_result(reply):
    # When the tree threw an error, the server puts that in front, and we put it into the detail as well.
    text = re.sub(r'(?s)^Behavior Tree exception:.*; (?=run-[0-9a-f-]{36} )', '', reply.result.return_message)
    mission_id, _, detail = text.partition(' ')
    try:
        run_id = uuid.UUID(mission_id.removeprefix('run-'))
    except ValueError:
        return None, None
    if mission_id != f'run-{run_id}' or not detail:
        return None, None
    return mission_id, detail


def state_stamp(msg):
    return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec


class FlightEvidence:
    """Accumulate evidence during dispatch. Only the terminal result identifies the owner."""

    def __init__(self, state, params):
        self.state, msg = state, state['msg']
        self.epoch = getattr(msg, 'estimate_epoch', None)
        self.baseline_z = self.height(msg, time.monotonic())
        self.height_stamp = state.get('z_stamp', 0)
        self.last_z, self.last_z_stamp = self.baseline_z, self.height_stamp
        if not (
            on_the_ground(msg)
            and self.epoch is not None
            and math.isfinite(self.baseline_z)
            and state_stamp(msg) > 0
            and EVIDENCE.heard(time.monotonic(), state['at'])
        ):
            raise RuntimeError(
                'missing fresh grounded /flight/state and /flight/odometry baseline in map with estimate_epoch'
            )
        self.threshold_m = min(0.5 * params['takeoff_m'], 1.0) if 'takeoff_m' in params else 0.5
        self.at = state['at']
        self.stamp, self.stamp_at = state_stamp(msg), state['at']
        self.owner = None
        self.since = None
        self.longest_s = 0.0
        self.error = None

    def height(self, msg, now):
        """The two topics can arrive in either order. Allow one state period between measurements."""
        stamp = self.state.get('z_stamp', 0)
        if (
            stamp > 0
            and abs(state_stamp(msg) - stamp) <= 200_000_000
            and stamp >= msg.last_jump.sec * 1_000_000_000 + msg.last_jump.nanosec
            and EVIDENCE.heard(now, self.state.get('z_at', -math.inf))
            and getattr(msg, 'estimate_epoch', None) == self.epoch
        ):
            return self.state['z']
        return math.nan

    def follow_jump(self, msg, at):
        """PX4 may correct its position in flight. Move the baseline by that step, so it is neither a climb nor a
        descent. What the drone really climbed between the two measurements counts as part of the step."""
        old, self.epoch = self.epoch, getattr(msg, 'estimate_epoch', None)
        z = self.height(msg, at)
        if math.isfinite(z) and 0 < self.state['z_stamp'] - self.last_z_stamp <= JUMP_MAX_GAP_NS:
            self.baseline_z += z - self.last_z
        else:
            self.epoch = old  # no height on both sides yet

    def observe(self, msg, at):
        # Do not interrupt an in-flight action on evidence failure. Let the
        # executor finish safely, then reject the verification.
        stamp = state_stamp(msg)
        if not 0 < at - self.at <= STATE_MAX_GAP_S or stamp < self.stamp:
            self.error = 'stale or non-monotonic /flight/state'
        # The stamp is when PX4 measured the position. A state that is published because something else changed can
        # repeat it. That neither proves flight nor ends it, but without a new one for this long there is no proof.
        self.at, advancing = at, stamp > self.stamp
        silent = at - self.stamp_at > STATE_MAX_GAP_S
        if advancing:
            self.stamp, self.stamp_at = stamp, at
        if msg.mission_id:
            if self.owner and msg.mission_id != self.owner:
                self.error = 'inconsistent mission ID'
            self.owner = msg.mission_id
        if getattr(msg, 'estimate_epoch', None) != self.epoch:
            self.follow_jump(msg, at)
        height = self.height(msg, at)
        # A height newer than the state may already contain a jump that the state does not know.
        if math.isfinite(height) and self.state['z_stamp'] <= stamp:
            self.last_z, self.last_z_stamp = height, self.state['z_stamp']
        if not (
            msg.mission_id
            and msg.phase != VehicleState.PHASE_HANDED_OVER
            and not msg.mission_ending
            and msg.armed
            and msg.ground == VehicleState.GROUND_UNKNOWN
            and height - self.baseline_z >= self.threshold_m
        ):
            self.since = None
        elif advancing:
            # Re-delivery cannot refresh the start or the end of a flight interval. The state is published before the
            # odometry of the same position, so compare heights with heights. height() ends the interval after 0.2 s.
            if silent:
                self.since = None
            if self.state['z_stamp'] <= self.height_stamp:
                return
            self.height_stamp = self.state['z_stamp']
            if self.since is None:
                self.since = at
            self.longest_s = max(self.longest_s, at - self.since)

    def confirm(self, node, state, result):
        run_id, _ = execution_result(result)
        if self.error:
            raise RuntimeError(self.error)
        if not run_id or run_id != self.owner:
            raise RuntimeError('no matching active mission observed on /flight/state')
        if self.longest_s < 1.0:
            raise RuntimeError(
                f'{run_id}: no continuous 1 s flight at least {self.threshold_m:g} m above baseline '
                'with fresh advancing /flight/odometry in the same map epoch'
            )

        # The adapter reports the release before the action result. Insist on a
        # new publication after the result, including an advancing stamp.
        seq = state['seq']
        result_at = time.monotonic()
        if not EVIDENCE.heard(result_at, self.at):
            raise RuntimeError('stale /flight/state at mission result')
        deadline = result_at + STATE_WAIT_S
        while rclpy.ok():
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                break
            rclpy.spin_once(node, timeout_sec=min(0.1, remaining))
            now = time.monotonic()
            if (
                state['seq'] > seq
                and result_at < state['at']
                and EVIDENCE.heard(now, state['at'])
                and now <= deadline
                and state_stamp(state['msg']) > self.stamp
                and released_by(state['msg'], run_id)
            ):
                code = state['msg'].last_mission_code
                if code != FlightCode.OK:
                    detail = state['msg'].detail
                    suffix = f' ({detail})' if detail else ''
                    raise RuntimeError(f'{run_id}: the mission ended with code {code}{suffix}')
                print(
                    f'{run_id}: airborne for {self.longest_s:.1f} s above {self.threshold_m:g} m, safe release confirmed',
                    flush=True,
                )
                return
        raise RuntimeError(f'{run_id}: missing fresh safe release on /flight/state')


class VisionEvidence:
    """Verify from PX4's own ROS telemetry that the flight used vision, no GPS and no global position."""

    def __init__(self, state=None):
        self.state = state
        self.estimator = []
        self.position = []
        self.failsafe = []
        self.start = None
        self.end = None

    def observe_state(self, msg):
        stamp = state_stamp(msg)
        if not stamp or not msg.mission_id:
            return
        if msg.armed or msg.phase in (
            VehicleState.PHASE_TAKING_OFF,
            VehicleState.PHASE_MOVING,
            VehicleState.PHASE_HOLDING,
            VehicleState.PHASE_HOVERING,
            VehicleState.PHASE_LANDING,
        ):
            t = stamp / 1e9
            if self.start is None:
                self.start = t
            self.end = max(self.end, t) if self.end is not None else t

    def observe_estimator(self, msg):
        flags = (*VISION_REQUIRED_ESTIMATOR, *VISION_FORBIDDEN_ESTIMATOR)
        self.estimator.append({'t': msg.timestamp / 1e6, **{f: bool(getattr(msg, f)) for f in flags}})

    def observe_local_position(self, msg):
        self.position.append({'t': msg.timestamp / 1e6, **{f: bool(getattr(msg, f)) for f in VISION_FORBIDDEN_LOCAL}})

    def observe_failsafe(self, msg):
        self.failsafe.append({'t': msg.timestamp / 1e6, **{f: bool(getattr(msg, f)) for f in VISION_REQUIRED_FAILSAFE}})

    def confirm(self, run_id):
        failures = check_vision_flight(self.estimator, self.position, self.failsafe, self.start, self.end)
        if failures:
            raise RuntimeError(f'{run_id}: {"; ".join(failures)}')
        est = sum(1 for r in self.estimator if self.start <= r['t'] <= self.end)
        pos = sum(1 for r in self.position if self.start <= r['t'] <= self.end)
        fs = sum(1 for r in self.failsafe if self.start <= r['t'] <= self.end)
        print(
            f'{run_id}: PX4 reported vision aiding ({est} estimator, {pos} position, {fs} failsafe samples in flight), '
            'no GPS and no global position',
            flush=True,
        )


def _unresolved_warning(uuid_hex):
    print(
        f'unresolved mission execution {uuid_hex}; cancellation or safe landing unconfirmed — inspect /flight/state or restart',
        file=sys.stderr,
        flush=True,
    )


def reconcile_result(node, goal_uuid, state, timeout_s):
    seq = state.get('seq', 0)
    deadline = time.monotonic() + timeout_s
    reply = result_by_uuid(node, goal_uuid, timeout_s)
    if reply is None or reply.status not in (
        GoalStatus.STATUS_CANCELED,
        GoalStatus.STATUS_ABORTED,
        GoalStatus.STATUS_SUCCEEDED,
    ):
        return False
    mission_id, detail = execution_result(reply)
    if not mission_id:
        return False
    if detail == 'the mission had not begun' or detail.endswith('; the mission had not begun'):
        if reply.status not in (GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED):
            return False
        print(f'{mission_id}: {detail}', file=sys.stderr, flush=True)
        return True
    while rclpy.ok():
        if (
            state.get('seq', 0) > seq
            and Silence(3.0, inclusive=False).heard(time.monotonic(), state.get('at', 0.0))
            and released_by(state.get('msg'), mission_id)
        ):
            outcome = {
                GoalStatus.STATUS_CANCELED: 'cancelled',
                GoalStatus.STATUS_ABORTED: 'aborted',
                GoalStatus.STATUS_SUCCEEDED: 'completed',
            }[reply.status]
            print(f'{mission_id}: {outcome}, landed and disarmed confirmed', file=sys.stderr, flush=True)
            return True
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            break
        rclpy.spin_once(node, timeout_sec=min(0.1, remaining))
    return False


def cancel_dispatched(node, goal_uuid, send_future, cancel_by_uuid_fn):
    # Never retry dispatch. An unknown UUID may just have overtaken admission.
    for attempt in range(2):
        if send_future is not None and send_future.done():
            try:
                handle = send_future.result()
            except Exception:
                send_future = handle = None
            if handle is not None:
                if not handle.accepted:
                    return CancelGoal.Response.ERROR_REJECTED, True
                response = wait(node, handle.cancel_goal_async(), MISSION_CANCEL_TIMEOUT_S)
                return response.return_code, False
        response = cancel_by_uuid_fn(node, goal_uuid, MISSION_CANCEL_TIMEOUT_S)
        code = getattr(response, 'return_code', None)
        if attempt or code not in (None, CancelGoal.Response.ERROR_UNKNOWN_GOAL_ID):
            return code, False
        deadline = time.monotonic() + MISSION_LATE_ACCEPT_WAIT_S
        while rclpy.ok() and time.monotonic() < deadline:
            if send_future is not None and send_future.done():
                break
            rclpy.spin_once(node, timeout_sec=0.05)


def execute_mission(node, client, goal, params, state, cancel_by_uuid_fn=cancel_goal_by_uuid, max_rtf=1.0):
    goal_uuid = UUID(uuid=list(uuid.uuid4().bytes))
    send_future = None
    token = state.get('launcher_token')
    check_interrupt(token)
    try:
        send_future = client.send_goal_async(goal, goal_uuid=goal_uuid)
        handle = wait(node, send_future, MISSION_GOAL_ACCEPT_TIMEOUT_S, token)
        if handle.accepted:
            result_future = handle.get_result_async()
            return wait_for_result(node, client, result_future, mission_result_timeout_s(params, max_rtf), state, token)
    except MissionProgramStopped:
        with contextlib.suppress(Exception):
            wait(node, handle.cancel_goal_async(), SERVER_GONE_CANCEL_TIMEOUT_S)
        raise
    except (TimeoutError, KeyboardInterrupt, RuntimeError):
        seconds = recovery_timeout_s(params)
        with contextlib.suppress(OSError):  # Losing the output must not skip the cancellation.
            print(
                f'Cancelling mission, waiting up to {seconds:g} s after cancellation for landing and disarming.',
                file=sys.stderr,
                flush=True,
            )
        reconciled = False
        try:
            code, rejected = cancel_dispatched(node, goal_uuid, send_future, cancel_by_uuid_fn)
            if rejected:
                print('Mission rejected before acceptance.', file=sys.stderr, flush=True)
                reconciled = True
            elif code in (CancelGoal.Response.ERROR_NONE, CancelGoal.Response.ERROR_GOAL_TERMINATED):
                reconciled = reconcile_result(node, goal_uuid, state, seconds)
        except Exception:
            pass  # Preserve the original failure and report the unresolved UUID.
        finally:
            if not reconciled:
                _unresolved_warning(bytes(goal_uuid.uuid).hex())
        raise
    raise RuntimeError('mission rejected: active execution or scenario mismatch')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--launcher-token', help=argparse.SUPPRESS)
    parser.add_argument('--cancel', action='store_true')
    parser.add_argument('--verify-flight', action='store_true')
    args = parser.parse_args()
    token = Path('/run/reference') / args.launcher_token if args.launcher_token else None
    check_interrupt(token)
    data = json.loads(Path('/run/reference/scenario.json').read_text())
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('mission_cli')
    try:
        if args.cancel:
            # Cancel-all has no UUID. Never repeat it: a different mission could have started.
            client = node.create_client(CancelGoal, '/mission/execute/_action/cancel_goal')
            if not client.wait_for_service(timeout_sec=SERVICE_WAIT_TIMEOUT_S):
                raise RuntimeError('mission cancellation service unavailable')
            response = wait(node, client.call_async(CancelGoal.Request()), 5)
            words = CANCEL_RESPONSE_TEXT.get(response.return_code, 'unexpected cancel response')
            print(f'{words} (code {response.return_code})')
            return 0 if response.return_code == CancelGoal.Response.ERROR_NONE else 1
        target_tree = data['mission']['tree']
        params = data['mission']['parameters']
        mission_state = {'msg': None}
        state = {'msg': None, 'seq': 0, 'launcher_token': token, 'mission_state': mission_state}
        # Discover all three endpoints in parallel within one readiness budget.
        node.create_subscription(
            VehicleState, '/flight/state', lambda msg: record_flight_state(state, msg), 1 if args.verify_flight else 10
        )
        vision_only = data.get('vehicle', {}).get('localization') == 'vision'
        if args.verify_flight:
            node.create_subscription(Odometry, '/flight/odometry', lambda msg: record_height(state, msg), 1)
            if vision_only:
                from px4_flight_adapter import topics

                node.create_subscription(
                    topics.EstimatorStatusFlags,
                    topics.ESTIMATOR_STATUS_FLAGS_TOPIC,
                    lambda msg: state['vision'].observe_estimator(msg) if 'vision' in state else None,
                    qos_profile_sensor_data,
                )
                node.create_subscription(
                    topics.VehicleLocalPosition,
                    topics.VEHICLE_LOCAL_POSITION_TOPIC,
                    lambda msg: state['vision'].observe_local_position(msg) if 'vision' in state else None,
                    qos_profile_sensor_data,
                )
                node.create_subscription(
                    topics.FailsafeFlags,
                    topics.FAILSAFE_FLAGS_TOPIC,
                    lambda msg: state['vision'].observe_failsafe(msg) if 'vision' in state else None,
                    qos_profile_sensor_data,
                )
        node.create_subscription(
            MissionState, '/mission/state', lambda msg: mission_state.update(msg=msg), MISSION_STATE_QOS
        )
        client = ActionClient(node, ExecuteTree, '/mission/execute')
        on_ground = flight_ready = server_ready = mission_ready = False
        deadline = time.monotonic() + MISSION_READY_TIMEOUT_S
        while rclpy.ok() and time.monotonic() < deadline:
            check_interrupt(token)
            rclpy.spin_once(node, timeout_sec=0.2)
            flight = state['msg']
            mission = mission_state['msg']
            if flight is not None and flight.mission_id:
                raise RuntimeError('flight unavailable: ' + flight.detail)
            if mission is not None and mission.mission != target_tree:
                raise RuntimeError(
                    f'mission executor scenario mismatch: expected {target_tree}, running {mission.mission}'
                )
            on_ground = on_the_ground(flight) and READY.heard(time.monotonic(), state.get('at', 0.0))
            flight_ready = on_ground and (
                flight.ground == VehicleState.GROUND_CAN_BE_PREPARED or waiting_is_useless(flight)
            )
            server_ready = client.server_is_ready()
            mission_ready = mission is not None and mission.state in IDLE_MISSION_STATES
            if flight_ready and server_ready and mission_ready:
                break
        why = flight.not_ready_reason if flight is not None else ''
        if not on_ground:
            detail = (
                why
                or (flight.detail if flight is not None and flight.detail else '')
                or 'no state on /flight/state; inspect tools/demo logs'
            )
            raise RuntimeError(f'flight adapter not ready: {detail}')
        if not server_ready:
            raise RuntimeError('mission executor unavailable')
        if not mission_ready:
            # After a start it says "ready" only once the drone is ready too.
            raise RuntimeError(
                f'mission executor not ready for flight state: {why or "wait a moment or inspect /mission/state"}'
            )
        goal = ExecuteTree.Goal()
        goal.target_tree = target_tree
        if args.verify_flight:
            # Server discovery may have consumed several publication periods.
            previous_stamp = state_stamp(state['msg'])
            deadline = time.monotonic() + STATE_WAIT_S
            missing = RuntimeError('missing fresh grounded /flight/state after server discovery')
            while 'evidence' not in state:
                if not rclpy.ok() or time.monotonic() >= deadline:
                    raise missing
                rclpy.spin_once(node, timeout_sec=0.1)
                if state_stamp(state['msg']) > previous_stamp:
                    try:
                        state['evidence'] = FlightEvidence(state, params)
                    except RuntimeError as error:
                        missing = error  # The height of this state may still be on its way.
            if vision_only:
                state['vision'] = VisionEvidence(state)
        result = execute_mission(node, client, goal, params, state, max_rtf=data.get('max_rtf', 1.0))
        run_id, detail = execution_result(result)
        if result.status == GoalStatus.STATUS_ABORTED and detail:
            print(f'Mission failed ({run_id}): {detail}', file=sys.stderr, flush=True)
            return 1
        print(f'mission status={result.status}: {result.result.return_message}', flush=True)
        if result.status != GoalStatus.STATUS_SUCCEEDED:
            return 1
        if args.verify_flight:
            run_id, _ = execution_result(result)
            state.pop('evidence').confirm(node, state, result)
            if 'vision' in state:
                state.pop('vision').confirm(run_id)
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except (RuntimeError, TimeoutError) as error:
        print(str(error), file=sys.stderr)
        raise SystemExit(1) from None
    except KeyboardInterrupt:
        raise SystemExit(130) from None
