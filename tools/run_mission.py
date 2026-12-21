#!/usr/bin/env python3
"""Bounded client for the selected scenario's official ExecuteTree action."""

import argparse
import json
import sys
import time
import uuid
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import rclpy
from action_msgs.msg import GoalInfo, GoalStatus
from action_msgs.srv import CancelGoal
from btcpp_ros2_interfaces.action import ExecuteTree
from flight_interfaces.msg import FlightState
from rclpy.action import ActionClient
from rclpy.signals import SignalHandlerOptions
from unique_identifier_msgs.msg import UUID

from scenario import (
    MISSION_CANCEL_TIMEOUT_S,
    MISSION_GOAL_ACCEPT_TIMEOUT_S,
    MISSION_READY_TIMEOUT_S,
    MISSION_SERVER_WAIT_TIMEOUT_S,
    mission_result_timeout_s,
    recovery_timeout_s,
)

MISSION_LATE_ACCEPT_WAIT_S = 2.0


def wait(node, future, seconds):
    end = time.monotonic() + seconds
    while rclpy.ok() and not future.done() and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    if not future.done():
        raise TimeoutError('ROS request timed out')
    return future.result()


def action_request(node, service, name, request, timeout_s):
    deadline = time.monotonic() + timeout_s
    client = node.create_client(service, name)
    try:
        if not client.wait_for_service(timeout_sec=min(3.0, timeout_s)):
            return None
        return wait(node, client.call_async(request), max(0.0, deadline - time.monotonic()))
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


def released_by(msg, execution_id):
    return bool(
        msg is not None
        and execution_id
        and not msg.active
        and not msg.recovering
        and msg.safe
        and msg.landed
        and not msg.armed
        and not msg.fault
        and not msg.execution_id
        and msg.last_released_execution_id == execution_id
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
    execution_id, _, detail = reply.result.return_message.partition(' ')
    try:
        run_id = uuid.UUID(execution_id.removeprefix('run-'))
    except ValueError:
        return False
    if execution_id != f'run-{run_id}' or not detail:
        return False
    if detail == 'cancelled before BeginExecution; no reservation':
        return reply.status == GoalStatus.STATUS_CANCELED
    while rclpy.ok():
        if (
            state.get('seq', 0) > seq
            and time.monotonic() - state.get('at', 0.0) < 3.0
            and released_by(state.get('msg'), execution_id)
        ):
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
        deadline = time.monotonic() + min(MISSION_LATE_ACCEPT_WAIT_S, MISSION_CANCEL_TIMEOUT_S)
        while rclpy.ok() and time.monotonic() < deadline:
            if send_future is not None and send_future.done():
                break
            rclpy.spin_once(node, timeout_sec=0.05)


def execute_mission(node, client, goal, params, state, cancel_by_uuid_fn=cancel_goal_by_uuid):
    goal_uuid = UUID(uuid=list(uuid.uuid4().bytes))
    send_future = None
    try:
        send_future = client.send_goal_async(goal, goal_uuid=goal_uuid)
        handle = wait(node, send_future, MISSION_GOAL_ACCEPT_TIMEOUT_S)
        if handle.accepted:
            return wait(node, handle.get_result_async(), mission_result_timeout_s(params))
    except (TimeoutError, KeyboardInterrupt, RuntimeError) as exc:
        reconciled = False
        try:
            code, rejected = cancel_dispatched(node, goal_uuid, send_future, cancel_by_uuid_fn)
            if rejected:
                reconciled = True
            elif code in (CancelGoal.Response.ERROR_NONE, CancelGoal.Response.ERROR_GOAL_TERMINATED):
                seconds = MISSION_CANCEL_TIMEOUT_S if isinstance(exc, KeyboardInterrupt) else recovery_timeout_s(params)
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
    parser.add_argument('--cancel', action='store_true')
    args = parser.parse_args()
    data = json.loads(Path('/run/reference/scenario.json').read_text())
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('mission_cli')
    try:
        if args.cancel:
            # This server admits at most one mission; explicit CLI cancellation targets it.
            client = node.create_client(CancelGoal, '/mission/execute/_action/cancel_goal')
            if not client.wait_for_service(timeout_sec=3):
                raise RuntimeError('mission cancellation service unavailable')
            response = wait(node, client.call_async(CancelGoal.Request()), 5)
            print(f'cancel response={response.return_code}')
            return 0 if response.return_code == 0 else 1
        state = {'msg': None, 'seq': 0}
        _sub = node.create_subscription(FlightState, '/flight/state', lambda msg: record_flight_state(state, msg), 10)
        deadline = time.monotonic() + MISSION_READY_TIMEOUT_S
        while (state['msg'] is None or not state['msg'].ready) and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
            if state['msg'] and (state['msg'].active or state['msg'].recovering or state['msg'].fault):
                raise RuntimeError('flight unavailable: ' + state['msg'].detail)
        if state['msg'] is None or not state['msg'].ready:
            raise RuntimeError('flight adapter not ready; inspect /flight/state or restart')
        client = ActionClient(node, ExecuteTree, '/mission/execute')
        if not client.wait_for_server(timeout_sec=MISSION_SERVER_WAIT_TIMEOUT_S):
            raise RuntimeError('mission executor unavailable')
        goal = ExecuteTree.Goal()
        goal.target_tree = data['mission']['tree']
        result = execute_mission(node, client, goal, data['mission']['parameters'], state)
        print(f'mission status={result.status}: {result.result.return_message}', flush=True)
        return 0 if result.status == 4 else 1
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
