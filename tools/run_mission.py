#!/usr/bin/env python3
"""Bounded client for the selected scenario's official ExecuteTree action."""
import argparse
import json
import time
import sys
import uuid
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
from scenario import (
    MISSION_CANCEL_TIMEOUT_S,
    MISSION_GOAL_ACCEPT_TIMEOUT_S,
    MISSION_READY_TIMEOUT_S,
    MISSION_SERVER_WAIT_TIMEOUT_S,
    mission_result_timeout_s,
    recovery_timeout_s,
)
import rclpy
from rclpy.action import ActionClient
from action_msgs.msg import GoalInfo
from action_msgs.srv import CancelGoal
from btcpp_ros2_interfaces.action import ExecuteTree
from flight_interfaces.msg import FlightState
from rclpy.signals import SignalHandlerOptions
from unique_identifier_msgs.msg import UUID

MISSION_LATE_ACCEPT_WAIT_S = 2.0


def wait(node, future, seconds):
    end = time.monotonic() + seconds
    while rclpy.ok() and not future.done() and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=.1)
    if not future.done():
        raise TimeoutError('ROS request timed out')
    return future.result()


def cancel_goal_by_uuid(node, goal_uuid, timeout_s=MISSION_CANCEL_TIMEOUT_S):
    client = node.create_client(CancelGoal, '/mission/execute/_action/cancel_goal')
    try:
        if not client.wait_for_service(timeout_sec=min(3.0, timeout_s)):
            return None
        request = CancelGoal.Request(goal_info=GoalInfo(goal_id=goal_uuid))
        return wait(node, client.call_async(request), timeout_s)
    except (TimeoutError, RuntimeError):
        return None
    finally:
        node.destroy_client(client)


def record_flight_state(state, msg):
    state['msg'] = msg
    state['seq'] = state.get('seq', 0) + 1


def _is_safe_state(msg):
    return bool(msg is not None and not msg.active and not msg.recovering and msg.safe)


def _unresolved_warning(uuid_hex):
    print(
        f'unresolved mission execution {uuid_hex}; cancellation or safe landing unconfirmed — inspect /flight/state or restart',
        file=sys.stderr,
        flush=True,
    )


def wait_for_safe_flight_state(node, state, timeout_s, min_seq):
    end = time.monotonic() + timeout_s
    while rclpy.ok() and time.monotonic() < end:
        if state.get('seq', 0) > min_seq and _is_safe_state(state.get('msg')):
            return True
        rclpy.spin_once(node, timeout_sec=.1)
    return state.get('seq', 0) > min_seq and _is_safe_state(state.get('msg'))


def _cancel_handle_and_reconcile(node, handle, state, recovery_wait):
    try:
        resp = wait(node, handle.cancel_goal_async(), MISSION_CANCEL_TIMEOUT_S)
    except (TimeoutError, KeyboardInterrupt, RuntimeError):
        return False
    code = getattr(resp, 'return_code', None)
    if code not in (CancelGoal.Response.ERROR_NONE, CancelGoal.Response.ERROR_GOAL_TERMINATED):
        return False
    seq_after_cancel = state.get('seq', 0)
    try:
        return wait_for_safe_flight_state(node, state, recovery_wait, min_seq=seq_after_cancel)
    except (TimeoutError, KeyboardInterrupt, RuntimeError):
        return False


def execute_mission(node, client, goal, params, state, cancel_by_uuid_fn=cancel_goal_by_uuid):
    goal_uuid = UUID(uuid=list(uuid.uuid4().bytes))
    uuid_hex = bytes(goal_uuid.uuid).hex()
    send_future = client.send_goal_async(goal, goal_uuid=goal_uuid)
    try:
        handle = wait(node, send_future, MISSION_GOAL_ACCEPT_TIMEOUT_S)
    except (TimeoutError, KeyboardInterrupt) as exc:
        reconciled = False
        recovery_wait = (
            recovery_timeout_s(params)
            if isinstance(exc, TimeoutError) else MISSION_CANCEL_TIMEOUT_S
        )
        try:
            if send_future.done():
                try:
                    handle = send_future.result()
                except Exception:
                    handle = None
                if handle is not None:
                    if not handle.accepted:
                        reconciled = True
                        raise
                    reconciled = _cancel_handle_and_reconcile(node, handle, state, recovery_wait)
            else:
                try:
                    resp = cancel_by_uuid_fn(node, goal_uuid, MISSION_CANCEL_TIMEOUT_S)
                except Exception:
                    resp = None
                code = getattr(resp, 'return_code', None)
                if code in (CancelGoal.Response.ERROR_NONE, CancelGoal.Response.ERROR_GOAL_TERMINATED):
                    seq_after_cancel = state.get('seq', 0)
                    try:
                        reconciled = wait_for_safe_flight_state(
                            node, state, recovery_wait, min_seq=seq_after_cancel
                        )
                    except (TimeoutError, KeyboardInterrupt, RuntimeError):
                        reconciled = False
                elif code == CancelGoal.Response.ERROR_UNKNOWN_GOAL_ID:
                    try:
                        wait(node, send_future, min(MISSION_LATE_ACCEPT_WAIT_S, MISSION_CANCEL_TIMEOUT_S))
                    except (TimeoutError, KeyboardInterrupt, RuntimeError):
                        pass
                    if send_future.done():
                        try:
                            handle = send_future.result()
                        except Exception:
                            handle = None
                        if handle is not None:
                            if not handle.accepted:
                                reconciled = True
                            else:
                                reconciled = _cancel_handle_and_reconcile(
                                    node, handle, state, recovery_wait
                                )
        finally:
            if not reconciled:
                _unresolved_warning(uuid_hex)
        raise
    if not handle.accepted:
        raise RuntimeError('mission rejected: active execution or scenario mismatch')
    try:
        return wait(
            node,
            handle.get_result_async(),
            mission_result_timeout_s(params),
        )
    except (TimeoutError, KeyboardInterrupt) as exc:
        reconciled = False
        recovery_wait = (
            recovery_timeout_s(params)
            if isinstance(exc, TimeoutError) else MISSION_CANCEL_TIMEOUT_S
        )
        try:
            reconciled = _cancel_handle_and_reconcile(node, handle, state, recovery_wait)
        finally:
            if not reconciled:
                _unresolved_warning(uuid_hex)
        raise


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
        sub = node.create_subscription(
            FlightState, '/flight/state', lambda msg: record_flight_state(state, msg), 10
        )
        deadline = time.monotonic() + MISSION_READY_TIMEOUT_S
        while (state['msg'] is None or not state['msg'].ready) and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.2)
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
        node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except (RuntimeError, TimeoutError) as error:
        print(str(error), file=sys.stderr)
        raise SystemExit(1)
    except KeyboardInterrupt:
        raise SystemExit(130)
