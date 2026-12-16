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
)
import rclpy
from rclpy.action import ActionClient
from action_msgs.msg import GoalInfo
from action_msgs.srv import CancelGoal
from btcpp_ros2_interfaces.action import ExecuteTree
from flight_interfaces.msg import FlightState
from rclpy.signals import SignalHandlerOptions
from unique_identifier_msgs.msg import UUID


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


def wait_for_safe_flight_state(node, state, timeout_s):
    end = time.monotonic() + timeout_s
    while rclpy.ok() and time.monotonic() < end:
        current = state[0]
        if current is not None and not current.active and not current.recovering and current.safe:
            return True
        rclpy.spin_once(node, timeout_sec=.1)
    current = state[0]
    return bool(current is not None and not current.active and not current.recovering and current.safe)


def execute_mission(node, client, goal, params, state, cancel_by_uuid_fn=cancel_goal_by_uuid):
    goal_uuid = UUID(uuid=list(uuid.uuid4().bytes))
    uuid_hex = bytes(goal_uuid.uuid).hex()
    send_future = client.send_goal_async(goal, goal_uuid=goal_uuid)
    try:
        handle = wait(node, send_future, MISSION_GOAL_ACCEPT_TIMEOUT_S)
    except (TimeoutError, KeyboardInterrupt) as exc:
        reconciled = False
        if send_future.done():
            try:
                handle = send_future.result()
            except Exception:
                handle = None
            if handle is not None:
                if not handle.accepted:
                    raise
                try:
                    wait(node, handle.cancel_goal_async(), MISSION_CANCEL_TIMEOUT_S)
                    recovery_wait = (
                        float(params.get('recovery_timeout_s', 65.0))
                        if isinstance(exc, TimeoutError) else MISSION_CANCEL_TIMEOUT_S
                    )
                    reconciled = wait_for_safe_flight_state(node, state, recovery_wait)
                except (TimeoutError, KeyboardInterrupt, RuntimeError):
                    reconciled = False
        else:
            try:
                resp = cancel_by_uuid_fn(node, goal_uuid, MISSION_CANCEL_TIMEOUT_S)
            except Exception:
                resp = None
            if resp is not None and resp.return_code == CancelGoal.Response.ERROR_NONE:
                recovery_wait = (
                    float(params.get('recovery_timeout_s', 65.0))
                    if isinstance(exc, TimeoutError) else MISSION_CANCEL_TIMEOUT_S
                )
                try:
                    reconciled = wait_for_safe_flight_state(node, state, recovery_wait)
                except (TimeoutError, KeyboardInterrupt, RuntimeError):
                    reconciled = False
            elif resp is not None and resp.return_code == CancelGoal.Response.ERROR_UNKNOWN_GOAL_ID:
                current = state[0]
                reconciled = bool(
                    current is not None and not current.active and not current.recovering and current.safe
                )
        if not reconciled:
            print(
                f'unresolved mission execution {uuid_hex}; cancellation or safe landing unconfirmed — inspect /flight/state or restart',
                file=sys.stderr,
                flush=True,
            )
        raise
    if not handle.accepted:
        raise RuntimeError('mission rejected: active execution or scenario mismatch')
    try:
        return wait(
            node,
            handle.get_result_async(),
            mission_result_timeout_s(params),
        )
    except (TimeoutError, KeyboardInterrupt):
        try:
            wait(node, handle.cancel_goal_async(), MISSION_CANCEL_TIMEOUT_S)
        except (TimeoutError, KeyboardInterrupt, RuntimeError):
            print(
                f'unresolved mission execution {uuid_hex}; cancellation unconfirmed — inspect /flight/state or restart',
                file=sys.stderr,
                flush=True,
            )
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
        state = [None]
        sub = node.create_subscription(FlightState, '/flight/state', lambda msg: state.__setitem__(0, msg), 10)
        deadline = time.monotonic() + MISSION_READY_TIMEOUT_S
        while (state[0] is None or not state[0].ready) and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.2)
            if state[0] and (state[0].active or state[0].recovering or state[0].fault):
                raise RuntimeError('flight unavailable: ' + state[0].detail)
        if state[0] is None or not state[0].ready:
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
