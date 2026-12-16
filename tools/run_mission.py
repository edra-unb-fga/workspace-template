#!/usr/bin/env python3
"""Bounded client for the selected scenario's official ExecuteTree action."""
import argparse
import json
import time
import sys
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
from action_msgs.srv import CancelGoal
from btcpp_ros2_interfaces.action import ExecuteTree
from flight_interfaces.msg import FlightState
from rclpy.signals import SignalHandlerOptions


def wait(node, future, seconds):
    end = time.monotonic() + seconds
    while rclpy.ok() and not future.done() and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=.1)
    if not future.done():
        raise TimeoutError('ROS request timed out')
    return future.result()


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
        handle = wait(node, client.send_goal_async(goal), MISSION_GOAL_ACCEPT_TIMEOUT_S)
        if not handle.accepted:
            raise RuntimeError('mission rejected: active execution or scenario mismatch')
        try:
            result = wait(
                node,
                handle.get_result_async(),
                mission_result_timeout_s(data['mission']['parameters']),
            )
        except (TimeoutError, KeyboardInterrupt):
            wait(node, handle.cancel_goal_async(), MISSION_CANCEL_TIMEOUT_S)
            raise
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
