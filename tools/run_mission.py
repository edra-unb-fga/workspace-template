#!/usr/bin/env python3
"""Bounded client for the selected scenario's official ExecuteTree action."""
import argparse
import json
import time
from pathlib import Path
import rclpy
from rclpy.action import ActionClient
from action_msgs.srv import CancelGoal
from btcpp_ros2_interfaces.action import ExecuteTree
from flight_interfaces.msg import FlightState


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
    rclpy.init()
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
        ready = [False]
        sub = node.create_subscription(FlightState, '/flight/state', lambda msg: ready.__setitem__(0, msg.ready), 10)
        deadline = time.monotonic() + 120
        while not ready[0] and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.2)
        if not ready[0]:
            raise RuntimeError('flight adapter not ready; inspect /flight/state or restart')
        client = ActionClient(node, ExecuteTree, '/mission/execute')
        if not client.wait_for_server(timeout_sec=10):
            raise RuntimeError('mission executor unavailable')
        goal = ExecuteTree.Goal()
        goal.target_tree = data['mission']['tree']
        handle = wait(node, client.send_goal_async(goal), 10)
        if not handle.accepted:
            raise RuntimeError('mission rejected: active execution or scenario mismatch')
        try:
            result = wait(node, handle.get_result_async(), data['mission']['parameters']['mission_timeout_s'] + 90)
        except TimeoutError:
            wait(node, handle.cancel_goal_async(), 5)
            raise
        print(f'mission status={result.status}: {result.result.return_message}', flush=True)
        return 0 if result.status == 4 else 1
    finally:
        node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
