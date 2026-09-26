#!/usr/bin/env python3
"""Isolated SITL test: pause the heartbeat owner and observe PX4 exit Offboard."""
import os
import signal
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from edra_interfaces.action import Takeoff
from px4_msgs.msg import VehicleStatus


def adapter_pid():
    for item in os.listdir('/proc'):
        if item.isdigit() and int(item) != os.getpid():
            try:
                cmd = open(f'/proc/{item}/cmdline', 'rb').read().replace(b'\0', b' ')
                if b'/edra_px4/flight_adapter' in cmd:
                    return int(item)
            except (OSError, PermissionError):
                pass
    raise RuntimeError('adapter process not found')


def spin_until(node, predicate, timeout):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
        if predicate():
            return True
    return False


def main():
    rclpy.init()
    node = Node('failsafe_test')
    state = {'nav': None}
    node.create_subscription(VehicleStatus, '/fmu/out/vehicle_status',
                             lambda msg: state.update(nav=msg.nav_state), qos_profile_sensor_data)
    client = ActionClient(node, Takeoff, '/flight/takeoff')
    if not client.wait_for_server(timeout_sec=60):
        raise SystemExit('takeoff action unavailable')
    goal = Takeoff.Goal()
    goal.altitude_m, goal.timeout_s = 2.0, 90.0
    future = client.send_goal_async(goal)
    if not spin_until(node, lambda: future.done(), 10) or not future.result().accepted:
        raise SystemExit('takeoff rejected')
    result = future.result().get_result_async()
    if not spin_until(node, lambda: result.done(), 100) or not result.result().result.success:
        raise SystemExit('takeoff failed')
    if state['nav'] != VehicleStatus.NAVIGATION_STATE_OFFBOARD:
        raise SystemExit('PX4 was not in Offboard before interruption')
    pid = adapter_pid()
    os.kill(pid, signal.SIGSTOP)
    try:
        exited = spin_until(node, lambda: state['nav'] != VehicleStatus.NAVIGATION_STATE_OFFBOARD, 8)
    finally:
        os.kill(pid, signal.SIGCONT)
    print(f'PX4 nav_state after heartbeat interruption: {state["nav"]}')
    node.destroy_node()
    rclpy.shutdown()
    raise SystemExit(0 if exited else 1)


if __name__ == '__main__':
    main()
