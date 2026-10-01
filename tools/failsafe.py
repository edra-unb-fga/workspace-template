#!/usr/bin/env python3
"""Isolated SITL test: pause the heartbeat owner and observe PX4 exit Offboard."""
import os
import signal
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from flight_interfaces.action import Takeoff
from px4_msgs.msg import VehicleLandDetected, VehicleLocalPosition, VehicleStatus


def adapter_pid():
    for item in os.listdir('/proc'):
        if item.isdigit() and int(item) != os.getpid():
            try:
                cmd = open(f'/proc/{item}/cmdline', 'rb').read().replace(b'\0', b' ')
                if b'/px4_flight_adapter/flight_adapter' in cmd:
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
    state = {'nav': None, 'ready': False, 'position': False, 'armed': False, 'landed': False}
    node.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v1',
                             lambda msg: state.update(nav=msg.nav_state, ready=msg.pre_flight_checks_pass,
                                                      armed=msg.arming_state == VehicleStatus.ARMING_STATE_ARMED),
                             qos_profile_sensor_data)
    node.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1',
                             lambda msg: state.update(position=msg.xy_valid and msg.z_valid),
                             qos_profile_sensor_data)
    node.create_subscription(VehicleLandDetected, '/fmu/out/vehicle_land_detected',
                             lambda msg: state.update(landed=msg.landed), qos_profile_sensor_data)
    if not spin_until(node, lambda: state['ready'] and state['position'], 60):
        raise SystemExit('PX4 preflight or local position unavailable')
    client = ActionClient(node, Takeoff, '/flight/takeoff')
    if not client.wait_for_server(timeout_sec=60):
        raise SystemExit('takeoff action unavailable')
    goal = Takeoff.Goal()
    goal.altitude_m, goal.timeout_s = 2.0, 90.0
    handle = None
    accept_deadline = time.monotonic() + 20
    while time.monotonic() < accept_deadline:
        future = client.send_goal_async(goal)
        if spin_until(node, lambda: future.done(), 5) and future.result().accepted:
            handle = future.result()
            break
        time.sleep(0.5)
    if handle is None:
        raise SystemExit('takeoff rejected')
    result = handle.get_result_async()
    if not spin_until(node, lambda: result.done(), 100) or not result.result().result.success:
        raise SystemExit('takeoff failed')
    if state['nav'] != VehicleStatus.NAVIGATION_STATE_OFFBOARD or not state['armed'] or state['landed']:
        raise SystemExit('PX4 was not airborne in Offboard before interruption')
    pid = adapter_pid()
    os.kill(pid, signal.SIGSTOP)
    try:
        exited = spin_until(node, lambda: state['nav'] != VehicleStatus.NAVIGATION_STATE_OFFBOARD, 30)
        landed = spin_until(node, lambda: state['landed'] and not state['armed'], 90) if exited else False
    finally:
        os.kill(pid, signal.SIGCONT)
    print(f'PX4 after heartbeat interruption: nav_state={state["nav"]}, landed={state["landed"]}, armed={state["armed"]}')
    node.destroy_node()
    rclpy.shutdown()
    raise SystemExit(0 if exited and landed else 1)


if __name__ == '__main__':
    main()
