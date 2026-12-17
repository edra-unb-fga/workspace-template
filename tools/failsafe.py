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
from flight_interfaces.srv import BeginExecution, FinishExecution
from flight_interfaces.msg import FlightState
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
    adapter_state = {'msg': None, 'at': 0.}
    node.create_subscription(FlightState, '/flight/state',
                             lambda msg: adapter_state.update(msg=msg, at=time.monotonic()), 10)
    status_topic = (
        f'/fmu/out/vehicle_status_v{VehicleStatus.MESSAGE_VERSION}'
        if getattr(VehicleStatus, 'MESSAGE_VERSION', 0)
        else '/fmu/out/vehicle_status'
    )
    local_position_topic = (
        f'/fmu/out/vehicle_local_position_v{VehicleLocalPosition.MESSAGE_VERSION}'
        if getattr(VehicleLocalPosition, 'MESSAGE_VERSION', 0)
        else '/fmu/out/vehicle_local_position'
    )
    land_detected_topic = (
        f'/fmu/out/vehicle_land_detected_v{VehicleLandDetected.MESSAGE_VERSION}'
        if getattr(VehicleLandDetected, 'MESSAGE_VERSION', 0)
        else '/fmu/out/vehicle_land_detected'
    )
    node.create_subscription(VehicleStatus, status_topic,
                             lambda msg: state.update(nav=msg.nav_state, ready=msg.pre_flight_checks_pass,
                                                      armed=msg.arming_state == VehicleStatus.ARMING_STATE_ARMED),
                             qos_profile_sensor_data)
    node.create_subscription(VehicleLocalPosition, local_position_topic,
                             lambda msg: state.update(position=msg.xy_valid and msg.z_valid),
                             qos_profile_sensor_data)
    node.create_subscription(VehicleLandDetected, land_detected_topic,
                             lambda msg: state.update(landed=msg.landed), qos_profile_sensor_data)
    if not spin_until(node, lambda: state['ready'] and state['position'], 60):
        raise SystemExit('PX4 preflight or local position unavailable')
    def adapter_ready():
        msg = adapter_state['msg']
        return msg is not None and time.monotonic()-adapter_state['at'] < 1 and msg.ready
    if not spin_until(node, adapter_ready, 60):
        raise SystemExit('flight adapter did not report fresh landed/disarmed readiness')
    execution_id = f'failsafe-{time.monotonic_ns()}'
    begin = node.create_client(BeginExecution, '/flight/begin_execution')
    if not begin.wait_for_service(timeout_sec=10):
        raise SystemExit('flight execution service unavailable')
    request = BeginExecution.Request()
    request.execution_id = execution_id
    reservation = begin.call_async(request)
    if not spin_until(node, reservation.done, 10):
        raise SystemExit('flight execution reservation timed out')
    if not reservation.result().accepted:
        raise SystemExit('flight execution reservation rejected: '+reservation.result().message)
    client = ActionClient(node, Takeoff, '/flight/takeoff')
    if not client.wait_for_server(timeout_sec=60):
        raise SystemExit('takeoff action unavailable')
    goal = Takeoff.Goal()
    goal.execution_id = execution_id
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
        nav_on_loss = state['nav']
        landed = spin_until(node, lambda: state['landed'] and not state['armed'], 90) if exited else False
    finally:
        os.kill(pid, signal.SIGCONT)
    finish = node.create_client(FinishExecution, '/flight/finish_execution')
    if not finish.wait_for_service(timeout_sec=10):
        raise SystemExit('adapter did not resume after heartbeat test')
    request = FinishExecution.Request()
    request.execution_id, request.success, request.reason = execution_id, bool(exited and landed), 'heartbeat interruption test'
    safe = False
    resume_deadline = time.monotonic() + 15
    while time.monotonic() < resume_deadline and not safe:
        released = finish.call_async(request)
        safe = spin_until(node, released.done, 3) and released.result().safe
        def released_and_confirmed():
            msg = adapter_state['msg']
            return (msg is not None and time.monotonic()-adapter_state['at'] < 1
                    and msg.safe and msg.last_released_execution_id == execution_id
                    and msg.landed and not msg.armed and not msg.active
                    and not msg.recovering and not msg.fault)
        if not safe:
            safe = spin_until(node, released_and_confirmed, 1)
    print(f'PX4 heartbeat loss observed nav_state={nav_on_loss}; landed={state["landed"]}, armed={state["armed"]}, adapter_released={safe}')
    node.destroy_node()
    rclpy.shutdown()
    raise SystemExit(0 if exited and landed and safe else 1)


if __name__ == '__main__':
    main()
