#!/usr/bin/env python3
"""Isolated SITL test: pause the heartbeat owner and observe PX4 exit Offboard."""

import os
import signal
import sys
import time
import uuid
from pathlib import Path

import rclpy
from flight_interfaces.action import Takeoff
from flight_interfaces.msg import FlightState
from flight_interfaces.srv import BeginExecution, FinishExecution
from px4_msgs.msg import VehicleLandDetected, VehicleLocalPosition, VehicleStatus
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from unique_identifier_msgs.msg import UUID

from px4_flight_adapter.topics import (
    VEHICLE_LAND_DETECTED_TOPIC,
    VEHICLE_LOCAL_POSITION_TOPIC,
    VEHICLE_STATUS_TOPIC,
)
from run_mission import cancel_goal_by_uuid

CLEANUP_TIMEOUT_S = 20.0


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


def adapter_pid():
    for item in os.listdir('/proc'):
        if item.isdigit() and int(item) != os.getpid():
            try:
                cmd = Path(f'/proc/{item}/cmdline').read_bytes().replace(b'\0', b' ')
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


def finish_reservation(node, execution_id, adapter_state, success, deadline):
    started = time.monotonic()

    def released():
        return (
            started <= adapter_state['at']
            and time.monotonic() - adapter_state['at'] < 1.0
            and released_by(adapter_state['msg'], execution_id)
        )

    def remaining():
        return max(0.0, deadline - time.monotonic())

    finish = node.create_client(FinishExecution, '/flight/finish_execution')
    request = FinishExecution.Request(execution_id=execution_id, success=success, reason='heartbeat interruption test')
    # A lost Begin reply can race a first rejected finish. Retry only this ID.
    while remaining() > 0 and rclpy.ok():
        if not finish.wait_for_service(timeout_sec=min(1.0, remaining())):
            if spin_until(node, released, min(0.2, remaining())):
                return True
            continue
        future = finish.call_async(request)
        if spin_until(node, lambda fut=future: fut.done() or released(), min(3.0, remaining())):
            if released():
                return True
            reply = future.result()
            if reply.accepted and reply.safe and reply.status == FinishExecution.Response.STATUS_RELEASED:
                return True
            if reply.accepted and reply.status == FinishExecution.Response.STATUS_UNCONFIRMED:
                return False
        if spin_until(node, released, min(1.0, remaining())):
            return True
    return False


def cleanup(node, pid, goal_uuid, execution_id, adapter_state, success):
    deadline = time.monotonic() + CLEANUP_TIMEOUT_S
    if pid is not None:
        os.kill(pid, signal.SIGCONT)
    if goal_uuid is not None:
        try:
            cancel_goal_by_uuid(node, goal_uuid, 3.0, action='/flight/takeoff')
        except (Exception, KeyboardInterrupt) as exc:
            print(f'takeoff cancellation failed: {exc}', file=sys.stderr)
    return finish_reservation(node, execution_id, adapter_state, success, deadline)


def run_test(node):
    state = {'nav': None, 'ready': False, 'position': False, 'armed': False, 'disarmed': False, 'landed': False}
    adapter_state = {'msg': None, 'at': 0.0}
    node.create_subscription(
        FlightState, '/flight/state', lambda msg: adapter_state.update(msg=msg, at=time.monotonic()), 10
    )
    node.create_subscription(
        VehicleStatus,
        VEHICLE_STATUS_TOPIC,
        lambda msg: state.update(
            nav=msg.nav_state,
            ready=msg.pre_flight_checks_pass,
            armed=msg.arming_state == VehicleStatus.ARMING_STATE_ARMED,
            disarmed=msg.arming_state == VehicleStatus.ARMING_STATE_DISARMED,
        ),
        qos_profile_sensor_data,
    )
    node.create_subscription(
        VehicleLocalPosition,
        VEHICLE_LOCAL_POSITION_TOPIC,
        lambda msg: state.update(position=msg.xy_valid and msg.z_valid),
        qos_profile_sensor_data,
    )
    node.create_subscription(
        VehicleLandDetected,
        VEHICLE_LAND_DETECTED_TOPIC,
        lambda msg: state.update(landed=msg.landed),
        qos_profile_sensor_data,
    )
    if not spin_until(node, lambda: state['ready'] and state['position'], 60):
        raise SystemExit('PX4 preflight or local position unavailable')

    def adapter_ready():
        msg = adapter_state['msg']
        return msg is not None and time.monotonic() - adapter_state['at'] < 1 and msg.ready

    if not spin_until(node, adapter_ready, 60):
        raise SystemExit('flight adapter did not report fresh landed/disarmed readiness')
    execution_id = f'failsafe-{uuid.uuid4()}'
    begin = node.create_client(BeginExecution, '/flight/begin_execution')
    if not begin.wait_for_service(timeout_sec=10):
        raise SystemExit('flight execution service unavailable')
    request = BeginExecution.Request()
    request.execution_id = execution_id
    goal_uuid = pid = None
    may_hold_reservation = False
    success = safe = False
    try:
        may_hold_reservation = True
        reservation = begin.call_async(request)
        if not spin_until(node, reservation.done, 10):
            raise SystemExit('flight execution reservation timed out')
        if not reservation.result().accepted:
            may_hold_reservation = False
            raise SystemExit('flight execution reservation rejected: ' + reservation.result().message)
        client = ActionClient(node, Takeoff, '/flight/takeoff')
        if not client.wait_for_server(timeout_sec=60):
            raise SystemExit('takeoff action unavailable')
        goal = Takeoff.Goal(execution_id=execution_id, altitude_m=2.0, timeout_s=90.0)
        goal_uuid = UUID(uuid=list(uuid.uuid4().bytes))
        future = client.send_goal_async(goal, goal_uuid=goal_uuid)
        if not spin_until(node, future.done, 20):
            raise SystemExit('takeoff acceptance timed out')
        handle = future.result()
        if not handle.accepted:
            goal_uuid = None
            raise SystemExit('takeoff rejected')
        result = handle.get_result_async()
        if not spin_until(node, result.done, 100):
            raise SystemExit('takeoff timed out')
        goal_uuid = None  # terminal goal
        if not result.result().result.success:
            raise SystemExit('takeoff failed')
        if state['nav'] != VehicleStatus.NAVIGATION_STATE_OFFBOARD or not state['armed'] or state['landed']:
            raise SystemExit('PX4 was not airborne in Offboard before interruption')
        pid = adapter_pid()
        os.kill(pid, signal.SIGSTOP)
        exited = spin_until(node, lambda: state['nav'] != VehicleStatus.NAVIGATION_STATE_OFFBOARD, 30)
        nav_on_loss = state['nav']
        auto_land = nav_on_loss == VehicleStatus.NAVIGATION_STATE_AUTO_LAND
        landed = exited and spin_until(node, lambda: state['landed'] and state['disarmed'], 90)
        success = bool(auto_land and landed)
    finally:
        if may_hold_reservation or pid is not None or goal_uuid is not None:
            try:
                safe = cleanup(node, pid, goal_uuid, execution_id, adapter_state, success)
            except (Exception, KeyboardInterrupt) as exc:
                print(f'failsafe cleanup failed: {exc}', file=sys.stderr)
            if not safe:
                print(f'unconfirmed release for {execution_id}', file=sys.stderr)
    print(
        f'PX4 heartbeat loss observed nav_state={nav_on_loss}; landed={state["landed"]}, armed={state["armed"]}, adapter_released={safe}'
    )
    return 0 if success and safe else 1


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Node('failsafe_test')
    try:
        raise SystemExit(run_test(node))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
