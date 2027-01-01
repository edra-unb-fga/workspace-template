#!/usr/bin/env python3
"""Isolated SITL test: pause the heartbeat owner and observe PX4 exit Offboard."""

import math
import os
import signal
import sys
import time
import uuid
from pathlib import Path

import rclpy
from flight_interfaces.action import Takeoff
from flight_interfaces.msg import FlightCode, MissionProgress, VehicleState
from flight_interfaces.srv import BeginMission, EndMission
from px4_msgs.msg import VehicleLandDetected, VehicleLocalPosition, VehicleStatus
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions
from unique_identifier_msgs.msg import UUID

from node_tools.qos import FLIGHT, SENSOR
from node_tools.service import RepeatableRequest
from px4_flight_adapter.topics import (
    VEHICLE_LAND_DETECTED_TOPIC,
    VEHICLE_LOCAL_POSITION_TOPIC,
    VEHICLE_STATUS_TOPIC,
)
from run_mission import cancel_goal_by_uuid, released_by

CLEANUP_TIMEOUT_S = 20.0
# PX4 is set to wait 1 s for the next heartbeat (COM_OF_LOSS_T). Until it reacts, the drone follows its last command.
REACTION_S = 2.0


def adapter_pid():
    for item in os.listdir('/proc'):
        if item.isdigit() and int(item) != os.getpid():
            try:
                cmd = Path(f'/proc/{item}/cmdline').read_bytes().replace(b'\0', b' ')
                if b'/px4_flight_adapter/flight_node' in cmd:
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


def end_mission(node, mission_id, adapter_state, success, deadline):
    """Asks until the adapter says that this mission is released: landed, disarmed and safe. The answer to EndMission
    says only that it has heard us."""
    started = time.monotonic()

    def released():
        return (
            started <= adapter_state['at']
            and time.monotonic() - adapter_state['at'] < 1.0
            and released_by(adapter_state['msg'], mission_id)
        )

    def remaining():
        return max(0.0, deadline - time.monotonic())

    end = node.create_client(EndMission, '/flight/end_mission')
    request = EndMission.Request(mission_id=mission_id, completed=success, reason='heartbeat interruption test')
    # A late BeginMission can arrive after the first try. EndMission only affects this ID.
    call = RepeatableRequest(node, end, request)
    while remaining() > 0 and rclpy.ok():
        future = call.ask(min(1.0, remaining()))
        if future is not None:
            spin_until(node, lambda fut=future: fut.done() or released(), min(3.0, remaining()))
            call.forget()
        if spin_until(node, released, min(1.0, remaining())):
            return True
    return False


def cleanup(node, pid, goal_uuid, mission_id, adapter_state, success):
    deadline = time.monotonic() + CLEANUP_TIMEOUT_S
    if pid is not None:
        os.kill(pid, signal.SIGCONT)
    if goal_uuid is not None:
        try:
            cancel_goal_by_uuid(node, goal_uuid, 3.0, action='/flight/takeoff')
        except (Exception, KeyboardInterrupt) as exc:
            print(f'takeoff cancellation failed: {exc}', file=sys.stderr)
    return end_mission(node, mission_id, adapter_state, success, deadline)


def run_test(node):
    state = {'nav': None, 'nav_since': 0.0, 'px4_time': 0.0}
    state |= {'ready': False, 'position': False, 'armed': False, 'disarmed': False, 'landed': False}
    adapter_state = {'msg': None, 'at': 0.0}
    node.create_subscription(
        VehicleState, '/flight/state', lambda msg: adapter_state.update(msg=msg, at=time.monotonic()), FLIGHT
    )
    node.create_subscription(
        VehicleStatus,
        VEHICLE_STATUS_TOPIC,
        lambda msg: state.update(
            nav=msg.nav_state,
            nav_since=msg.nav_state_timestamp / 1e6,
            ready=msg.pre_flight_checks_pass,
            armed=msg.arming_state == VehicleStatus.ARMING_STATE_ARMED,
            disarmed=msg.arming_state == VehicleStatus.ARMING_STATE_DISARMED,
        ),
        SENSOR,
    )
    node.create_subscription(
        VehicleLocalPosition,
        VEHICLE_LOCAL_POSITION_TOPIC,
        lambda msg: state.update(position=msg.xy_valid and msg.z_valid, px4_time=msg.timestamp / 1e6),
        SENSOR,
    )
    node.create_subscription(
        VehicleLandDetected,
        VEHICLE_LAND_DETECTED_TOPIC,
        lambda msg: state.update(landed=msg.landed),
        SENSOR,
    )
    if not spin_until(node, lambda: state['ready'] and state['position'], 60):
        raise SystemExit('PX4 preflight or local position unavailable')

    def adapter_ready():
        msg = adapter_state['msg']
        return msg is not None and (
            time.monotonic() - adapter_state['at'] < 1
            and msg.phase == VehicleState.PHASE_IDLE
            and msg.ground == VehicleState.GROUND_CAN_BE_PREPARED
        )

    if not spin_until(node, adapter_ready, 60):
        raise SystemExit('flight adapter did not report fresh landed/disarmed readiness')
    mission_id = f'failsafe-{uuid.uuid4()}'
    begin = node.create_client(BeginMission, '/flight/begin_mission')
    if not begin.wait_for_service(timeout_sec=10):
        raise SystemExit('flight mission service unavailable')
    # This test is the mission program, so it gives the sign of life. It must be PX4 that lands, and not the adapter.
    progress = node.create_publisher(MissionProgress, '/flight/mission_progress', FLIGHT)
    alive = MissionProgress(mission_id=mission_id)

    def sign_of_life():
        alive.completed_ticks += 1
        alive.header.stamp = node.get_clock().now().to_msg()
        progress.publish(alive)

    node.create_timer(0.1, sign_of_life)
    goal_uuid = pid = None
    may_have_begun = False
    success = safe = False
    try:
        may_have_begun = True
        begun = begin.call_async(BeginMission.Request(mission_id=mission_id))
        if not spin_until(node, begun.done, 10):
            raise SystemExit('flight mission start timed out')
        if not begun.result().accepted:
            may_have_begun = False
            raise SystemExit('flight mission rejected: ' + begun.result().message)
        client = ActionClient(node, Takeoff, '/flight/takeoff')
        if not client.wait_for_server(timeout_sec=60):
            raise SystemExit('takeoff action unavailable')
        goal = Takeoff.Goal(mission_id=mission_id, sequence=1, height=2.0)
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
        ending = result.result().result
        if ending.code != FlightCode.OK:
            raise SystemExit(f'takeoff failed: {ending.message} (code {ending.code})')
        if state['nav'] != VehicleStatus.NAVIGATION_STATE_OFFBOARD or not state['armed'] or state['landed']:
            raise SystemExit('PX4 was not airborne in Offboard before interruption')
        pid = adapter_pid()
        os.kill(pid, signal.SIGSTOP)
        # Both times are PX4's own. A message that was late makes the reaction look longer, never shorter.
        stopped = state['px4_time']
        exited = spin_until(node, lambda: state['nav'] != VehicleStatus.NAVIGATION_STATE_OFFBOARD, 30)
        nav_on_loss = state['nav']
        reaction = state['nav_since'] - stopped if exited else math.inf
        print(f'PX4 left Offboard {reaction:.2f} s after the adapter stopped, limit {REACTION_S} s', flush=True)
        auto_land = nav_on_loss == VehicleStatus.NAVIGATION_STATE_AUTO_LAND
        landed = exited and spin_until(node, lambda: state['landed'] and state['disarmed'], 90)
        success = bool(auto_land and landed and 0 < reaction <= REACTION_S)
    finally:
        if may_have_begun or pid is not None or goal_uuid is not None:
            try:
                safe = cleanup(node, pid, goal_uuid, mission_id, adapter_state, success)
            except (Exception, KeyboardInterrupt) as exc:
                print(f'failsafe cleanup failed: {exc}', file=sys.stderr)
            if not safe:
                print(f'unconfirmed release for {mission_id}', file=sys.stderr)
    print(
        f'PX4 heartbeat loss observed nav_state={nav_on_loss}; landed={state["landed"]}, armed={state["armed"]}, adapter_released={safe}'
    )
    return 0 if success and safe else 1


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Node('failsafe_test', parameter_overrides=[Parameter('use_sim_time', value=True)])
    try:
        raise SystemExit(run_test(node))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
