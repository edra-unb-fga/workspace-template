"""Record an isolated trial on the simulator clock and judge it."""

import argparse
import json
import math
import select
import sys
import time
from pathlib import Path

from flight_report import CLOCK_STOPPED, GAPS, ROUTES, body_position, check_localization, report, streams_ready
from px4_settings import (
    VISION_FORBIDDEN_ESTIMATOR,
    VISION_FORBIDDEN_LOCAL,
    VISION_REQUIRED_ESTIMATOR,
    VISION_REQUIRED_FAILSAFE,
)
from scenario import aruco_node

OWN_CASES = ('tour', 'replace', 'takeover', 'killed')  # see flight_trial.py


def wait_until(now, spin, predicate, seconds):
    start = last = now()
    tick = time.monotonic()
    while not last or not predicate():
        spin()
        t = now()
        if t < last or time.monotonic() - tick > CLOCK_STOPPED:
            raise RuntimeError('simulation clock stopped or reversed')
        if t != last:
            tick = time.monotonic()
            last = t
        if not start:
            start = t
        if t - start > seconds:
            raise RuntimeError('trial timeout')


def observe(data, now, wait):
    """Only the operator ends the recording. A first disarm need not be the last."""
    wait(lambda: streams_ready(data, now()) and not data['status'][-1]['armed'] and data['landed'][-1]['value'], 60)
    data['start'] = max(now(), *(data[k][-1]['t'] for k in GAPS))
    print('Ready. Run the mission separately, then press Enter here to finish recording.', flush=True)
    wait(lambda: bool(select.select([sys.stdin], [], [], 0)[0]), 600)


def command_fields(msg):
    fields = {'code': msg.command, 'source_system': msg.source_system, 'source_component': msg.source_component}
    if msg.command == msg.VEHICLE_CMD_DO_SET_MODE:
        fields['mode'] = [msg.param1, msg.param2, msg.param3]
    return fields


def record(node, data, body_height):
    import rclpy
    from geometry_msgs.msg import PoseStamped

    from node_tools.qos import RECORD, SENSOR
    from px4_flight_adapter import topics

    def now():
        return node.get_clock().now().nanoseconds / 1e9

    def pose(msg):
        stamp = msg.header.stamp
        t = stamp.sec + stamp.nanosec / 1e9
        p, q = msg.pose.position, msg.pose.orientation
        attitude = [q.x, q.y, q.z, q.w]
        xyz = body_position([p.x, p.y, p.z], attitude, body_height)
        rows = data['truth']
        if rows:
            dt = t - rows[-1]['t']
            if dt <= 0:
                raise RuntimeError('truth clock did not advance')
            velocity = [(a - b) / dt for a, b in zip(xyz, rows[-1]['p'], strict=True)]
        else:
            velocity = None
        rows.append({'t': t, 'p': xyz, 'q': attitude, 'v': velocity})

    def position(m):
        data['estimate'].append(
            {
                't': m.timestamp / 1e6,
                'p': [float(m.y), float(m.x), -float(m.z)],  # east, north, up from where PX4 started
                'speed': math.hypot(m.vx, m.vy),
                'vz': -float(m.vz),
                'heading': 90 - math.degrees(m.heading),
                'valid': m.xy_valid and m.z_valid and m.v_xy_valid and m.v_z_valid,
                **{flag: bool(getattr(m, flag)) for flag in VISION_FORBIDDEN_LOCAL},
            }
        )

    def estimator(m):
        flags = (*VISION_REQUIRED_ESTIMATOR, *VISION_FORBIDDEN_ESTIMATOR)
        data['estimator'].append({'t': m.timestamp / 1e6, **{flag: bool(getattr(m, flag)) for flag in flags}})

    def failsafe_flags(m):
        data['failsafe_flags'].append(
            {'t': m.timestamp / 1e6, **{flag: bool(getattr(m, flag)) for flag in VISION_REQUIRED_FAILSAFE}}
        )

    def status(m):
        data['status'].append(
            {
                't': m.timestamp / 1e6,
                'seen': now(),
                'armed': m.arming_state == m.ARMING_STATE_ARMED,
                'failsafe': m.failsafe,
                'offboard': m.nav_state == m.NAVIGATION_STATE_OFFBOARD,
                'landing': m.nav_state in (m.NAVIGATION_STATE_AUTO_LAND, m.NAVIGATION_STATE_DESCEND),
            }
        )

    def landed(m):
        data['landed'].append({'t': m.timestamp / 1e6, 'value': m.landed})

    node.create_subscription(PoseStamped, '/evaluation/vehicle_pose', pose, RECORD)
    node.create_subscription(topics.VehicleLocalPosition, topics.VEHICLE_LOCAL_POSITION_TOPIC, position, SENSOR)
    node.create_subscription(topics.VehicleStatus, topics.VEHICLE_STATUS_TOPIC, status, SENSOR)
    node.create_subscription(topics.VehicleLandDetected, topics.VEHICLE_LAND_DETECTED_TOPIC, landed, SENSOR)
    node.create_subscription(topics.EstimatorStatusFlags, topics.ESTIMATOR_STATUS_FLAGS_TOPIC, estimator, SENSOR)
    node.create_subscription(topics.FailsafeFlags, topics.FAILSAFE_FLAGS_TOPIC, failsafe_flags, SENSOR)

    def command(kind):
        def receive(m):
            seen = now()
            # 0 lets PX4 take the moment of arrival, and here it is the same. Two topics can arrive in either order.
            stamp = {'t': m.timestamp / 1e6} if m.timestamp else {'t': seen, 'on_arrival': True}
            data['commands'].append(
                {
                    **stamp,
                    'seen': seen,
                    'kind': kind,
                    **(command_fields(m) if kind == 'command' else {}),
                }
            )

        return receive

    node.create_subscription(topics.VehicleCommand, topics.VEHICLE_COMMAND_TOPIC, command('command'), RECORD)
    node.create_subscription(
        topics.OffboardControlMode, topics.OFFBOARD_CONTROL_MODE_TOPIC, command('heartbeat'), RECORD
    )
    node.create_subscription(topics.TrajectorySetpoint, topics.TRAJECTORY_SETPOINT_TOPIC, command('setpoint'), RECORD)

    node.create_subscription(topics.GotoSetpoint, topics.GOTO_SETPOINT_TOPIC, command('goto'), RECORD)

    def wait(predicate, seconds):
        wait_until(now, lambda: rclpy.spin_once(node, timeout_sec=0.1), predicate, seconds)

    if data.get('case') == 'round-trip':
        observe(data, now, wait)
    else:
        from flight_trial import fly

        fly(node, data, now, wait, lambda: streams_ready(data, now()))
    data['end'] = now()


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('case', nargs='?', default='leg', choices=(*ROUTES, *OWN_CASES, 'round-trip'))
    case = parser.parse_args().case
    path = Path(f'/artifacts/flight-{case}.json')
    scenario = json.loads(Path('/run/reference/scenario.json').read_text())
    if not scenario['evaluation']['ground_truth']:
        raise SystemExit('flight-report needs ground truth. Start flight_report')
    data = {k: [] for k in GAPS}
    data.update(
        case=case,
        commands=[],
        position_sources=scenario['vehicle']['position']['sources'],
        estimator=[],
        failsafe_flags=[],
    )
    if case == 'round-trip':
        if 'arena' not in scenario:
            raise SystemExit('Recording a round trip needs an arena')
        data['arena'] = json.loads(Path('/run/reference/evaluation/arena.json').read_text())
        data['feet_m'] = scenario['vehicle']['shape']['feet_m']
        aruco = aruco_node(scenario)
        if aruco is not None and 'target_ids' not in aruco['parameters']:
            data['target_marker'] = {
                'id': aruco['parameters']['target_id'],
                'dictionary': aruco['parameters']['dictionary'],
            }
        mission = scenario['mission']
        if mission['package'] == 'reference_missions' and mission['tree'] == 'MultiFlight':
            data['multi_flight'] = {key: mission['parameters'][key] for key in ('takeoff_m', 'waypoint_enu_m')}
    rclpy.init()
    node = Node('flight_report', parameter_overrides=[Parameter('use_sim_time', value=True)])
    try:
        record(node, data, scenario['vehicle']['shape']['body_height_m'])
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
        path.write_text(json.dumps(data))
        print(path)
    if case == 'round-trip':
        return 0
    if case == 'tour':
        from flight_trial import judge_tour

        try:
            judge_tour(data)
        except (ValueError, RuntimeError) as exc:
            print('FAIL tour:', exc)
            return 1
        return 0
    if case in OWN_CASES:
        failures = check_localization(data, data['takeoff'], data['end'])
        if failures:
            print('FAIL', *failures)
            return 1
        return 0
    return report(data)


if __name__ == '__main__':
    raise SystemExit(main())
