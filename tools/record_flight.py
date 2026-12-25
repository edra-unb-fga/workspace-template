"""Record an isolated x500 trial on the simulator clock and judge it."""

import argparse
import importlib
import json
import math
import time
from pathlib import Path

from flight_report import CANCELLED, CLOCK_STOPPED, GAPS, ROUTES, body_position, report, streams_ready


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


def record(node, data, trial='flight_trial'):
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from rclpy.qos import qos_profile_sensor_data

    from px4_flight_adapter import topics

    fly = importlib.import_module(trial).fly

    def now():
        return node.get_clock().now().nanoseconds / 1e9

    def pose(msg):
        stamp = msg.header.stamp
        t = stamp.sec + stamp.nanosec / 1e9
        p, q = msg.pose.position, msg.pose.orientation
        attitude = [q.x, q.y, q.z, q.w]
        xyz = body_position([p.x, p.y, p.z], attitude)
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
                'speed': math.hypot(m.vx, m.vy),
                'vz': -float(m.vz),
                'heading': 90 - math.degrees(m.heading),
                'valid': m.xy_valid and m.z_valid and m.v_xy_valid and m.v_z_valid,
            }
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

    node.create_subscription(PoseStamped, '/evaluation/vehicle_pose', pose, 100)
    node.create_subscription(
        topics.VehicleLocalPosition, topics.VEHICLE_LOCAL_POSITION_TOPIC, position, qos_profile_sensor_data
    )
    node.create_subscription(topics.VehicleStatus, topics.VEHICLE_STATUS_TOPIC, status, qos_profile_sensor_data)
    node.create_subscription(
        topics.VehicleLandDetected, topics.VEHICLE_LAND_DETECTED_TOPIC, landed, qos_profile_sensor_data
    )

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
                    **({'code': m.command} if kind == 'command' else {}),
                }
            )

        return receive

    node.create_subscription(topics.VehicleCommand, topics.VEHICLE_COMMAND_TOPIC, command('command'), 100)
    node.create_subscription(topics.OffboardControlMode, topics.OFFBOARD_CONTROL_MODE_TOPIC, command('heartbeat'), 100)
    node.create_subscription(topics.TrajectorySetpoint, topics.TRAJECTORY_SETPOINT_TOPIC, command('setpoint'), 100)

    node.create_subscription(topics.GotoSetpoint, topics.GOTO_SETPOINT_TOPIC, command('goto'), 100)

    def wait(predicate, seconds):
        wait_until(now, lambda: rclpy.spin_once(node, timeout_sec=0.1), predicate, seconds)

    fly(node, data, now, wait, lambda: streams_ready(data, now()))
    data['end'] = now()


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--next', action='store_true', help='fly flight_node, which is not in use yet')
    parser.add_argument('case', nargs='?', default='leg')
    args = parser.parse_args()
    case, trial = args.case, 'flight_trial_next' if args.next else 'flight_trial'
    own_cases = ('tour', 'replace', 'takeover', 'killed') if args.next else ()
    if case not in ((*ROUTES, *own_cases) if args.next else ('leg', *CANCELLED)):
        parser.error(f'unknown case {case}')
    path = Path(f'/artifacts/flight-{case}.json')
    if not json.loads(Path('/run/reference/scenario.json').read_text())['evaluation']['ground_truth']:
        raise SystemExit('flight-report needs ground truth. Start flight_report')
    data = {k: [] for k in GAPS}
    data.update(case=case, commands=[])
    rclpy.init()
    node = Node('flight_report', parameter_overrides=[Parameter('use_sim_time', value=True)])
    try:
        record(node, data, trial)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
        path.write_text(json.dumps(data))
        print(path)
    return 0 if case in own_cases else report(data)  # its own cases have judged themselves


if __name__ == '__main__':
    raise SystemExit(main())
