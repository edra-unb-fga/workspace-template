"""PX4's and ROS's messages in the words of the flight core, and back. Translation only: nothing is decided here.

What is not known stays NaN or "not valid". It never becomes a zero.
"""

import math

import numpy as np
from flight_interfaces.action import GoTo, Hold, Land, Takeoff
from flight_interfaces.msg import FlightLimits, VehicleState
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry
from px4_msgs.msg import (
    BatteryStatus,
    GotoSetpoint,
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleOdometry,
    VehicleStatus,
)
from rclpy.time import Time

from . import flight_types as ft
from .frames import attitude, swap, swap_heading, yaw

NAN = math.nan
OFFBOARD_MODE = (1.0, 6.0)  # VEHICLE_CMD_DO_SET_MODE: custom mode, offboard
SYSTEM = 1  # PX4's and ours
ARM_OR_DISARM = VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM
COMMANDS = {  # what each sender sends
    ft.Sender.OFFBOARD: VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
    ft.Sender.ARM: ARM_OR_DISARM,
    ft.Sender.DISARM: ARM_OR_DISARM,
    ft.Sender.LAND: VehicleCommand.VEHICLE_CMD_NAV_LAND,
}


def time_msg(seconds):
    return Time(nanoseconds=round(seconds * 1e9)).to_msg()


def seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9


# ---- from PX4 ----
def status(msg, stamp, boot):
    return ft.Status(
        stamp,
        armed=msg.arming_state == VehicleStatus.ARMING_STATE_ARMED,
        nav=msg.nav_state,
        selected_mode=msg.nav_state_user_intention,
        failsafe=msg.failsafe,
        pilot_took_over=msg.failsafe_and_user_took_over,
        checks_pass=msg.pre_flight_checks_pass,
        arm_reason=msg.latest_arming_reason,
        disarm_reason=msg.latest_disarming_reason,
        armed_since=msg.armed_time,  # raw, as the core wants them
        mode_since=msg.nav_state_timestamp,
        boot=boot,
    )


def position(msg, stamp, heading_aligned, ros_stamp=0.0):
    east, north, _ = swap((*msg.delta_xy, 0.0))
    return ft.Position(
        stamp,
        swap((msg.x, msg.y, msg.z)),
        swap((msg.vx, msg.vy, msg.vz)),
        swap_heading(msg.heading) if math.isfinite(msg.heading) else NAN,
        valid=msg.xy_valid and msg.z_valid and msg.v_xy_valid and msg.v_z_valid,
        heading_aligned=heading_aligned,
        dead_reckoning=msg.dead_reckoning,
        sideways_resets=msg.xy_reset_counter,
        sideways_delta=(east, north),
        height_resets=msg.z_reset_counter,
        height_delta=-msg.delta_z,
        heading_resets=msg.heading_reset_counter,
        ros_stamp=ros_stamp,
    )


def battery(flags, stamp, newest):
    """flags: FailsafeFlags, which has the worst warning of all batteries. newest: BatteryStatus, or None."""
    level = ft.BatteryLevel(min(flags.battery_warning, ft.BatteryLevel.CRITICAL - 1) + 1)
    if flags.battery_unhealthy:
        level = ft.BatteryLevel.CRITICAL
    elif flags.battery_warning == BatteryStatus.WARNING_NONE and not (newest and newest.connected):
        level = ft.BatteryLevel.UNKNOWN  # no battery reports
    known = newest is not None and newest.connected and newest.remaining >= 0
    return ft.Battery(stamp, level, newest.remaining if known else NAN)


def ack(msg, stamp):
    """None if this answers somebody else. PX4 repeats who asked, and what for."""
    if msg.target_system != SYSTEM or COMMANDS.get(msg.target_component) != msg.command:
        return None
    return ft.Ack(stamp, msg.target_component, msg.result)


# ---- to PX4 ----
def to_px4(item):
    """The message for one output of the core. None of them has a timestamp: PX4 puts in the moment of arrival."""
    match item:
        case ft.Heartbeat():
            # PX4 has no name of its own for a goto command here. Both kinds that we send are position control.
            return OffboardControlMode(position=True)
        case ft.GotoSetpoint():
            return GotoSetpoint(
                position=swap(item.position),
                flag_control_heading=item.heading is not None,
                heading=NAN if item.heading is None else swap_heading(item.heading),
                flag_set_max_horizontal_speed=item.max_horizontal_speed is not None,
                max_horizontal_speed=NAN if item.max_horizontal_speed is None else float(item.max_horizontal_speed),
                flag_set_max_vertical_speed=item.max_vertical_speed is not None,
                max_vertical_speed=NAN if item.max_vertical_speed is None else float(item.max_vertical_speed),
                flag_set_max_heading_rate=item.max_yaw_rate is not None,
                max_heading_rate=NAN if item.max_yaw_rate is None else float(item.max_yaw_rate),
            )
        case ft.RestartSetpoint():
            return TrajectorySetpoint(
                position=swap(item.position),
                velocity=swap(item.velocity),
                acceleration=[NAN] * 3,
                jerk=[NAN] * 3,
                yaw=swap_heading(item.heading),
                yawspeed=NAN,
            )
        case ft.SelectOffboard():
            return _command(item, *OFFBOARD_MODE)
        case ft.Arm():
            return _command(item, 1.0)
        case ft.Disarm() | ft.AskToLand():
            return _command(item)
    raise TypeError(f'nothing in PX4 for {item}')


def _command(item, param1=0.0, param2=0.0):
    return VehicleCommand(
        command=COMMANDS[item.sender],
        param1=param1,
        param2=param2,
        target_system=SYSTEM,
        target_component=1,
        source_system=SYSTEM,
        source_component=int(item.sender),
        from_external=True,
    )


# ---- goals ----
def point(msg, from_ros):
    stamp = seconds(msg.header.stamp)
    p = msg.point
    return ft.Point(msg.header.frame_id, p.x, p.y, p.z, from_ros(stamp) if stamp else None)


def goal(request, from_ros):
    """from_ros: turns the stamp of a sender into flight time."""
    match request:
        case Takeoff.Goal():
            return ft.Takeoff(
                request.mission_id, request.sequence, request.height, request.max_climb_speed, request.timeout
            )
        case GoTo.Goal():
            return ft.GoTo(
                request.mission_id,
                request.sequence,
                point(request.target, from_ros),
                heading_mode=request.heading_mode,
                heading=request.heading,
                face_point=point(request.face_point, from_ros),
                max_horizontal_speed=request.max_horizontal_speed,
                max_vertical_speed=request.max_vertical_speed,
                max_yaw_rate=request.max_yaw_rate,
                tolerance=request.tolerance,
                settle_time=request.settle_time,
                timeout=request.timeout,
            )
        case Hold.Goal():
            return ft.Hold(request.mission_id, request.sequence, request.duration, request.until_replaced)
        case Land.Goal():
            return ft.Land(request.mission_id, request.sequence)
    raise TypeError(f'not a goal: {request}')


def limits(msg):
    return ft.Limits(**{name: getattr(msg, name) for name in msg.get_fields_and_field_types()})


def limits_msg(item):
    values = {} if item is None else vars(item)
    return FlightLimits(**{name: value if isinstance(value, bool) else float(value) for name, value in values.items()})


def final_pose(pose, stamp):
    """pose: x, y, z and heading in ``mission``, or None when the position is not known."""
    return mission_pose(pose or (NAN, NAN, NAN, NAN), stamp)


def mission_pose(pose, stamp):
    """pose: x, y, z and heading in ``mission``."""
    x, y, z, heading = pose
    msg = PoseStamped()
    msg.header.stamp, msg.header.frame_id = time_msg(stamp), 'mission'
    msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = x, y, z
    _turn(msg.pose.orientation, level(heading))
    return msg


# ---- state and pose ----
def vehicle_state(state, stamp, last_jump):
    """stamp: of the newest position in it. last_jump: when the newest jump was measured. Both in ROS time, or 0."""
    msg = VehicleState()
    msg.header.stamp, msg.header.frame_id = time_msg(stamp), 'map'
    for name, value in vars(state).items():
        if name == 'last_jump':
            msg.last_jump = time_msg(last_jump)
        elif isinstance(value, bool | str | float):
            setattr(msg, name, value)
        else:
            setattr(msg, name, int(value))
    return msg


def level(heading):
    """The quaternion (x y z w) of something level with this heading."""
    return 0.0, 0.0, math.sin(heading / 2), math.cos(heading / 2)


def _turn(msg, q):
    msg.x, msg.y, msg.z, msg.w = q


def transform(child, stamp, place, q):
    msg = TransformStamped()
    msg.header.stamp, msg.header.frame_id, msg.child_frame_id = time_msg(stamp), 'map', child
    t = msg.transform.translation
    t.x, t.y, t.z = place
    _turn(msg.transform.rotation, q)
    return msg


def odometry(msg, stamp, known):
    """nav_msgs/Odometry from VehicleOdometry: pose in ``map``, speed in ``base_link``, with PX4's own variances.

    known: PX4 marks this position as valid. Otherwise the place, the attitude and the speed are NaN.
    """
    out = Odometry()
    out.header.stamp, out.header.frame_id, out.child_frame_id = time_msg(stamp), 'map', 'base_link'
    in_ned = (msg.pose_frame, msg.velocity_frame) == (
        VehicleOdometry.POSE_FRAME_NED,
        VehicleOdometry.VELOCITY_FRAME_NED,
    )
    place, q = swap(msg.position), attitude(msg.q)
    velocity = np.array(swap(msg.velocity))
    if not (known and in_ned and all(map(math.isfinite, (*place, *q, *velocity)))):
        place, q, velocity = (NAN,) * 3, (NAN,) * 4, np.full(3, NAN)
    turn = _matrix(q)  # from base_link to map
    pose, twist = out.pose.pose, out.twist.twist
    pose.position.x, pose.position.y, pose.position.z = place
    _turn(pose.orientation, q)
    twist.linear.x, twist.linear.y, twist.linear.z = map(float, turn.T @ velocity)
    # From forward/right/down to forward/left/up.
    x, y, z = map(float, msg.angular_velocity)
    twist.angular.x, twist.angular.y, twist.angular.z = x, -y, -z
    north, east, up = map(float, msg.position_variance)
    pose_cov, twist_cov = np.zeros((6, 6)), np.zeros((6, 6))
    pose_cov[:3, :3] = np.diag((east, north, up))
    pose_cov[3:, 3:] = turn @ np.diag(msg.orientation_variance) @ turn.T  # PX4 has it along the drone's axes
    north, east, up = map(float, msg.velocity_variance)
    twist_cov[:3, :3] = turn.T @ np.diag((east, north, up)) @ turn
    twist_cov[3:, 3:] = np.diag((NAN, NAN, NAN))  # PX4 does not say
    out.pose.covariance, out.twist.covariance = pose_cov.ravel(), twist_cov.ravel()
    return out


def transforms(pose, mission_id='', origin=None, heading=0.0):
    """map to everything, from one odometry message. The rest is the core's mission, if there is one."""
    p, o = pose.pose.pose.position, pose.pose.pose.orientation
    stamp, place, q = seconds(pose.header.stamp), (p.x, p.y, p.z), (o.x, o.y, o.z, o.w)
    out = [transform('base_link', stamp, place, q), transform('body_level', stamp, place, level(yaw(q)))]
    if mission_id:
        out.append(transform('mission', stamp, origin, level(0.0)))
        out.append(transform('takeoff', stamp, origin, level(heading)))
    return out


def _matrix(q):
    x, y, z, w = q
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )
