"""PX4 topic names qualified by the installed message versions."""

from px4_msgs.msg import (
    BatteryStatus,
    EstimatorStatusFlags,
    FailsafeFlags,
    GotoSetpoint,
    OffboardControlMode,
    TimesyncStatus,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleCommandAck,
    VehicleLandDetected,
    VehicleLocalPosition,
    VehicleOdometry,
    VehicleStatus,
)


def versioned_px4_topic(base_topic, msg_cls):
    version = getattr(msg_cls, 'MESSAGE_VERSION', 0)
    return f'{base_topic}_v{version}' if version else base_topic


OFFBOARD_CONTROL_MODE_TOPIC = versioned_px4_topic('/fmu/in/offboard_control_mode', OffboardControlMode)
GOTO_SETPOINT_TOPIC = versioned_px4_topic('/fmu/in/goto_setpoint', GotoSetpoint)
TRAJECTORY_SETPOINT_TOPIC = versioned_px4_topic('/fmu/in/trajectory_setpoint', TrajectorySetpoint)
VEHICLE_COMMAND_TOPIC = versioned_px4_topic('/fmu/in/vehicle_command', VehicleCommand)
VEHICLE_COMMAND_ACK_TOPIC = versioned_px4_topic('/fmu/out/vehicle_command_ack', VehicleCommandAck)
VEHICLE_STATUS_TOPIC = versioned_px4_topic('/fmu/out/vehicle_status', VehicleStatus)
VEHICLE_LOCAL_POSITION_TOPIC = versioned_px4_topic('/fmu/out/vehicle_local_position', VehicleLocalPosition)
VEHICLE_LAND_DETECTED_TOPIC = versioned_px4_topic('/fmu/out/vehicle_land_detected', VehicleLandDetected)
VEHICLE_ODOMETRY_TOPIC = versioned_px4_topic('/fmu/out/vehicle_odometry', VehicleOdometry)
ESTIMATOR_STATUS_FLAGS_TOPIC = versioned_px4_topic('/fmu/out/estimator_status_flags', EstimatorStatusFlags)
FAILSAFE_FLAGS_TOPIC = versioned_px4_topic('/fmu/out/failsafe_flags', FailsafeFlags)
BATTERY_STATUS_TOPIC = versioned_px4_topic('/fmu/out/battery_status', BatteryStatus)
TIMESYNC_STATUS_TOPIC = versioned_px4_topic('/fmu/out/timesync_status', TimesyncStatus)
