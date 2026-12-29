"""Fixed telemetry for ROS message tests. No commands are interpreted."""

import math
import time

from flight_client import BEST_EFFORT, FlightClient
from flight_interfaces.action import Takeoff
from px4_msgs.msg import EstimatorStatusFlags, VehicleLandDetected, VehicleLocalPosition, VehicleOdometry, VehicleStatus
from rclpy.time import Time
from rosgraph_msgs.msg import Clock

from px4_flight_adapter import topics

STEP = 0.01


def position(us, **fields):
    return VehicleLocalPosition(
        timestamp_sample=us, xy_valid=True, z_valid=True, v_xy_valid=True, v_z_valid=True, **fields
    )


class Messages(FlightClient):
    def __init__(self):
        super().__init__(176)
        self.time, self.speed, self.due = 100.0, 3.0, time.monotonic()
        self.beat, self.stamps_from = 0, 0.0
        self.silent, self.invalid = set(), None
        self.valid = self.clock_runs = True
        self.height, self.nav, self.arm_reason = 0.0, 14, 4
        self.pubs = {
            kind: self.node.create_publisher(kind, topic, BEST_EFFORT)
            for kind, topic in (
                (VehicleStatus, topics.VEHICLE_STATUS_TOPIC),
                (VehicleLandDetected, topics.VEHICLE_LAND_DETECTED_TOPIC),
                (VehicleLocalPosition, topics.VEHICLE_LOCAL_POSITION_TOPIC),
                (VehicleOdometry, topics.VEHICLE_ODOMETRY_TOPIC),
                (EstimatorStatusFlags, topics.ESTIMATOR_STATUS_FLAGS_TOPIC),
            )
        }
        self.pubs[Clock] = self.node.create_publisher(Clock, '/clock', 10)

    def ready(self):
        self.due = time.monotonic()

    def send(self, msg):
        if type(msg) not in self.silent:
            self.pubs[type(msg)].publish(msg)

    def stamp(self):
        return round((self.time + self.stamps_from) * 1e6)

    def position(self):
        msg = position(self.stamp(), y=3.0, z=-self.height)
        msg.xy_valid = self.valid
        if self.invalid:
            setattr(msg, self.invalid, math.nan)
        return msg

    def odometry(self):
        return VehicleOdometry(
            timestamp_sample=self.stamp(),
            pose_frame=1,
            velocity_frame=1,
            position=[0.0, 3.0, -self.height],
            q=[1.0, 0.0, 0.0, 0.0],
        )

    def step(self):
        self.time += STEP
        self.beat += 1
        if self.clock_runs:
            if self.simulated:
                self.send(Clock(clock=Time(seconds=self.time).to_msg()))
            if self.beat % 2 == 0:
                us = self.stamp()
                self.send(
                    VehicleStatus(
                        timestamp=us,
                        arming_state=2 if self.height else 1,
                        nav_state=self.nav,
                        nav_state_user_intention=self.nav,
                        pre_flight_checks_pass=True,
                        latest_arming_reason=self.arm_reason,
                        latest_disarming_reason=6,
                        armed_time=1,
                        nav_state_timestamp=1,
                    )
                )
                self.send(VehicleLandDetected(timestamp=us, landed=not self.height))
                self.send(EstimatorStatusFlags(timestamp=us, cs_yaw_align=True))
                self.send(self.position())
                self.send(self.odometry())
        self.due = max(self.due + STEP / self.speed, time.monotonic() + (0.001 if self.simulated else -0.05))
        while (left := self.due - time.monotonic()) > 0:
            self.executor.spin_once(timeout_sec=left)

    def take_off(self, height=3.0):
        """Set up a stationary airborne sample for goal and queue tests."""
        goal = self.goal(Takeoff, height=height)
        self.run(10, until=self.phase('TAKING_OFF'))
        self.height = height
        goal.ends('OK')
