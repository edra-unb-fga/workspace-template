"""Observe the same PX4 across tests. Change only the messages named by a test."""

import math
import os

from flight_client import BEST_EFFORT, FlightClient
from flight_interfaces.srv import LandNow
from px4_msgs.msg import (
    FailsafeFlags,
    GotoSetpoint,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleLandDetected,
    VehicleLocalPosition,
    VehicleStatus,
)
from rosgraph_msgs.msg import Clock

from flight_trial import LAND, LOITER, select
from px4_flight_adapter import topics


class Simulator(FlightClient):
    def __init__(self):
        assert os.environ.get('EDRA_FLIGHT_TEST') == '1', 'Use tools/demo test --flight on a fresh simulator'
        super().__init__(int(os.getenv('ROS_DOMAIN_ID', '0')))
        self.armed = self.landed = self.origin = None
        self.modes = []
        self.data = {}
        self.command = self.node.create_publisher(VehicleCommand, topics.VEHICLE_COMMAND_TOPIC, 10)
        self.node.create_subscription(Clock, '/clock', self.clock, BEST_EFFORT)
        self.node.create_subscription(VehicleStatus, topics.VEHICLE_STATUS_TOPIC, self.status, BEST_EFFORT)
        self.node.create_subscription(VehicleLandDetected, topics.VEHICLE_LAND_DETECTED_TOPIC, self.ground, BEST_EFFORT)
        self.node.create_subscription(
            VehicleLocalPosition, topics.VEHICLE_LOCAL_POSITION_TOPIC, self.position, BEST_EFFORT
        )

    def step(self):
        self.executor.spin_once(timeout_sec=0.05)

    def clock(self, msg):
        self.time = msg.clock.sec + msg.clock.nanosec / 1e9

    def now(self):
        return self.time

    def ground(self, msg):
        self.landed = msg.landed

    def status(self, msg):
        self.armed = msg.arming_state == msg.ARMING_STATE_ARMED
        self.nav, self.failsafe = msg.nav_state, msg.failsafe
        self.disarm_reason = msg.latest_disarming_reason
        if self.armed:
            self.modes.append((self.nav, self.failsafe))

    def position(self, msg):
        here = (msg.y, msg.x, -msg.z)
        # Let the estimate settle on the ground until the mission takes its origin.
        if msg.xy_valid and msg.z_valid and not self.modes and (not self.state or self.phase('IDLE')()):
            self.origin = here
        if self.origin:
            self.place = [a - b for a, b in zip(here, self.origin, strict=True)]
            self.heading = math.pi / 2 - msg.heading
            self.velocity = (msg.vy, msg.vx, -msg.vz)

    def ready(self):
        self.run(60, until=lambda: self.time > 0)
        self.run(60, until=lambda: self.origin and self.landed and self.armed is False)

    def pilot_takes(self):
        select(self, LOITER)
        self.run(5, until=lambda: self.nav == VehicleStatus.NAVIGATION_STATE_AUTO_LOITER)

    def land(self):
        select(self, LAND)
        self.run(60, until=lambda: self.landed and not self.armed)

    def close(self):
        try:
            if self.armed:
                if self.nav == VehicleStatus.NAVIGATION_STATE_AUTO_LOITER:
                    self.land()
                else:
                    if self.flight_node and self.services[LandNow].service_is_ready():
                        self.call(LandNow, reason='end of test')
                    self.run(60, until=lambda: self.landed and not self.armed)
        finally:
            super().close()

    def relay(self, kind, topic, change, *, outgoing=False):
        self.remaps.append(topic)
        source, target = topic, '/test' + topic
        if outgoing:
            source, target = target, source
        publisher = self.node.create_publisher(kind, target, 10)

        def forward(msg):
            if change(msg) is not False:
                publisher.publish(msg)

        self.node.create_subscription(kind, source, forward, BEST_EFFORT)
        return publisher

    def filter_battery(self):
        self.low = False

        def change(msg):
            if self.low:
                msg.battery_warning = 1

        self.relay(FailsafeFlags, topics.FAILSAFE_FLAGS_TOPIC, change)

    def filter_position(self):
        """Shift the map the node sees. Return its targets to PX4's unchanged map."""
        self.jump = self.jump_at = None
        self.drop_until, self.delayed = 0.0, None
        shifted = False

        def incoming(msg):
            if self.time < self.drop_until:
                self.delayed = self.delayed or msg
                return False
            if self.jump:
                self.jump_at = self.jump_at or msg.timestamp_sample / 1e6
                east, north = self.jump
                msg.x += north
                msg.y += east
                msg.xy_reset_counter = (msg.xy_reset_counter + 1) % 256
                msg.delta_xy = [north, east]
            if self.delayed:
                positions.publish(msg)
                positions.publish(self.delayed)
                self.delayed = None
                return False
            return True

        def outgoing(msg):
            nonlocal shifted
            if isinstance(msg, TrajectorySetpoint) and self.jump_at:
                shifted = True
            if shifted:
                msg.position[0] -= self.jump[1]
                msg.position[1] -= self.jump[0]

        positions = self.relay(VehicleLocalPosition, topics.VEHICLE_LOCAL_POSITION_TOPIC, incoming)
        self.relay(GotoSetpoint, topics.GOTO_SETPOINT_TOPIC, outgoing, outgoing=True)
        self.relay(TrajectorySetpoint, topics.TRAJECTORY_SETPOINT_TOPIC, outgoing, outgoing=True)
