"""What the flight node makes of PX4's messages, its clock and its poses. Known values, worked out by hand."""

import math
import sys
from types import SimpleNamespace

import numpy as np
import pytest
import rclpy
from flight_interfaces_next.msg import VehicleState
from px4_msgs.msg import BatteryStatus, FailsafeFlags, VehicleLocalPosition, VehicleOdometry, VehicleStatus

import edra_pytest

sys.path.insert(0, str(edra_pytest.repo_root() / 'src/px4_flight_adapter'))
from px4_flight_adapter import flight_messages as translate, flight_time, flight_types as ft, topics
from px4_flight_adapter.frames import attitude, swap, swap_heading, yaw

NAN = math.nan
HALF = math.sqrt(0.5)


# ---- frames ----
@pytest.mark.parametrize(
    'compass, east_heading', [(0, 90), (90, 0), (-90, 180), (180, -90), (45, 45), (135, -45), (10, 80)]
)
def test_headings(compass, east_heading):
    """PX4 counts clockwise from north, ROS anticlockwise from east."""
    there = math.degrees(swap_heading(math.radians(compass)))
    back = math.degrees(swap_heading(math.radians(east_heading)))
    assert math.remainder(there - east_heading, 360) == pytest.approx(0, abs=1e-9)
    assert math.remainder(back - compass, 360) == pytest.approx(0, abs=1e-9)


def test_places():
    assert swap((1.0, 2.0, 3.0)) == (2.0, 1.0, -3.0)  # 1 north, 2 east, 3 down
    assert all(map(math.isnan, swap((NAN, NAN, NAN))))


@pytest.mark.parametrize(
    'px4, ros',
    [
        ((1, 0, 0, 0), (0, 0, HALF, HALF)),  # level, looking north
        ((HALF, 0, 0, HALF), (0, 0, 0, 1)),  # level, looking east
        # Looking east with the nose 30 degrees up. In ROS that is a turn of -30 degrees about y.
        (
            (
                HALF * math.cos(math.radians(15)),
                -HALF * math.sin(math.radians(15)),
                HALF * math.sin(math.radians(15)),
                HALF * math.cos(math.radians(15)),
            ),
            (0, -math.sin(math.radians(15)), 0, math.cos(math.radians(15))),
        ),
        # Looking east with the right side 30 degrees down. In ROS that is a turn of 30 degrees about x.
        (
            (
                HALF * math.cos(math.radians(15)),
                HALF * math.sin(math.radians(15)),
                HALF * math.sin(math.radians(15)),
                HALF * math.cos(math.radians(15)),
            ),
            (math.sin(math.radians(15)), 0, 0, math.cos(math.radians(15))),
        ),
    ],
    ids=['north', 'east', 'nose up', 'right side down'],
)
def test_attitudes(px4, ros):
    q = attitude(px4)
    assert abs(sum(a * b for a, b in zip(q, ros, strict=True))) == pytest.approx(1.0, abs=1e-9), q


def test_yaw_does_not_mind_tilt():
    assert math.degrees(yaw(attitude((1, 0, 0, 0)))) == pytest.approx(90)


# ---- messages ----
def a_position(**changes):
    values = {'xy_valid': True, 'z_valid': True, 'v_xy_valid': True, 'v_z_valid': True, 'x': 1.0, 'y': 2.0, 'z': -3.0}
    values |= {
        'vx': 0.1,
        'vy': 0.2,
        'vz': -0.3,
        'heading': 0.0,
        'delta_xy': [4.0, 5.0],
        'delta_z': -6.0,
        'delta_heading': 0.5,
    }
    return VehicleLocalPosition(**(values | changes))


def test_position():
    item = translate.position(a_position(xy_reset_counter=1, z_reset_counter=2, heading_reset_counter=3), 9.0, True)
    assert item.position == (2.0, 1.0, 3.0) and item.velocity == pytest.approx((0.2, 0.1, 0.3))
    assert item.heading == pytest.approx(math.pi / 2)
    assert (item.sideways_delta, item.height_delta, item.heading_delta) == ((5.0, 4.0), 6.0, -0.5)
    assert (item.sideways_resets, item.height_resets, item.heading_resets) == (1, 2, 3)
    assert item.valid and item.heading_aligned and item.stamp == 9.0


@pytest.mark.parametrize('flag', ['xy_valid', 'z_valid', 'v_xy_valid', 'v_z_valid'])
def test_each_flag_makes_a_position_invalid(flag):
    assert not translate.position(a_position(**{flag: False}), 1.0, True).valid


def test_a_heading_that_is_not_known_stays_unknown():
    assert math.isnan(translate.position(a_position(heading=NAN), 1.0, True).heading)


def test_status_keeps_px4s_own_times_as_they_are():
    msg = VehicleStatus(arming_state=2, nav_state=14, armed_time=12_345_678, nav_state_timestamp=9_876_543)
    item = translate.status(msg, 1.0, 7)
    assert (item.armed, item.nav, item.armed_since, item.mode_since, item.boot) == (True, 14, 12_345_678, 9_876_543, 7)


@pytest.mark.parametrize(
    'warning, unhealthy, connected, level',
    [
        (0, False, True, 'OK'),
        (0, False, False, 'UNKNOWN'),
        (1, False, True, 'LOW'),
        (2, False, True, 'CRITICAL'),
        (3, False, True, 'CRITICAL'),
        (4, False, True, 'CRITICAL'),
        (0, True, True, 'CRITICAL'),
    ],
)
def test_battery(warning, unhealthy, connected, level):
    newest = BatteryStatus(connected=connected, remaining=0.5)
    item = translate.battery(FailsafeFlags(battery_warning=warning, battery_unhealthy=unhealthy), 1.0, newest)
    assert item.level == ft.BatteryLevel[level]
    assert item.remaining == 0.5 if connected else math.isnan(item.remaining)
    unknown = translate.battery(FailsafeFlags(), 1.0, BatteryStatus(connected=True, remaining=-1.0))
    assert math.isnan(unknown.remaining)


def test_state_says_nan_for_what_it_does_not_know():
    from px4_flight_adapter.flight_core import FlightCore

    msg = translate.vehicle_state(FlightCore().vehicle_state(), 5.0, lambda flight: flight)
    assert math.isnan(msg.battery_remaining) and (msg.last_jump.sec, msg.last_jump.nanosec) == (0, 0)
    assert (msg.phase, msg.position_valid) == (VehicleState.PHASE_HANDED_OVER, False)
    assert msg.header.stamp.sec == 5


def an_odometry(**changes):
    values = {'pose_frame': 1, 'velocity_frame': 1, 'position': [1.0, 2.0, -3.0], 'q': [HALF, 0.0, 0.0, HALF]}
    values |= {'velocity': [0.0, 5.0, 0.0], 'angular_velocity': [0.1, 0.2, 0.3], 'position_variance': [0.1, 0.2, 0.3]}
    values |= {'orientation_variance': [0.4, 0.5, 0.6], 'velocity_variance': [0.7, 0.8, 0.9]}
    return VehicleOdometry(**(values | changes))


def test_odometry():
    """Looking and flying east at 5 m/s."""
    msg = translate.odometry(an_odometry(), 2.5, True)
    p, v, w = msg.pose.pose.position, msg.twist.twist.linear, msg.twist.twist.angular
    assert (p.x, p.y, p.z) == (2.0, 1.0, 3.0)
    assert (v.x, v.y, v.z) == pytest.approx((5.0, 0.0, 0.0), abs=1e-6)  # forward, whatever the compass says
    assert (w.x, w.y, w.z) == pytest.approx((0.1, -0.2, -0.3))
    assert (msg.header.frame_id, msg.child_frame_id) == ('map', 'base_link')
    assert (msg.header.stamp.sec, msg.header.stamp.nanosec) == (2, 500_000_000)
    pose, twist = msg.pose.covariance.reshape(6, 6), msg.twist.covariance.reshape(6, 6)
    # PX4: position along north, east, down. Attitude along the drone. Forward is east here, and left is north.
    assert np.diag(pose) == pytest.approx([0.2, 0.1, 0.3, 0.4, 0.5, 0.6], abs=1e-6)
    assert np.diag(twist)[:3] == pytest.approx([0.8, 0.7, 0.9], abs=1e-6) and np.isnan(np.diag(twist)[3:]).all()


def test_covariances_of_a_banked_drone():
    """Looking east with the right side 30 degrees down. All numbers here are worked out by hand.

    Forward is east then. Left points north and up: (0, cos 30, sin 30) in map. Up points south and up.
    """
    half = math.radians(15)
    q = [HALF * math.cos(half), HALF * math.sin(half), HALF * math.sin(half), HALF * math.cos(half)]
    msg = translate.odometry(an_odometry(q=q), 1.0, True)
    pose, twist = msg.pose.covariance.reshape(6, 6), msg.twist.covariance.reshape(6, 6)
    # Attitude, from the drone's axes (0.4, 0.5, 0.6) to the map's:
    # north 0.75 * 0.5 + 0.25 * 0.6, up 0.25 * 0.5 + 0.75 * 0.6, both together 0.4330 * (0.5 - 0.6).
    want = [[0.4, 0, 0], [0, 0.525, -0.0433013], [0, -0.0433013, 0.575]]
    assert pose[3:, 3:] == pytest.approx(np.array(want), abs=1e-6)
    # Speed, from the map's axes (east 0.8, north 0.7, up 0.9) to the drone's:
    # left 0.75 * 0.7 + 0.25 * 0.9, up 0.25 * 0.7 + 0.75 * 0.9, both together 0.4330 * (0.9 - 0.7).
    want = [[0.8, 0, 0], [0, 0.75, 0.0866025], [0, 0.0866025, 0.85]]
    assert twist[:3, :3] == pytest.approx(np.array(want), abs=1e-6)
    assert np.diag(pose)[:3] == pytest.approx([0.2, 0.1, 0.3], abs=1e-6)  # the place stays along the map's axes


@pytest.mark.parametrize(
    'known, changes',
    [
        (False, {}),
        (True, {'q': [NAN] * 4}),
        (True, {'position': [NAN, 0.0, 0.0]}),
        (True, {'velocity': [0.0, NAN, 0.0]}),
        (True, {'pose_frame': VehicleOdometry.POSE_FRAME_FRD}),
        (True, {'velocity_frame': VehicleOdometry.VELOCITY_FRAME_BODY_FRD}),
    ],
)
def test_a_pose_that_is_not_known_is_nan_everywhere(known, changes):
    msg = translate.odometry(an_odometry(**changes), 1.0, known)
    p, q, v = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist.linear
    assert all(map(math.isnan, (p.x, p.y, p.z, q.x, q.y, q.z, q.w, v.x, v.y, v.z)))


def test_speed_is_the_drones_own():
    """Looking north, flying east at 5 m/s and climbing at 1: to the right, which is minus y in ROS."""
    msg = translate.odometry(an_odometry(q=[1.0, 0.0, 0.0, 0.0], velocity=[0.0, 5.0, -1.0]), 1.0, True)
    v = msg.twist.twist.linear
    assert (v.x, v.y, v.z) == pytest.approx((0.0, -5.0, 1.0), abs=1e-6)


def test_transforms():
    pose = translate.odometry(an_odometry(), 2.5, True)
    sent = {t.child_frame_id: t for t in translate.transforms(pose, ((7.0, 8.0, 9.0), math.pi / 2))}
    assert list(sent) == ['base_link', 'body_level', 'mission', 'takeoff']
    assert {t.header.stamp.nanosec for t in sent.values()} == {500_000_000}
    t = sent['mission'].transform
    assert (t.translation.x, t.translation.y, t.translation.z, t.rotation.w) == (7.0, 8.0, 9.0, 1.0)
    assert sent['takeoff'].transform.rotation.z == pytest.approx(HALF)


def test_what_goes_to_px4():
    goto = translate.to_px4(ft.GotoSetpoint((1.0, 2.0, 3.0), None, 2.0, None, None), 77)
    assert (list(goto.position), goto.timestamp) == ([2.0, 1.0, -3.0], 77)
    assert not goto.flag_control_heading and goto.flag_set_max_horizontal_speed
    assert not (goto.flag_set_max_vertical_speed or goto.flag_set_max_heading_rate)
    restart = translate.to_px4(ft.RestartSetpoint((1.0, 2.0, 3.0), (0.1, 0.2, 0.3), 0.0), 77)
    assert list(restart.position) == [2.0, 1.0, -3.0]
    assert list(restart.velocity) == pytest.approx([0.2, 0.1, -0.3])
    assert restart.yaw == pytest.approx(math.pi / 2)  # east
    assert all(map(math.isnan, (*restart.acceleration, *restart.jerk, restart.yawspeed)))
    with pytest.raises(TypeError):
        translate.to_px4(ft.Tick(), 77)


def test_topics_carry_the_message_versions():
    assert topics.VEHICLE_STATUS_TOPIC == '/fmu/out/vehicle_status_v4'
    assert topics.VEHICLE_LOCAL_POSITION_TOPIC == '/fmu/out/vehicle_local_position_v1'
    assert topics.BATTERY_STATUS_TOPIC == '/fmu/out/battery_status_v1'
    assert topics.VEHICLE_COMMAND_ACK_TOPIC == '/fmu/out/vehicle_command_ack_v1'
    assert topics.VEHICLE_ODOMETRY_TOPIC == '/fmu/out/vehicle_odometry'
    assert topics.TIMESYNC_STATUS_TOPIC == '/fmu/out/timesync_status'


# ---- time on a real drone ----
class Drone:
    """A computer and PX4, each with its own clock, and PX4's estimate of the offset between them."""

    def __init__(self, monkeypatch):
        self.steady, self.wall, self.booted = 1000.0, 1.7e9, 950.0
        self.estimate = None  # us, PX4's clock minus the wall clock as PX4 believes it
        monkeypatch.setattr(flight_time, 'time', SimpleNamespace(monotonic=lambda: self.steady))
        self.time = flight_time.ComputerTime(lambda: self.wall)

    @property
    def px4(self):
        return self.steady - self.booted

    def wait(self, seconds):
        self.steady += seconds
        self.wall += seconds

    def sync(self, late=0.0, settled=True):
        """One TimesyncStatus, which arrives this much later."""
        observed = round((self.px4 - self.wall) * 1e6)
        if self.estimate is None or settled:
            self.estimate = observed
        msg = SimpleNamespace(
            remote_timestamp=round(self.wall * 1e6), observed_offset=observed, estimated_offset=self.estimate
        )
        self.wait(late)
        self.time.see_timesync(msg)

    def stamp(self):
        """What a message says that is measured now."""
        return round(self.px4 * 1e6) - self.estimate


@pytest.fixture
def drone(monkeypatch):
    return Drone(monkeypatch)


def test_flight_time_is_the_steady_clock(drone):
    assert drone.time.flight(12345) is None and drone.time.px4(drone.steady) == 0  # nothing known yet
    drone.sync()
    assert drone.time.flight(drone.stamp()) == pytest.approx(drone.steady, abs=1e-5)
    assert drone.time.px4(drone.steady) == pytest.approx(drone.stamp(), abs=10)
    assert drone.time.to_ros(drone.steady - 1.0) == pytest.approx(drone.wall - 1.0, abs=1e-5)
    assert drone.time.from_ros(drone.wall - 1.0) == pytest.approx(drone.steady - 1.0, abs=1e-5)


@pytest.mark.parametrize('step', [3600.0, -3600.0, 0.5])
def test_a_step_of_the_wall_clock_changes_nothing(drone, step):
    for _ in range(50):
        drone.sync()
        drone.wait(0.1)
    drone.wall += step
    for n in range(300):
        drone.sync(settled=n > 110)  # PX4 needs about 11 s to believe it
        assert drone.time.flight(drone.stamp()) == pytest.approx(drone.steady, abs=1e-3)
        drone.wait(0.1)
    assert drone.time.boots == 0


def test_late_messages_are_no_restart_and_do_not_shift_the_time(drone):
    for n in range(600):
        drone.sync(late=1.5 if n % 7 == 3 else 0.02 if n % 2 else 0.0)
        assert drone.time.flight(drone.stamp()) == pytest.approx(drone.steady, abs=0.005)
        drone.wait(0.1)
    assert drone.time.boots == 0


def test_px4s_clock_may_run_a_little_faster_or_slower(drone):
    for drift in (1e-4, -1e-4):
        for _ in range(6000):  # 10 minutes
            drone.sync()
            drone.wait(0.1)
            drone.booted += 0.1 * drift
        assert drone.time.flight(drone.stamp()) == pytest.approx(drone.steady, abs=0.002)
    assert drone.time.boots == 0


def test_a_restart_of_px4_is_seen(drone):
    drone.sync()
    drone.wait(30.0)
    drone.booted = drone.steady - 3.0
    drone.sync()
    assert drone.time.boots == 1
    assert drone.time.flight(drone.stamp()) == pytest.approx(drone.steady, abs=1e-5)
    drone.wait(10.0)
    drone.sync()
    assert drone.time.boots == 1


# ---- time in simulation ----
def test_restarts_in_simulation():
    clock = flight_time.SimulatorTime(lambda: 0.0)

    def see(stamp, reason):
        clock.see_status(SimpleNamespace(timestamp=round(stamp * 1e6), latest_arming_reason=reason))
        return clock.boots

    assert [see(10.0, 0), see(20.0, 4), see(30.0, 4), see(29.5, 1)] == [0, 0, 0, 0]
    assert see(31.0, 0) == 1  # a new PX4 has forgotten why the old one armed
    assert see(32.0, 0) == 1
    assert see(3.0, 0) == 2  # the whole simulator started again


def test_stamps_are_translated_to_ros_messages():
    assert (translate.time_msg(1.25).sec, translate.time_msg(1.25).nanosec) == (1, 250_000_000)
    assert translate.seconds(rclpy.time.Time(nanoseconds=1_250_000_000).to_msg()) == 1.25
