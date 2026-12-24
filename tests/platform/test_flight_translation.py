"""What the flight node makes of PX4's messages, its clock and its poses. Known values, worked out by hand."""

import math
import sys
from types import SimpleNamespace

import numpy as np
import pytest
import rclpy
from flight_interfaces_next.msg import VehicleState
from px4_msgs.msg import (
    BatteryStatus,
    FailsafeFlags,
    VehicleCommandAck,
    VehicleLocalPosition,
    VehicleOdometry,
    VehicleStatus,
)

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
    assert (item.sideways_delta, item.height_delta) == ((5.0, 4.0), 6.0)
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

    msg = translate.vehicle_state(FlightCore().vehicle_state(), 5.0, 0.0)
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
    sent = {t.child_frame_id: t for t in translate.transforms(pose, 'm', (7.0, 8.0, 9.0), math.pi / 2)}
    assert list(sent) == ['base_link', 'body_level', 'mission', 'takeoff']
    assert {t.header.stamp.nanosec for t in sent.values()} == {500_000_000}
    t = sent['mission'].transform
    assert (t.translation.x, t.translation.y, t.translation.z, t.rotation.w) == (7.0, 8.0, 9.0, 1.0)
    assert sent['takeoff'].transform.rotation.z == pytest.approx(HALF)


def test_what_goes_to_px4():
    goto = translate.to_px4(ft.GotoSetpoint((1.0, 2.0, 3.0), None, 2.0, None, None))
    assert (list(goto.position), goto.timestamp) == ([2.0, 1.0, -3.0], 0)
    assert not goto.flag_control_heading and goto.flag_set_max_horizontal_speed
    assert not (goto.flag_set_max_vertical_speed or goto.flag_set_max_heading_rate)
    restart = translate.to_px4(ft.RestartSetpoint((1.0, 2.0, 3.0), (0.1, 0.2, 0.3), 0.0))
    assert list(restart.position) == [2.0, 1.0, -3.0]
    assert list(restart.velocity) == pytest.approx([0.2, 0.1, -0.3])
    assert restart.yaw == pytest.approx(math.pi / 2)  # east
    assert all(map(math.isnan, (*restart.acceleration, *restart.jerk, restart.yawspeed)))
    with pytest.raises(TypeError):
        translate.to_px4(ft.Tick())


def test_topics_carry_the_message_versions():
    assert topics.VEHICLE_STATUS_TOPIC == '/fmu/out/vehicle_status_v4'
    assert topics.VEHICLE_LOCAL_POSITION_TOPIC == '/fmu/out/vehicle_local_position_v1'
    assert topics.BATTERY_STATUS_TOPIC == '/fmu/out/battery_status_v1'
    assert topics.VEHICLE_COMMAND_ACK_TOPIC == '/fmu/out/vehicle_command_ack_v1'
    assert topics.VEHICLE_ODOMETRY_TOPIC == '/fmu/out/vehicle_odometry'


# ---- time on a real drone ----
class Drone:
    """A computer and PX4, each with its own clock. PX4 sends its own one as it is."""

    def __init__(self, monkeypatch):
        self.steady, self.wall, self.px4 = 1000.0, 1.7e9, 50.0
        self.faster = 0.0  # PX4's clock runs faster by this part
        self.arm_reason = 0
        self.slew = self.slewed = 0.0  # what a program that sets the clock adds to it, s per s and s
        clocks = {1: lambda: self.steady + self.slewed, 4: lambda: self.steady}
        fake = SimpleNamespace(
            monotonic=clocks[1], clock_gettime=lambda which: clocks[which](), CLOCK_MONOTONIC=1, CLOCK_MONOTONIC_RAW=4
        )
        monkeypatch.setattr(flight_time, 'time', fake)
        self.time = flight_time.ComputerTime(lambda: self.wall)

    def wait(self, seconds):
        self.steady += seconds
        self.slewed += seconds * self.slew
        self.wall += seconds * (1 + self.slew)
        self.px4 += seconds * (1 + self.faster)

    def stamp(self, late=0.0):
        """What a message says that was measured so long ago."""
        return round((self.px4 - late) * 1e6)

    def status(self, late=0.0, stamp=None):
        """One VehicleStatus that arrives now, so much after it was sent."""
        stamp = self.stamp(late) if stamp is None else stamp
        self.time.see_status(SimpleNamespace(timestamp=stamp, latest_arming_reason=self.arm_reason))

    def fly(self, seconds, late=lambda n: 0.0):
        """Two statuses a second."""
        for n in range(round(seconds * 2)):
            self.status(late(n))
            self.wait(0.5)

    def age(self, late=0.0):
        """How old a message seems that was measured so long ago."""
        return self.time.now() - self.time.flight(self.stamp(late))

    def restart(self, silent=4.0):
        self.wait(silent)
        self.px4, self.arm_reason = 2.0, 0


@pytest.fixture
def drone(monkeypatch):
    return Drone(monkeypatch)


def test_flight_time_is_px4s_clock(drone):
    assert drone.time.flight(12345) is None  # nothing known yet
    before = drone.time.now()
    drone.wait(3.0)
    assert drone.time.now() - before == pytest.approx(3.0, abs=1e-3)
    drone.status()
    assert drone.time.now() - before == pytest.approx(3.0, abs=1e-3)  # and it goes on
    assert drone.age() == pytest.approx(0.0, abs=1e-5)
    now = drone.time.now()
    assert drone.time.to_ros(now - 1.0) == pytest.approx(drone.wall - 1.0, abs=1e-5)
    assert drone.time.from_ros(drone.wall - 1.0) == pytest.approx(now - 1.0, abs=1e-5)


def test_px4s_stamps_never_change_their_distance(drone):
    """Whatever the delays are, and whichever of the two clocks is faster. Only a new start of PX4 changes the constant."""
    drone.faster = -1e-4
    first, now = None, 0.0
    for n in range(4000):
        drone.status(late=(0.4, 0.05, 0.0, 0.3, 0.02)[n % 5 if n > 50 else 0])
        first = first or drone.time.flight(50_000_000)
        assert drone.time.flight(50_000_000) == first and drone.time.flight(50_000_100) - first == pytest.approx(1e-4)
        assert drone.time.now() >= now  # and "now" never runs backwards
        now = drone.time.now()
        drone.wait(0.5)


@pytest.mark.parametrize('step', [3600.0, -3600.0, 1.0, -1.0])
def test_a_step_of_the_wall_clock_changes_nothing(drone, step):
    drone.fly(10)
    drone.wall += step
    for _ in range(60):
        assert drone.age() == pytest.approx(0.0, abs=1e-3)
        drone.fly(0.5)
    assert drone.time.boots == 0
    assert drone.time.to_ros(drone.time.now()) == pytest.approx(drone.wall, abs=1e-5)


@pytest.mark.parametrize('faster', [1e-4, -1e-4])
def test_two_clocks_that_run_apart_for_an_hour(drone, faster):
    """With delays of up to 30 ms, and only one message in ten without any."""
    drone.faster = faster
    for _ in range(360):
        drone.fly(10, late=lambda n: 0.003 * (n % 11))
        assert -0.001 < drone.age() < 0.002
    assert drone.time.boots == 0


@pytest.mark.parametrize('slew', [0.083, -0.083, 5e-4])
def test_a_wall_clock_that_is_corrected_slowly_changes_nothing(drone, slew):
    """chrony lets the clock run up to 8 % faster or slower. Linux does the same to its monotonic clock."""
    drone.fly(60)
    drone.slew = slew
    drone.fly(600)
    drone.slew = 0.0
    for _ in range(20):
        drone.status()
        assert drone.age() == pytest.approx(0.0, abs=1e-3)
        drone.wait(0.5)
    assert drone.time.to_ros(drone.time.now()) == pytest.approx(drone.wall, abs=1e-6)


def test_a_late_message_shifts_nothing_and_is_no_restart(drone):
    drone.fly(10)
    drone.arm_reason = 4  # it arms now
    for _ in range(20):
        drone.fly(5, late=lambda n: 0.45 if n % 3 == 1 else 0.0)
        assert drone.age() == pytest.approx(0.0, abs=0.003)
    assert drone.time.boots == 0


def test_a_burst_after_a_silence(drone):
    drone.fly(10)
    drone.wait(3.0)
    for behind in (3.0, 2.5, 2.0, 1.5, 1.0, 0.5, 0.0):
        drone.status(late=behind)
        assert drone.age(behind) == pytest.approx(behind, abs=0.002)
    assert drone.time.boots == 0


def test_a_delay_that_grows_is_seen_as_age(drone):
    """A serial link that is full. The age that the core sees is the real one."""
    drone.fly(10)
    for n in range(100):
        delay = 0.05 * min(n, 60)  # up to 3 s, and then it stays there
        drone.status(late=delay)
        assert drone.age(delay) == pytest.approx(delay, abs=0.02)
        drone.wait(0.5)
    assert drone.time.boots == 0


def test_what_nobody_can_see(drone):
    """These are the limits that the documentation names. If they get better, change it."""
    drone.fly(10, late=lambda n: 0.2)  # a delay that is there from the first message on
    assert drone.age(0.2) == pytest.approx(0.0, abs=1e-3)
    drone.status()
    assert drone.age() == pytest.approx(0.0, abs=1e-5)  # one message without it is enough
    # A delay that grows as slowly as the allowance: 0.12 s in a flight of 20 minutes. Both crystals at the opposite
    # ends of what is usual, the computer's slow and PX4's fast, hide as much again.
    for faster, hidden in ((0.0, 0.12), (1e-4, 0.24)):
        drone.faster, start = faster, drone.px4
        for _ in range(2400):
            drone.wait(0.5)
            delay = (drone.px4 - start) * hidden / 1200
            drone.status(late=delay)
        assert delay == pytest.approx(hidden, abs=0.001) and drone.age(delay) < 0.001
        drone.status()


def test_a_computer_whose_clock_is_much_too_fast_sees_old_data(drone):
    """The safe side: twice the allowance too fast, and 0.12 s are added in 20 minutes."""
    drone.faster = -2e-4
    drone.fly(1200)
    assert drone.age() == pytest.approx(0.12, abs=0.001)


@pytest.mark.parametrize('ran', [3.0, 3600.0], ids=['after 3 s', 'after an hour'])
@pytest.mark.parametrize('armed', [False, True])
def test_a_restart_of_px4_is_seen(drone, ran, armed):
    drone.px4 = 2.0
    drone.arm_reason = 4 if armed else 0
    drone.fly(ran)
    last = drone.time.flight(drone.stamp())
    drone.restart()
    drone.status()  # the first one is enough
    assert drone.time.boots == 1
    assert drone.age() == pytest.approx(0.0, abs=1e-5)
    assert drone.time.flight(drone.stamp()) == pytest.approx(last + 4.0, abs=0.001)  # flight time went on
    drone.fly(20.0)
    assert drone.time.boots == 1


def test_a_restart_that_was_not_heard_for_long_is_seen_by_the_arming_reason(drone):
    drone.arm_reason = 4
    drone.fly(10.0)
    drone.restart()
    drone.wait(300.0)  # the new PX4 has now run for longer than the old one
    drone.status()
    assert drone.time.boots == 1 and drone.age() == pytest.approx(0.0, abs=1e-5)


def test_a_restart_that_nobody_can_see_looks_old(drone):
    """It had never armed, and is heard only after it has run for longer than the old one."""
    drone.fly(10.0)
    drone.restart()
    drone.wait(300.0)
    drone.fly(60.0)
    assert drone.time.boots == 0 and drone.age() > 10.0


@pytest.mark.parametrize('clock', ['computer', 'simulator'])
def test_stamps_of_a_wall_clock_name_the_setting(drone, clock):
    if clock == 'simulator':
        drone.time = flight_time.SimulatorTime(lambda: drone.steady)
    drone.status(stamp=1_700_000_000_000_000)
    assert 'UXRCE_DDS_SYNCT' in drone.time.unreadable and drone.time.flight(1_700_000_000_000_000) is None
    drone.restart()  # with the right setting
    drone.fly(1.0)
    assert not drone.time.unreadable and drone.time.flight(drone.stamp()) is not None


def test_every_message_shows_what_px4s_clock_says(drone):
    """The status comes twice a second. The first one can be late, and it can be slower than the others for good."""
    drone.status(late=0.3)
    for _ in range(50):
        assert drone.time.heard(drone.stamp()) is not None and drone.age() == pytest.approx(0.0, abs=1e-4)
        drone.wait(0.02)
    for _ in range(100):
        drone.status(late=0.15)
        drone.time.heard(drone.stamp())
        drone.wait(0.5)
        assert drone.age(0.6) == pytest.approx(0.6, abs=1e-4)


# ---- when PX4 starts again ----
@pytest.mark.parametrize('clock', ['computer', 'simulator'])
def test_a_late_message_of_the_old_px4_is_not_heard(drone, clock):
    if clock == 'simulator':
        drone.time = flight_time.SimulatorTime(lambda: drone.px4)
    drone.fly(100.0)
    old = drone.stamp()
    if clock == 'simulator':
        drone.wait(4.0)  # its clock goes on, and only the reason is gone
        drone.arm_reason = 4
        drone.status()
        drone.arm_reason = 0
        drone.wait(0.1)
    else:
        drone.restart()
    drone.status()
    assert drone.time.boots == 1
    now = drone.time.now()
    assert drone.time.heard(old) is None and drone.time.now() == now
    drone.wait(0.02)
    assert drone.time.heard(drone.stamp()) == pytest.approx(now + 0.02, abs=1e-4)


@pytest.mark.parametrize('clock', [flight_time.SimulatorTime, flight_time.ComputerTime])
def test_what_shows_a_restart(clock):
    clock = clock(lambda: 0.0)

    def see(stamp, reason):
        clock.see_status(SimpleNamespace(timestamp=round(stamp * 1e6), latest_arming_reason=reason))
        return clock.boots

    assert [see(10.0, 0), see(20.0, 4), see(20.0, 4), see(30.5, 1)] == [0, 0, 0, 0]
    assert see(31.0, 0) == 1  # a new PX4 has forgotten why the old one armed
    assert see(32.0, 0) == 1
    assert see(3.0, 0) == 2  # its clock runs backwards. PX4's link cannot swap two of its messages
    assert see(3.5, 4) == 2
    assert see(1.0, 0) == 3  # both signs in one message are one start
    assert see(1.5, 0) == 3


# ---- answers to our commands ----
def answer(**changes):
    values = {'timestamp': 1, 'command': 400, 'result': 0, 'target_system': 1, 'target_component': ft.Sender.ARM}
    return translate.ack(VehicleCommandAck(**(values | changes)), 5.0)


def test_only_answers_to_our_own_commands_count():
    assert answer() == ft.Ack(5.0, ft.Sender.ARM, 0)
    assert answer(target_component=193, result=1) == ft.Ack(5.0, ft.Sender.DISARM, 1)
    assert answer(target_component=191, command=176) == ft.Ack(5.0, ft.Sender.OFFBOARD, 0)
    assert answer(target_component=194, command=21) == ft.Ack(5.0, ft.Sender.LAND, 0)
    assert answer(target_system=255) is None  # a ground station that happens to use the same component
    assert answer(target_component=190) is None
    assert answer(command=176) is None  # not what this sender asks for
    assert answer(target_component=194) is None


def test_stamps_are_translated_to_ros_messages():
    assert (translate.time_msg(1.25).sec, translate.time_msg(1.25).nanosec) == (1, 250_000_000)
    assert translate.seconds(rclpy.time.Time(nanoseconds=1_250_000_000).to_msg()) == 1.25
