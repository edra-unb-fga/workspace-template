"""Exercise execution admission and wall-clock safety with a real ROS node."""

import sys
import threading
import time

import pytest
import rclpy
from flight_interfaces.msg import FlightState
from flight_interfaces.srv import BeginExecution, FinishExecution
from px4_msgs.msg import VehicleCommandAck, VehicleLandDetected, VehicleLocalPosition, VehicleStatus
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter

import edra_pytest

sys.path.insert(0, str(edra_pytest.repo_root() / 'src/px4_flight_adapter'))
from px4_flight_adapter.adapter import ARM, ENTRY_COMPONENT, SET_MODE, VEHICLE_STATUS_TOPIC, FlightAdapter
from px4_flight_adapter.control_lease import LANDED_MAX_AGE_S


def test_vehicle_status_topic_matches_px4_msgs_version():
    assert VehicleStatus.MESSAGE_VERSION == 4
    assert VEHICLE_STATUS_TOPIC == '/fmu/out/vehicle_status_v4'


@pytest.fixture
def adapter():
    # Never publish fake telemetry or recovery commands into the running demo.
    rclpy.init(domain_id=171)
    node = FlightAdapter()
    try:
        yield node
    finally:
        node.destroy_node()
        rclpy.shutdown()


def ready_ground(node):
    status = VehicleStatus()
    status.arming_state = VehicleStatus.ARMING_STATE_DISARMED
    status.pre_flight_checks_pass = True
    position = VehicleLocalPosition()
    position.xy_valid = position.z_valid = True
    position.x, position.y, position.z = 3.0, 4.0, -1.0
    landed = VehicleLandDetected()
    landed.landed = True
    status.timestamp = landed.timestamp = node.stamp_us()
    node.on_status(status)
    node.on_position(position)
    node.on_landed(landed)


def test_admission_requires_preflight_and_exclusive_ownership(adapter):
    ready_ground(adapter)
    adapter.status.pre_flight_checks_pass = False
    request = BeginExecution.Request(execution_id='test-owner')
    assert not adapter.begin_execution(request, BeginExecution.Response()).accepted
    adapter.status.pre_flight_checks_pass = True
    assert adapter.begin_execution(request, BeginExecution.Response()).accepted
    assert not adapter.begin_execution(BeginExecution.Request(execution_id='other'), BeginExecution.Response()).accepted
    wrong = FinishExecution.Request(execution_id='other')
    assert not adapter.finish_execution(wrong, FinishExecution.Response()).accepted
    assert adapter.execution.execution_id == 'test-owner'
    assert adapter.finish_execution(FinishExecution.Request(execution_id='test-owner'), FinishExecution.Response()).safe
    assert adapter.execution is None


def test_stale_landing_cannot_release_execution(adapter):
    ready_ground(adapter)
    adapter.begin_execution(BeginExecution.Request(execution_id='test-owner'), BeginExecution.Response())
    adapter.landed_at = time.monotonic() - (LANDED_MAX_AGE_S + 1.0)
    result = adapter.finish_execution(FinishExecution.Request(execution_id='test-owner'), FinishExecution.Response())
    assert result.accepted and not result.safe
    assert adapter.recovery is not None
    assert adapter.execution is not None


def test_paused_simulation_keeps_safety_and_state_timers_alive(adapter):
    adapter.set_parameters([Parameter('use_sim_time', value=True)])
    observer = rclpy.create_node('paused_clock_observer')
    received = []
    observer.create_subscription(FlightState, '/flight/state', received.append, 10)
    executor = SingleThreadedExecutor()
    executor.add_node(adapter)
    executor.add_node(observer)
    try:
        deadline = time.monotonic() + 3
        while len(received) < 2 and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.1)
        assert len(received) >= 2
        assert all(msg.header.stamp.sec == 0 and msg.header.stamp.nanosec == 0 for msg in received)
        assert not any(msg.ready for msg in received)
    finally:
        executor.shutdown()
        observer.destroy_node()


def test_timeout_and_unconfirmed_recovery_reject_new_flight(adapter):
    from unittest.mock import Mock

    from flight_interfaces.action import GoTo
    from rclpy.action import GoalResponse

    ready_ground(adapter)
    request = BeginExecution.Request(execution_id='timeout-owner')
    assert adapter.begin_execution(request, BeginExecution.Response()).accepted
    adapter.status.arming_state = VehicleStatus.ARMING_STATE_ARMED
    adapter.landed.landed = False
    adapter.publish_setpoint = Mock()
    adapter.active = {'kind': 'goto', 'start': time.monotonic() - 2, 'timeout': 1.0, 'done': None}
    adapter.control_tick()
    assert adapter.recovery is not None
    adapter.publish_setpoint.assert_not_called()
    # Expire the bounded recovery without presenting a fake landed confirmation.
    adapter.recovery['start'] -= adapter.recovery_timeout + 1
    adapter.control_tick()
    assert adapter.fault
    assert adapter.active['done'][0] is False
    assert 'recovery unconfirmed' in adapter.active['done'][1]
    goal = GoTo.Goal(execution_id='timeout-owner')
    assert adapter.goal_callback(goal) == GoalResponse.REJECT
    assert not adapter.begin_execution(BeginExecution.Request(execution_id='next'), BeginExecution.Response()).accepted
    adapter.control_tick()
    adapter.publish_setpoint.assert_not_called()
    # Flight completion alone cannot clear the reservation: require fresh telemetry
    # and the execution completion boundary after the old action has returned.
    adapter.active = None
    ready_ground(adapter)
    assert adapter.finish_execution(
        FinishExecution.Request(execution_id='timeout-owner'), FinishExecution.Response()
    ).safe
    assert adapter.begin_execution(BeginExecution.Request(execution_id='next'), BeginExecution.Response()).accepted


def test_estimator_reset_requests_recovery_and_stops_setpoints(adapter):
    from unittest.mock import Mock

    ready_ground(adapter)
    assert adapter.begin_execution(
        BeginExecution.Request(execution_id='reset-owner'), BeginExecution.Response()
    ).accepted
    adapter.status.arming_state = VehicleStatus.ARMING_STATE_ARMED
    adapter.landed.landed = False
    adapter.position.xy_reset_counter += 1
    adapter.publish_setpoint = Mock()
    adapter.control_tick()
    assert adapter.recovery is not None
    assert 'reset' in adapter.detail
    adapter.publish_setpoint.assert_not_called()


def test_land_success_is_immediately_confirmable_with_fresh_telemetry(adapter):
    ready_ground(adapter)
    identifier = 'landing-confirmation'
    assert adapter.begin_execution(BeginExecution.Request(execution_id=identifier), BeginExecution.Response()).accepted
    operation = {'kind': 'land', 'start': time.monotonic(), 'timeout': 90.0, 'done': None}
    adapter.active = operation
    adapter.landed_at = time.monotonic() - (LANDED_MAX_AGE_S + 1.0)
    adapter.control_tick()
    assert operation['done'] is None, 'stale landed flags must not complete Land'
    adapter.on_landed(VehicleLandDetected(timestamp=adapter.stamp_us(), landed=True))
    adapter.control_tick()
    assert operation['done'] == (True, 'landed and disarmed')
    # Once the action returns, the executor's immediate completion check must
    # observe the same fresh safety confirmation.
    adapter.active = None
    assert adapter.finish_execution(FinishExecution.Request(execution_id=identifier), FinishExecution.Response()).safe


def test_reserved_goal_blocks_premature_finish_and_drains_cleanly(adapter):
    import asyncio
    from unittest.mock import Mock

    from flight_interfaces.action import GoTo
    from rclpy.action import GoalResponse

    ready_ground(adapter)
    identifier = 'reserved-owner'
    assert adapter.begin_execution(BeginExecution.Request(execution_id=identifier), BeginExecution.Response()).accepted
    goal = Mock()
    goal.request = GoTo.Goal(execution_id=identifier)
    assert adapter.goal_callback(GoTo.Goal(execution_id=identifier)) == GoalResponse.ACCEPT

    reply = adapter.finish_execution(FinishExecution.Request(execution_id=identifier), FinishExecution.Response())
    assert reply.accepted and not reply.safe
    assert reply.status == FinishExecution.Response.STATUS_RECOVERING
    assert adapter.execution is not None

    # When the queued coroutine enters execute(), finish_requested forces an immediate abort and releases ownership.
    result = asyncio.run(adapter.execute(goal, 'goto', GoTo))
    assert not result.success
    goal.abort.assert_called_once()
    assert adapter.execution is None
    assert adapter.last_released_execution_id == identifier


def test_invalidated_execution_rejects_new_goals_even_after_recovery(adapter):
    from unittest.mock import Mock

    from flight_interfaces.action import GoTo
    from rclpy.action import GoalResponse

    ready_ground(adapter)
    identifier = 'invalidated-owner'
    assert adapter.begin_execution(BeginExecution.Request(execution_id=identifier), BeginExecution.Response()).accepted
    adapter.status.arming_state = VehicleStatus.ARMING_STATE_ARMED
    adapter.landed.landed = False
    adapter.active = {'kind': 'goto', 'start': time.monotonic(), 'timeout': 10.0, 'done': None}
    adapter.position.xy_reset_counter += 1
    adapter.send_land = Mock()
    adapter.control_tick()
    assert adapter.execution_invalid and adapter.recovery is not None

    ready_ground(adapter)
    adapter.control_tick()
    assert adapter.recovery is None
    assert adapter.execution is not None
    assert adapter.goal_callback(GoTo.Goal(execution_id=identifier)) == GoalResponse.REJECT

    adapter.active = None
    reply = adapter.finish_execution(FinishExecution.Request(execution_id=identifier), FinishExecution.Response())
    assert reply.safe and reply.status == FinishExecution.Response.STATUS_RELEASED
    assert adapter.last_released_execution_id == identifier


def test_publish_state_reports_safe_and_last_released_execution(adapter):
    observed = []
    adapter.state_pub.publish = observed.append
    ready_ground(adapter)
    assert adapter.begin_execution(BeginExecution.Request(execution_id='run-1'), BeginExecution.Response()).accepted
    adapter.publish_state()
    assert observed[-1].safe is True
    assert observed[-1].ready is False
    assert observed[-1].last_released_execution_id == ''

    reply = adapter.finish_execution(FinishExecution.Request(execution_id='run-1'), FinishExecution.Response())
    assert reply.status == FinishExecution.Response.STATUS_RELEASED
    adapter.landed_at = time.monotonic() - (LANDED_MAX_AGE_S + 1.0)
    adapter.publish_state()
    assert observed[-1].safe is False
    assert observed[-1].ready is False
    assert observed[-1].last_released_execution_id == 'run-1'


def test_fault_latches_status_unconfirmed_without_resetting_recovery(adapter):
    ready_ground(adapter)
    identifier = 'fault-owner'
    assert adapter.begin_execution(BeginExecution.Request(execution_id=identifier), BeginExecution.Response()).accepted
    adapter.status.arming_state = VehicleStatus.ARMING_STATE_ARMED
    adapter.landed.landed = False
    adapter.fault = True
    reply = adapter.finish_execution(FinishExecution.Request(execution_id=identifier), FinishExecution.Response())
    assert reply.accepted and not reply.safe
    assert reply.status == FinishExecution.Response.STATUS_UNCONFIRMED
    assert adapter.recovery is None
    mismatch = adapter.finish_execution(FinishExecution.Request(execution_id='wrong'), FinishExecution.Response())
    assert not mismatch.accepted and mismatch.status == FinishExecution.Response.STATUS_REJECTED


def test_finish_during_takeoff_prestream_stops_arming_and_setpoints(adapter):
    from unittest.mock import Mock

    ready_ground(adapter)
    identifier = 'prestream-owner'
    assert adapter.begin_execution(BeginExecution.Request(execution_id=identifier), BeginExecution.Response()).accepted
    adapter.active = {
        'kind': 'takeoff',
        'target': (0.0, 0.0, -2.0),
        'start': time.monotonic(),
        'px4_start_us': 0,
        'ground_z': 0.0,
        'timeout': 90.0,
        'hold': None,
        'done': None,
        'tolerance': 0.35,
        'hold_s': 1.0,
    }
    adapter.publish_setpoint = Mock()
    adapter.command = Mock()
    adapter.send_land = Mock()

    reply = adapter.finish_execution(FinishExecution.Request(execution_id=identifier), FinishExecution.Response())
    assert reply.accepted and not reply.safe
    assert reply.status == FinishExecution.Response.STATUS_RECOVERING
    assert adapter.recovery is not None
    adapter.send_land.assert_called_once()

    adapter.control_tick()
    adapter.publish_setpoint.assert_not_called()
    # Only AUTO/LOITER idle restore may be sent; never arm (400) or Offboard (176, mode=6).
    for call in adapter.command.call_args_list:
        assert call.args[0] != 400
    assert adapter.active['done'] == (False, 'mission ended before safe landing; landed and disarmed')

    adapter.active = None
    adapter._complete_pending_finish_locked()
    assert adapter.execution is None
    assert adapter.last_released_execution_id == identifier


def test_recovery_defers_release_while_goal_reserved(adapter):
    import asyncio
    from unittest.mock import Mock

    from flight_interfaces.action import GoTo

    ready_ground(adapter)
    identifier = 'reserved-recovery-owner'
    assert adapter.begin_execution(BeginExecution.Request(execution_id=identifier), BeginExecution.Response()).accepted
    adapter.send_land = Mock()
    adapter.start_recovery('cancelled')
    assert adapter.recovery is not None
    adapter.reserved = True
    ready_ground(adapter)

    adapter.control_tick()
    assert adapter.recovery is None
    assert adapter.execution is not None

    goal = Mock()
    goal.request = GoTo.Goal(execution_id=identifier)
    adapter.finish_requested = True
    result = asyncio.run(adapter.execute(goal, 'goto', GoTo))
    assert not result.success
    assert adapter.execution is None
    assert adapter.last_released_execution_id == identifier


def arm_from_ground(adapter):
    from unittest.mock import Mock

    ready_ground(adapter)
    identifier = 'post-cmd-safe-owner'
    assert adapter.begin_execution(BeginExecution.Request(execution_id=identifier), BeginExecution.Response()).accepted
    adapter.active = {
        'kind': 'takeoff',
        'start': time.monotonic(),
        'timeout': 90.0,
        'done': None,
        'goal': Mock(is_cancel_requested=False),
        'target': (3.0, 4.0, -3.0),
        'px4_start_us': adapter.status.timestamp - 1_200_000,
        'ground_z': -1.0,
        'hold': None,
        'hold_s': 1.0,
        'tolerance': 0.1,
    }
    adapter.publish_heartbeat = Mock()
    adapter.publish_setpoint = Mock()
    adapter.command = Mock()
    adapter.control_tick()
    assert adapter.entry.sent_at > 0.0
    adapter.command.assert_called_once_with(ARM, 1, source_component=ENTRY_COMPONENT)
    adapter.publish_setpoint.assert_not_called()
    assert not adapter.safe()


def ack(
    adapter, command=ARM, result=VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED, component=ENTRY_COMPONENT, stamp=None
):
    adapter.on_ack(
        VehicleCommandAck(
            timestamp=adapter.stamp_us() if stamp is None else stamp,
            command=command,
            target_system=1,
            target_component=component,
            result=result,
        )
    )


def status_sample(adapter, *, armed=False, nav=VehicleStatus.NAVIGATION_STATE_AUTO_LOITER, stamp=None):
    adapter.on_status(
        VehicleStatus(
            timestamp=adapter.stamp_us() if stamp is None else stamp,
            nav_state=nav,
            arming_state=VehicleStatus.ARMING_STATE_ARMED if armed else VehicleStatus.ARMING_STATE_DISARMED,
            pre_flight_checks_pass=True,
        )
    )


def test_arm_rejection_requires_both_post_ack_sources_but_no_armed_transition(adapter):
    arm_from_ground(adapter)
    denied = VehicleCommandAck.VEHICLE_CMD_RESULT_DENIED
    ack(adapter, result=denied, component=1)
    ack(adapter, result=denied, stamp=adapter.entry.ack_boundary_us - 1)
    ack(adapter, result=denied, command=SET_MODE)
    ack(adapter, result=VehicleCommandAck.VEHICLE_CMD_RESULT_IN_PROGRESS)
    ack(adapter, result=VehicleCommandAck.VEHICLE_CMD_RESULT_FAILED)
    assert adapter.entry.pending == ARM
    ready_ground(adapter)
    assert not adapter.safe()
    ack(adapter, result=denied)
    assert adapter.recovery is not None and not adapter.safe()
    status_sample(adapter)
    assert not adapter.safe()
    adapter.on_landed(VehicleLandDetected(timestamp=adapter.stamp_us(), landed=True))
    assert adapter.safe()


@pytest.mark.parametrize('accepted', [True, False])
def test_unread_pre_arm_samples_after_dispatch_and_rapid_cancel_are_not_safe(adapter, accepted):
    arm_from_ground(adapter)
    adapter.cancel_callback(adapter.active['goal'])
    # Both callbacks begin *after* cancellation. Sources predate dispatch.
    pre_arm = adapter.entry.boundary_us - 1
    assert pre_arm > adapter.status.timestamp
    status_sample(adapter, stamp=pre_arm)
    adapter.on_landed(VehicleLandDetected(timestamp=pre_arm, landed=True))
    assert min(adapter.status_at, adapter.landed_at) > adapter.entry.sent_at
    adapter.control_tick()
    assert not adapter.safe() and adapter.recovery
    # Even genuinely newer disarmed samples may predate command processing.
    ready_ground(adapter)
    if accepted:
        ack(adapter)
        ready_ground(adapter)
    adapter.control_tick()
    assert not adapter.safe() and adapter.recovery
    adapter.recovery['start'] -= adapter.recovery_timeout + 1
    adapter.control_tick()
    assert adapter.fault and 'unconfirmed' in adapter.active['done'][1]


def test_serialized_mode_requires_matching_ack_or_observed_offboard(adapter):
    arm_from_ground(adapter)
    ack(adapter)
    adapter.control_tick()
    assert adapter.command.call_count == 1
    status_sample(adapter, armed=True)
    adapter.control_tick()
    adapter.command.assert_called_with(SET_MODE, 1, 6, source_component=ENTRY_COMPONENT)
    adapter.control_tick()
    assert adapter.command.call_count == 2
    adapter.publish_setpoint.assert_not_called()
    adapter.cancel_callback(adapter.active['goal'])
    ready_ground(adapter)
    ack(adapter, command=SET_MODE, component=1)
    assert not adapter.safe()
    ack(adapter, command=SET_MODE)
    assert not adapter.safe()
    ready_ground(adapter)
    assert adapter.safe()


def test_arm_and_mode_ack_loss_can_be_resolved_by_positive_status_and_rearm(adapter):
    from unittest.mock import Mock

    arm_from_ground(adapter)
    for segment in range(2):
        status_sample(adapter, armed=True)
        adapter.control_tick()
        assert adapter.entry.pending == SET_MODE
        adapter.publish_setpoint.assert_not_called()
        status_sample(adapter, armed=True, nav=VehicleStatus.NAVIGATION_STATE_OFFBOARD)
        adapter.control_tick()
        adapter.publish_setpoint.assert_called_once()
        assert adapter.entry.processed()
        adapter.active = {'kind': 'land', 'start': time.monotonic(), 'timeout': 90.0, 'done': None}
        ready_ground(adapter)
        adapter.control_tick()
        assert adapter.active['done'][0] and adapter.safe()
        if segment == 0:
            adapter.publish_setpoint.reset_mock()
            adapter.active = {
                'kind': 'takeoff',
                'start': time.monotonic(),
                'timeout': 90.0,
                'done': None,
                'goal': Mock(is_cancel_requested=False),
                'target': (3.0, 4.0, -3.0),
                'ground_z': -1.0,
                'px4_start_us': adapter.status.timestamp - 1_200_000,
                'hold': None,
                'hold_s': 1.0,
                'tolerance': 0.1,
            }
            adapter.control_tick()
            assert adapter.entry.pending == ARM and not adapter.safe()


def test_replayed_regressing_zero_and_future_source_do_not_refresh_receipt(adapter):
    ready_ground(adapter)
    before = (adapter.status_at, adapter.landed_at)
    for stamp in (
        0,
        adapter.status.timestamp,
        adapter.status.timestamp - 1,
        adapter.stamp_us() + 1_000_000,
        adapter.stamp_us() - 4_000_000,
    ):
        status_sample(adapter, stamp=stamp)
        adapter.on_landed(VehicleLandDetected(timestamp=stamp, landed=True))
        assert before == (adapter.status_at, adapter.landed_at)
    adapter.status.arming_state = 0
    assert not adapter.safe()


def test_blocked_pre_command_telemetry_callbacks_do_not_satisfy_safe(adapter):
    from unittest.mock import Mock

    ready_ground(adapter)
    identifier = 'blocked-pre-cmd-owner'
    assert adapter.begin_execution(BeginExecution.Request(execution_id=identifier), BeginExecution.Response()).accepted
    adapter.active = {
        'kind': 'takeoff',
        'target': (0.0, 0.0, -2.0),
        'start': time.monotonic(),
        'px4_start_us': 1_000_000,
        'ground_z': 0.0,
        'timeout': 90.0,
        'hold': None,
        'done': None,
        'tolerance': 0.35,
        'hold_s': 1.0,
    }
    adapter.active['px4_start_us'] = adapter.status.timestamp - 1_500_000
    adapter.publish_setpoint = Mock()

    cmd_calls = 0
    threads = []

    def fake_command(*_args, **_kwargs):
        nonlocal cmd_calls
        cmd_calls += 1
        if cmd_calls == 1:
            ev_status = threading.Event()
            ev_landed = threading.Event()
            pre_status = VehicleStatus()
            pre_status.arming_state = VehicleStatus.ARMING_STATE_DISARMED
            pre_status.pre_flight_checks_pass = True
            pre_landed = VehicleLandDetected()
            pre_landed.landed = True
            pre_status.timestamp = pre_landed.timestamp = adapter.stamp_us()

            def call_status():
                ev_status.set()
                adapter.on_status(pre_status)

            def call_landed():
                ev_landed.set()
                adapter.on_landed(pre_landed)

            t1 = threading.Thread(target=call_status)
            t2 = threading.Thread(target=call_landed)
            threads.extend((t1, t2))
            t1.start()
            t2.start()
            assert ev_status.wait(timeout=2.0)
            assert ev_landed.wait(timeout=2.0)
            # Ensure both callbacks sample arrival timestamps before entry.sent_at is recorded.
            time.sleep(0.05)

    adapter.command = fake_command
    adapter.control_tick()
    for thread in threads:
        thread.join(timeout=5.0)
        assert not thread.is_alive()

    assert cmd_calls == 1
    assert adapter.entry.sent_at > 0.0
    assert adapter.status_at < adapter.entry.sent_at
    assert adapter.landed_at < adapter.entry.sent_at
    assert not adapter.safe()

    # An older blocked callback must not overwrite newer telemetry already recorded under lock.
    older_status = VehicleStatus()
    older_status.timestamp = adapter.stamp_us()
    older_status.arming_state = VehicleStatus.ARMING_STATE_ARMED
    newer_status = VehicleStatus()
    newer_status.timestamp = adapter.stamp_us()
    newer_status.arming_state = VehicleStatus.ARMING_STATE_DISARMED
    newer_status.pre_flight_checks_pass = True
    older_entered = threading.Event()

    def call_older_status():
        older_entered.set()
        adapter.on_status(older_status)

    t_older = threading.Thread(target=call_older_status)
    with adapter.lock:
        t_older.start()
        assert older_entered.wait(timeout=2.0)
        time.sleep(0.05)
        adapter.status, adapter.status_at = newer_status, time.monotonic()
    t_older.join(timeout=5.0)
    assert not t_older.is_alive()
    assert adapter.status is newer_status

    time.sleep(0.01)
    post_status = VehicleStatus()
    post_status.arming_state = VehicleStatus.ARMING_STATE_DISARMED
    post_status.pre_flight_checks_pass = True
    post_landed = VehicleLandDetected()
    post_landed.landed = True
    ack(adapter, result=VehicleCommandAck.VEHICLE_CMD_RESULT_DENIED)
    post_status.timestamp = post_landed.timestamp = adapter.stamp_us()
    adapter.on_status(post_status)
    adapter.on_landed(post_landed)
    assert adapter.safe()


def test_takeoff_prestream_starts_at_first_published_heartbeat(adapter, monkeypatch):
    from unittest.mock import Mock

    from flight_interfaces.action import Takeoff

    now = 5_000_000
    monkeypatch.setattr(adapter, 'stamp_us', lambda: now)
    ready_ground(adapter)
    identifier = 'prestream-heartbeat-owner'
    assert adapter.begin_execution(BeginExecution.Request(execution_id=identifier), BeginExecution.Response()).accepted

    goal = Mock()
    goal.request = Takeoff.Goal(execution_id=identifier, altitude_m=2.0, timeout_s=90.0)
    goal.is_cancel_requested = False

    executor = SingleThreadedExecutor()
    executor.add_node(adapter)
    task = executor.create_task(adapter.execute, goal, 'takeoff', Takeoff)
    try:
        for _ in range(20):
            if adapter.active is not None and adapter.waiters:
                break
            executor.spin_once(timeout_sec=0.01)
        assert adapter.active is not None
        assert adapter.active['px4_start_us'] == 0

        adapter.publish_setpoint = Mock()
        adapter.command = Mock()
        adapter.publish_heartbeat = Mock()
        # The first heartbeat cannot retroactively count earlier status.
        now = 5_500_000
        adapter.control_tick()
        adapter.publish_heartbeat.assert_called_once()
        adapter.publish_setpoint.assert_not_called()
        assert adapter.active['stream_started_at'] > 0.0
        assert adapter.active['px4_start_us'] == 0
        assert adapter.command.call_count == 0

        # A queued pre-heartbeat status arrives late with a newer receipt time.
        status_sample(adapter, stamp=5_400_000)
        adapter.control_tick()
        assert adapter.active['px4_start_us'] == 0

        # A status arriving after stream start latches px4_start_us, without arming before +1.2 s.
        time.sleep(0.01)
        s1 = VehicleStatus()
        now = s1.timestamp = 6_000_000
        s1.arming_state = VehicleStatus.ARMING_STATE_DISARMED
        s1.pre_flight_checks_pass = True
        adapter.on_status(s1)
        adapter.control_tick()
        assert adapter.active['px4_start_us'] == 6_000_000
        assert adapter.command.call_count == 0

        s2 = VehicleStatus()
        now = s2.timestamp = 7_199_999
        s2.arming_state = VehicleStatus.ARMING_STATE_DISARMED
        s2.pre_flight_checks_pass = True
        adapter.on_status(s2)
        adapter.control_tick()
        assert adapter.command.call_count == 0

        s3 = VehicleStatus()
        now = s3.timestamp = 7_200_000
        s3.arming_state = VehicleStatus.ARMING_STATE_DISARMED
        s3.pre_flight_checks_pass = True
        adapter.on_landed(VehicleLandDetected(timestamp=now, landed=True))
        adapter.on_status(s3)
        adapter.control_tick()
        assert adapter.command.call_count == 1
        adapter.publish_setpoint.assert_not_called()
        assert adapter.publish_heartbeat.call_count == 5
        assert adapter.active['arm_commanded'] is True

        adapter.active['done'] = (False, 'test cleanup')
        adapter.wake_actions()
        executor.spin_until_future_complete(task, timeout_sec=1.0)
        assert task.done()
    finally:
        executor.shutdown()


def test_takeoff_does_not_reclaim_offboard_after_px4_recovery(adapter):
    from unittest.mock import Mock

    # Case A: Offboard was established, then PX4 enters AUTO_LAND within 30 s.
    ready_ground(adapter)
    assert adapter.begin_execution(
        BeginExecution.Request(execution_id='offboard-lost'), BeginExecution.Response()
    ).accepted
    adapter.active = {
        'kind': 'takeoff',
        'goal': Mock(is_cancel_requested=False),
        'target': (0.0, 0.0, -2.0),
        'start': time.monotonic(),
        'px4_start_us': 1_000_000,
        'stream_started_at': time.monotonic() - 2.0,
        'offboard_acquired': False,
        'arm_commanded': True,
        'cancelled': False,
        'ground_z': 0.0,
        'timeout': 90.0,
        'hold': None,
        'done': None,
        'tolerance': 0.35,
        'hold_s': 1.0,
    }
    adapter.active['px4_start_us'] = adapter.status.timestamp - 1_500_000
    adapter.status.nav_state = VehicleStatus.NAVIGATION_STATE_OFFBOARD
    adapter.status.arming_state = VehicleStatus.ARMING_STATE_ARMED
    adapter.landed.landed = False
    adapter.publish_setpoint = Mock()
    adapter.command = Mock()
    adapter.send_land = Mock()

    adapter.control_tick()
    assert adapter.active['offboard_acquired'] is True
    assert adapter.recovery is None
    assert adapter.command.call_count == 0

    adapter.publish_setpoint.reset_mock()
    adapter.status.nav_state = VehicleStatus.NAVIGATION_STATE_AUTO_LAND
    adapter.control_tick()
    assert adapter.recovery is not None
    adapter.send_land.assert_called_once()
    adapter.publish_setpoint.assert_not_called()
    adapter.command.assert_not_called()

    # Case B: ARM/OFFBOARD sent before Offboard was observed, then PX4 enters AUTO_LAND.
    adapter.fault = False
    adapter.recovery = None
    adapter.active = None
    adapter.execution = None
    ready_ground(adapter)
    assert adapter.begin_execution(
        BeginExecution.Request(execution_id='failsafe-before-offboard'), BeginExecution.Response()
    ).accepted
    adapter.active = {
        'kind': 'takeoff',
        'goal': Mock(is_cancel_requested=False),
        'target': (0.0, 0.0, -2.0),
        'start': time.monotonic(),
        'px4_start_us': 1_000_000,
        'stream_started_at': time.monotonic() - 2.0,
        'offboard_acquired': False,
        'arm_commanded': False,
        'cancelled': False,
        'ground_z': 0.0,
        'timeout': 90.0,
        'hold': None,
        'done': None,
        'tolerance': 0.35,
        'hold_s': 1.0,
    }
    adapter.active['px4_start_us'] = adapter.status.timestamp - 1_500_000
    adapter.status.nav_state = VehicleStatus.NAVIGATION_STATE_AUTO_LOITER
    adapter.command = Mock()
    adapter.send_land = Mock()
    adapter.control_tick()
    assert adapter.active['arm_commanded'] is True
    assert adapter.command.call_count == 1

    adapter.command.reset_mock()
    adapter.publish_setpoint.reset_mock()
    adapter.status.nav_state = VehicleStatus.NAVIGATION_STATE_AUTO_LAND
    adapter.control_tick()
    assert adapter.recovery is not None
    adapter.send_land.assert_called_once()
    adapter.publish_setpoint.assert_not_called()
    adapter.command.assert_not_called()


def test_takeoff_ignores_residual_disarmed_offboard_before_arming(adapter):
    from unittest.mock import Mock

    # Segment 2 after Land can see brief disarmed OFFBOARD before PX4 applies AUTO_LOITER.
    ready_ground(adapter)
    assert adapter.begin_execution(
        BeginExecution.Request(execution_id='multiflight-seg2'), BeginExecution.Response()
    ).accepted
    adapter.active = {
        'kind': 'takeoff',
        'goal': Mock(is_cancel_requested=False),
        'target': (0.0, 0.0, -2.0),
        'start': time.monotonic(),
        'px4_start_us': 0,
        'stream_started_at': 0.0,
        'offboard_acquired': False,
        'arm_commanded': False,
        'cancelled': False,
        'ground_z': 0.0,
        'timeout': 90.0,
        'hold': None,
        'done': None,
        'tolerance': 0.35,
        'hold_s': 1.0,
    }
    adapter.publish_heartbeat = Mock()
    adapter.status.nav_state = VehicleStatus.NAVIGATION_STATE_OFFBOARD
    adapter.status.arming_state = VehicleStatus.ARMING_STATE_DISARMED
    adapter.publish_setpoint = Mock()
    adapter.command = Mock()

    adapter.control_tick()
    assert adapter.active['offboard_acquired'] is False
    assert adapter.recovery is None
    adapter.publish_heartbeat.assert_called_once()
    adapter.publish_setpoint.assert_not_called()
    assert adapter.command.call_count == 0

    adapter.status.nav_state = VehicleStatus.NAVIGATION_STATE_AUTO_LOITER
    adapter.control_tick()
    assert adapter.active['offboard_acquired'] is False
    assert adapter.recovery is None


def test_accepted_cancel_overrides_pending_success_and_recovers(adapter):
    from unittest.mock import Mock

    from flight_interfaces.action import GoTo

    ready_ground(adapter)
    identifier = 'cancel-over-done-owner'
    assert adapter.begin_execution(BeginExecution.Request(execution_id=identifier), BeginExecution.Response()).accepted
    adapter.status.arming_state = VehicleStatus.ARMING_STATE_ARMED
    adapter.status.nav_state = VehicleStatus.NAVIGATION_STATE_OFFBOARD
    adapter.landed.landed = False
    adapter.send_land = Mock()
    adapter.publish_setpoint = Mock()
    adapter.command = Mock()

    goal = Mock()
    goal.request = GoTo.Goal(execution_id=identifier, tolerance_m=0.35, hold_s=0.1, timeout_s=90.0)
    goal.request.position_enu_m.x = 0.0
    goal.request.position_enu_m.y = 0.0
    goal.request.position_enu_m.z = 2.0
    goal.is_cancel_requested = False

    executor = SingleThreadedExecutor()
    executor.add_node(adapter)
    task = executor.create_task(adapter.execute, goal, 'goto', GoTo)
    try:
        for _ in range(20):
            if adapter.active is not None and adapter.waiters:
                break
            executor.spin_once(timeout_sec=0.01)
        assert adapter.active is not None

        # Simulate target hold completing right before cancel_callback runs while
        # rclpy has not yet flipped goal.is_cancel_requested to True.
        adapter.active['done'] = (True, 'target held')
        adapter.hover_target = (0.0, 0.0, -2.0)
        adapter.cancel_callback(goal)

        assert adapter.hover_target is None
        assert adapter.active['done'] is None
        assert adapter.recovery is not None
        adapter.send_land.assert_called_once()
        for _ in range(5):
            executor.spin_once(timeout_sec=0.01)
        assert not task.done()

        # Deliver fresh safe confirmation before goal.is_cancel_requested flips True:
        # execute() must wait until rclpy transitions the goal into CANCELING.
        ready_ground(adapter)
        adapter.control_tick()
        adapter.wake_actions()
        for _ in range(5):
            executor.spin_once(timeout_sec=0.01)
        assert not task.done()
        goal.canceled.assert_not_called()
        goal.succeed.assert_not_called()
        goal.abort.assert_not_called()

        goal.is_cancel_requested = True
        adapter.wake_actions()
        executor.spin_until_future_complete(task, timeout_sec=1.0)
        assert task.done()
        result = task.result()
        assert not result.success
        assert adapter.hover_target is None
        goal.canceled.assert_called_once()
        goal.succeed.assert_not_called()
    finally:
        executor.shutdown()


def test_takeoff_latches_transient_recovery_nav_state_between_ticks(adapter):
    from unittest.mock import Mock

    ready_ground(adapter)
    assert adapter.begin_execution(
        BeginExecution.Request(execution_id='transient-recovery'), BeginExecution.Response()
    ).accepted
    adapter.active = {
        'kind': 'takeoff',
        'goal': Mock(is_cancel_requested=False),
        'target': (0.0, 0.0, -2.0),
        'start': time.monotonic(),
        'px4_start_us': 1_000_000,
        'stream_started_at': time.monotonic() - 2.0,
        'offboard_acquired': False,
        'arm_commanded': True,
        'recovery_nav_seen': False,
        'cancelled': False,
        'ground_z': 0.0,
        'timeout': 90.0,
        'hold': None,
        'done': None,
        'tolerance': 0.35,
        'hold_s': 1.0,
    }
    adapter.publish_setpoint = Mock()
    adapter.command = Mock()
    adapter.send_land = Mock()

    adapter.send_land.side_effect = lambda: setattr(adapter, 'land_sent_at', time.monotonic())
    # Two status updates between ticks: AUTO_LAND followed by AUTO_LOITER.
    time.sleep(0.01)
    s_land = VehicleStatus()
    s_land.timestamp = adapter.stamp_us()
    s_land.arming_state = VehicleStatus.ARMING_STATE_ARMED
    s_land.nav_state = VehicleStatus.NAVIGATION_STATE_AUTO_LAND
    s_land.pre_flight_checks_pass = True
    adapter.on_status(s_land)

    time.sleep(0.01)
    s_loiter = VehicleStatus()
    s_loiter.timestamp = adapter.stamp_us()
    s_loiter.arming_state = VehicleStatus.ARMING_STATE_ARMED
    s_loiter.nav_state = VehicleStatus.NAVIGATION_STATE_AUTO_LOITER
    s_loiter.pre_flight_checks_pass = True
    adapter.on_status(s_loiter)

    assert adapter.active['recovery_nav_seen'] is True
    adapter.control_tick()
    assert adapter.recovery is not None
    adapter.send_land.assert_called_once()
    adapter.publish_setpoint.assert_not_called()
    adapter.command.assert_not_called()


def test_takeoff_recovery_latch_overrides_pending_success(adapter):
    from unittest.mock import Mock

    from flight_interfaces.action import Takeoff

    ready_ground(adapter)
    identifier = 'recovery-over-takeoff-done'
    assert adapter.begin_execution(BeginExecution.Request(execution_id=identifier), BeginExecution.Response()).accepted
    adapter.send_land = Mock()
    adapter.publish_setpoint = Mock()
    adapter.command = Mock()

    # Subcase A: Pre-tick recovery latch overrides pending takeoff success and hover handoff.
    goal = Mock()
    goal.request = Takeoff.Goal(execution_id=identifier, altitude_m=2.0, timeout_s=90.0)
    goal.is_cancel_requested = False

    executor = SingleThreadedExecutor()
    executor.add_node(adapter)
    task = executor.create_task(adapter.execute, goal, 'takeoff', Takeoff)
    try:
        for _ in range(20):
            if adapter.active is not None and adapter.waiters:
                break
            executor.spin_once(timeout_sec=0.01)
        assert adapter.active is not None

        adapter.status.arming_state = VehicleStatus.ARMING_STATE_ARMED
        adapter.status.nav_state = VehicleStatus.NAVIGATION_STATE_OFFBOARD
        adapter.landed.landed = False
        adapter.active['arm_commanded'] = True
        adapter.active['done'] = (True, 'target held')
        adapter.active['recovery_nav_seen'] = True
        adapter.hover_target = (0.0, 0.0, -2.0)

        adapter.control_tick()
        adapter.wake_actions()
        for _ in range(5):
            executor.spin_once(timeout_sec=0.01)
        assert not task.done()
        assert adapter.hover_target is None
        assert adapter.recovery is not None
        adapter.send_land.assert_called_once()
        goal.succeed.assert_not_called()

        ready_ground(adapter)
        adapter.control_tick()
        adapter.wake_actions()
        executor.spin_until_future_complete(task, timeout_sec=1.0)
        assert task.done()
        result = task.result()
        assert not result.success
        assert adapter.hover_target is None
        goal.abort.assert_called_once()
        goal.succeed.assert_not_called()
    finally:
        executor.shutdown()

    # Subcase B: on_status arriving with AUTO_LAND clears pending success immediately.
    adapter.fault = False
    adapter.recovery = None
    adapter.active = None
    adapter.execution = None
    ready_ground(adapter)
    assert adapter.begin_execution(
        BeginExecution.Request(execution_id='on-status-over-done'), BeginExecution.Response()
    ).accepted
    adapter.send_land = Mock()
    adapter.hover_target = (0.0, 0.0, -2.0)
    adapter.active = {
        'kind': 'takeoff',
        'goal': Mock(is_cancel_requested=False),
        'target': (0.0, 0.0, -2.0),
        'start': time.monotonic(),
        'px4_start_us': 1_000_000,
        'stream_started_at': time.monotonic() - 2.0,
        'offboard_acquired': False,
        'arm_commanded': True,
        'recovery_nav_seen': False,
        'cancelled': False,
        'ground_z': 0.0,
        'timeout': 90.0,
        'hold': None,
        'done': (True, 'target held'),
        'tolerance': 0.35,
        'hold_s': 1.0,
    }
    time.sleep(0.01)
    s_land = VehicleStatus()
    s_land.timestamp = adapter.stamp_us()
    s_land.arming_state = VehicleStatus.ARMING_STATE_ARMED
    s_land.nav_state = VehicleStatus.NAVIGATION_STATE_AUTO_LAND
    s_land.pre_flight_checks_pass = True
    adapter.on_status(s_land)

    assert adapter.active['recovery_nav_seen'] is True
    assert adapter.active['done'] is None
    assert adapter.hover_target is None
    assert adapter.recovery is not None
    adapter.send_land.assert_called_once()


@pytest.mark.parametrize('bad_val', [float('nan'), float('inf'), float('-inf')])
def test_nonfinite_position_telemetry_does_not_crash_and_triggers_recovery(adapter, bad_val):
    from unittest.mock import Mock

    ready_ground(adapter)
    assert adapter.begin_execution(BeginExecution.Request(execution_id='nan-owner'), BeginExecution.Response()).accepted
    adapter.send_land = Mock()
    adapter.active = {
        'kind': 'goto',
        'goal': Mock(is_cancel_requested=False),
        'target': (0.0, 0.0, -2.0),
        'start': time.monotonic(),
        'px4_start_us': 1_000_000,
        'stream_started_at': time.monotonic() - 2.0,
        'offboard_acquired': True,
        'arm_commanded': True,
        'cancelled': False,
        'ground_z': 0.0,
        'timeout': 90.0,
        'hold': None,
        'done': None,
        'tolerance': 0.35,
        'hold_s': 1.0,
    }
    adapter.position.x = bad_val
    adapter.publish_state()
    assert not adapter.ready()
    assert not adapter.safe()

    adapter.control_tick()
    assert adapter.recovery is not None
    adapter.send_land.assert_called_once()


def test_slow_sim_landed_cadence_stays_safe_until_expired(adapter):
    ready_ground(adapter)
    adapter.landed_at = time.monotonic() - 4.0
    assert adapter.safe()
    begin_reply = adapter.begin_execution(
        BeginExecution.Request(execution_id='slow-rtf-owner'),
        BeginExecution.Response(),
    )
    assert begin_reply.accepted

    adapter.landed_at = time.monotonic() - (LANDED_MAX_AGE_S + 1.0)
    assert not adapter.safe()
    finish_reply = adapter.finish_execution(
        FinishExecution.Request(execution_id='slow-rtf-owner'),
        FinishExecution.Response(),
    )
    assert finish_reply.accepted and not finish_reply.safe
    assert adapter.recovery is not None


def test_all_px4_endpoints_use_message_versions(adapter):
    from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand

    from px4_flight_adapter.adapter import versioned_px4_topic as reexport
    from px4_flight_adapter.topics import versioned_px4_topic

    assert reexport is versioned_px4_topic

    def topic(base, cls):
        version = getattr(cls, 'MESSAGE_VERSION', 0)
        return base + (f'_v{version}' if version else '')

    assert {p.topic_name for p in adapter.publishers if p.topic_name.startswith('/fmu/')} == {
        topic('/fmu/in/offboard_control_mode', OffboardControlMode),
        topic('/fmu/in/trajectory_setpoint', TrajectorySetpoint),
        topic('/fmu/in/vehicle_command', VehicleCommand),
    }
    assert {s.topic_name for s in adapter.subscriptions if s.topic_name.startswith('/fmu/')} == {
        topic('/fmu/out/vehicle_status', VehicleStatus),
        topic('/fmu/out/vehicle_command_ack', VehicleCommandAck),
        topic('/fmu/out/vehicle_local_position', VehicleLocalPosition),
        topic('/fmu/out/vehicle_land_detected', VehicleLandDetected),
    }
    assert versioned_px4_topic('/fmu/in/example', VehicleStatus) == '/fmu/in/example_v4'
    assert versioned_px4_topic('/fmu/in/example', object) == '/fmu/in/example'


def start_hold(adapter):
    from unittest.mock import Mock

    ready_ground(adapter)
    assert adapter.begin_execution(BeginExecution.Request(execution_id='hold'), BeginExecution.Response()).accepted
    adapter.status.arming_state = VehicleStatus.ARMING_STATE_ARMED
    adapter.status.nav_state = VehicleStatus.NAVIGATION_STATE_OFFBOARD
    adapter.landed.landed = False
    adapter.publish_setpoint = Mock()
    adapter.command = Mock()
    adapter.active = {
        'kind': 'goto',
        'start': time.monotonic(),
        'timeout': 90.0,
        'done': None,
        'goal': Mock(is_cancel_requested=False),
        'target': (3.0, 4.0, -1.0),
        'hold': None,
        'hold_s': 1.0,
        'tolerance': 0.1,
    }
    adapter.control_tick()
    assert adapter.active['hold'] is not None


def test_system_time_steps_do_not_invalidate_or_complete_monotonic_hold(adapter, monkeypatch):
    wall, steady = 100.0, 1_000_000_000
    monkeypatch.setattr(adapter.get_clock(), 'now', lambda: rclpy.time.Time(seconds=wall))
    monkeypatch.setattr(time, 'monotonic_ns', lambda: steady)
    start_hold(adapter)
    for wall in (5.0, 86400.0):
        steady += 250_000_000
        adapter.control_tick()
        assert adapter.stamp_us() == int(wall * 1e6)
        assert adapter.active['done'] is None
        assert not adapter.execution_invalid
        adapter.command.assert_not_called()
    steady += 500_000_000
    adapter.control_tick()
    assert adapter.active['done'] == (True, 'target held')


@pytest.mark.parametrize('event', ['advance', 'rewind', 'change_source', 'estimator_reset', 'reset_before_result'])
def test_simulated_hold_requires_sim_clock_and_recovers_on_reset(adapter, monkeypatch, event):
    adapter.set_parameters([Parameter('use_sim_time', value=True)])
    clock = adapter.get_clock()
    clock.set_ros_time_override(rclpy.time.Time(seconds=10))
    start_hold(adapter)
    monkeypatch.setattr(time, 'monotonic_ns', lambda: 50_000_000_000)
    adapter.control_tick()
    assert adapter.active['done'] is None
    adapter.publish_setpoint.reset_mock()
    if event == 'advance':
        clock.set_ros_time_override(rclpy.time.Time(seconds=11))
        adapter.control_tick()
        assert adapter.active['done'] == (True, 'target held')
        return
    if event == 'reset_before_result':
        adapter.active['done'] = (True, 'target held')
        adapter.position.xy_reset_counter += 1
    elif event == 'rewind':
        clock.set_ros_time_override(rclpy.time.Time(seconds=9))
    elif event == 'change_source':
        adapter.set_parameters([Parameter('use_sim_time', value=False)])
    else:
        adapter.position.z_reset_counter += 1
    adapter.control_tick()
    assert adapter.execution_invalid and adapter.recovery
    assert adapter.active['done'] is None
    adapter.command.assert_called_once()
    adapter.publish_setpoint.assert_not_called()


@pytest.mark.parametrize(
    'nav,armed',
    [
        (VehicleStatus.NAVIGATION_STATE_AUTO_LAND, True),
        (VehicleStatus.NAVIGATION_STATE_AUTO_LOITER, True),
        (VehicleStatus.NAVIGATION_STATE_OFFBOARD, False),
    ],
)
@pytest.mark.parametrize('phase', ['handoff', 'goto', 'pending_success'])
def test_loss_between_ticks_revokes_authority_even_if_offboard_returns(adapter, nav, armed, phase):
    from unittest.mock import Mock

    start_hold(adapter)
    adapter.publish_setpoint.reset_mock()
    adapter.publish_heartbeat = Mock()
    if phase != 'goto':
        adapter.hover_target = adapter.active['target']
        adapter.hover_until = time.monotonic() + 5.0
        adapter.active['done'] = (True, 'target held')
    if phase == 'handoff':
        adapter.active = None
    status_sample(adapter, armed=armed, nav=nav)
    assert adapter.hover_target is None and adapter.recovery
    if adapter.active:
        assert adapter.active['done'] is None
    status_sample(adapter, armed=True, nav=VehicleStatus.NAVIGATION_STATE_OFFBOARD)
    adapter.control_tick()
    assert adapter.recovery
    adapter.publish_setpoint.assert_not_called()
    adapter.publish_heartbeat.assert_not_called()


def test_goto_checks_authority_before_first_publication(adapter):
    start_hold(adapter)
    adapter.publish_setpoint.reset_mock()
    adapter.status.nav_state = VehicleStatus.NAVIGATION_STATE_AUTO_LOITER
    adapter.control_tick()
    assert adapter.recovery
    adapter.publish_setpoint.assert_not_called()


@pytest.mark.parametrize('reset', ['counter', 'clock'])
def test_reset_between_hold_decision_and_action_delivery_revokes_success(adapter, reset):
    from unittest.mock import Mock

    from flight_interfaces.action import GoTo

    adapter.set_parameters([Parameter('use_sim_time', value=True)])
    clock = adapter.get_clock()
    clock.set_ros_time_override(rclpy.time.Time(seconds=10))
    ready_ground(adapter)
    assert adapter.begin_execution(BeginExecution.Request(execution_id='delivery'), BeginExecution.Response()).accepted
    adapter.status.arming_state = VehicleStatus.ARMING_STATE_ARMED
    adapter.status.nav_state = VehicleStatus.NAVIGATION_STATE_OFFBOARD
    adapter.landed.landed = False
    goal = Mock(is_cancel_requested=False)
    goal.request = GoTo.Goal(execution_id='delivery', tolerance_m=0.1, hold_s=0.1, timeout_s=60.0)
    executor = SingleThreadedExecutor()
    executor.add_node(adapter)
    # Drive both timers manually to exclude an intervening control tick.
    for timer in adapter.timers:
        timer.cancel()
    task = executor.create_task(adapter.execute, goal, 'goto', GoTo)
    try:
        executor.spin_once(timeout_sec=0.1)
        adapter.control_tick()
        clock.set_ros_time_override(rclpy.time.Time(seconds=11))
        adapter.control_tick()
        assert adapter.active['done'][0]
        if reset == 'counter':
            adapter.position.z_reset_counter += 1
        else:
            clock.set_ros_time_override(rclpy.time.Time(seconds=10))
        adapter.wake_actions()
        executor.spin_once(timeout_sec=0.1)
        assert adapter.execution_invalid and adapter.recovery
        assert adapter.active['done'] is None and adapter.hover_target is None
        goal.succeed.assert_not_called()
        clock.set_ros_time_override(rclpy.time.Time(seconds=12))
        ready_ground(adapter)
        adapter.control_tick()
        adapter.wake_actions()
        executor.spin_until_future_complete(task, timeout_sec=1.0)
        assert task.done() and not task.result().success
        goal.abort.assert_called_once()
    finally:
        executor.shutdown()


def test_reset_at_finish_releases_grounded_execution_but_rejects_success(adapter):
    from unittest.mock import Mock

    from flight_interfaces.action import Takeoff
    from px4_msgs.msg import VehicleCommand
    from rclpy.action import GoalResponse

    ready_ground(adapter)
    adapter.command_pub.publish = Mock()
    assert adapter.begin_execution(BeginExecution.Request(execution_id='finish'), BeginExecution.Response()).accepted
    pos = VehicleLocalPosition()
    pos.xy_valid = pos.z_valid = True
    pos.xy_reset_counter = adapter.position.xy_reset_counter + 1
    pos.z_reset_counter = adapter.position.z_reset_counter
    adapter.on_position(pos)
    adapter.control_tick()
    assert adapter.execution_invalid and adapter.recovery is None
    assert adapter.execution is not None and adapter.execution.execution_id == 'finish'
    assert (
        adapter.goal_callback(Takeoff.Goal(execution_id='finish', altitude_m=2.0, timeout_s=30.0))
        == GoalResponse.REJECT
    )
    assert not any(
        call.args[0].command == VehicleCommand.VEHICLE_CMD_NAV_LAND
        for call in adapter.command_pub.publish.call_args_list
    )
    reply = adapter.finish_execution(
        FinishExecution.Request(execution_id='finish', success=True), FinishExecution.Response()
    )
    assert not reply.accepted and reply.safe and reply.status == FinishExecution.Response.STATUS_RELEASED
    assert adapter.execution is None and adapter.last_released_execution_id == 'finish'
    assert not any(
        call.args[0].command == VehicleCommand.VEHICLE_CMD_NAV_LAND
        for call in adapter.command_pub.publish.call_args_list
    )


def test_on_ack_accepts_rejection_when_ros_clock_leads_px4_source_time(adapter):
    from px4_msgs.msg import VehicleCommand

    from px4_flight_adapter.adapter import EntryEvidence

    adapter.set_parameters([Parameter('use_sim_time', value=True)])
    clock = adapter.get_clock()
    clock.set_ros_time_override(rclpy.time.Time(seconds=12))
    ready_ground(adapter)
    adapter.status.nav_state = VehicleStatus.NAVIGATION_STATE_AUTO_LOITER
    assert adapter.begin_execution(BeginExecution.Request(execution_id='ack-lead'), BeginExecution.Response()).accepted
    clock.set_ros_time_override(rclpy.time.Time(seconds=12, nanoseconds=100_000_000))
    adapter.entry = EntryEvidence()
    adapter._send_entry(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
    assert adapter.entry.boundary_us == 12_100_000
    assert adapter.entry.ack_boundary_us == 12_000_000
    ack_msg = VehicleCommandAck()
    ack_msg.timestamp = 12_020_000
    ack_msg.command = VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM
    ack_msg.result = VehicleCommandAck.VEHICLE_CMD_RESULT_DENIED
    ack_msg.target_system = 1
    ack_msg.target_component = 191
    ack_msg.from_external = False
    adapter.on_ack(ack_msg)
    assert adapter.entry.arm_rejected is True and adapter.entry.pending == 0
    assert adapter.entry.boundary_us == 12_100_000
    assert adapter.entry.ack_boundary_us == 12_020_000
    assert adapter.recovery is not None


def test_report_command_subscriptions(monkeypatch):
    from unittest.mock import Mock

    import flight_trial
    import record_flight
    from px4_flight_adapter import topics

    node = Mock()
    node.get_clock.return_value.now.return_value.nanoseconds = 1
    monkeypatch.setattr(flight_trial, 'fly', Mock())
    record_flight.record(node, {})
    subscribed = {call.args[1] for call in node.create_subscription.call_args_list}
    assert {
        topics.GOTO_SETPOINT_TOPIC,
        topics.TRAJECTORY_SETPOINT_TOPIC,
        topics.OFFBOARD_CONTROL_MODE_TOPIC,
        topics.VEHICLE_COMMAND_TOPIC,
    } <= subscribed


def test_cancel_stamp_includes_trigger():
    from flight_trial import cancel_time

    assert cancel_time(7, {'t': 7.004}) == 7.004
    assert cancel_time(7.004, {'t': 7}) == 7.004
