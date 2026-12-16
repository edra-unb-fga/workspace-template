"""Exercise execution admission and wall-clock safety with a real ROS node."""
import sys
import threading
import time
from pathlib import Path

import pytest
import rclpy
from rclpy.parameter import Parameter
from rclpy.executors import SingleThreadedExecutor
from flight_interfaces.msg import FlightState
from flight_interfaces.srv import BeginExecution, FinishExecution
from px4_msgs.msg import VehicleLocalPosition, VehicleStatus, VehicleLandDetected

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/px4_flight_adapter'))
from px4_flight_adapter.adapter import FlightAdapter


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
    position.x, position.y, position.z = 3., 4., -1.
    landed = VehicleLandDetected()
    landed.landed = True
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
    adapter.landed_at = time.monotonic() - 4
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
            executor.spin_once(timeout_sec=.1)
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
    adapter.active = {'kind': 'goto', 'start': time.monotonic()-2,
                      'timeout': 1., 'done': None}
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
    assert adapter.finish_execution(FinishExecution.Request(execution_id='timeout-owner'), FinishExecution.Response()).safe
    assert adapter.begin_execution(BeginExecution.Request(execution_id='next'), BeginExecution.Response()).accepted


def test_estimator_reset_requests_recovery_and_stops_setpoints(adapter):
    from unittest.mock import Mock
    ready_ground(adapter)
    assert adapter.begin_execution(BeginExecution.Request(execution_id='reset-owner'), BeginExecution.Response()).accepted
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
    operation = {'kind': 'land', 'start': time.monotonic(), 'timeout': 90., 'done': None}
    adapter.active = operation
    adapter.landed_at = time.monotonic()-4
    adapter.control_tick()
    assert operation['done'] is None, 'stale landed flags must not complete Land'
    adapter.on_landed(VehicleLandDetected(landed=True))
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
    adapter.active = {'kind': 'goto', 'start': time.monotonic(), 'timeout': 10., 'done': None}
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
    adapter.landed_at = time.monotonic() - 4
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
    from rclpy.action import GoalResponse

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


def test_arm_command_requires_fresh_post_command_telemetry_for_safe(adapter):
    from unittest.mock import Mock
    ready_ground(adapter)
    identifier = 'post-cmd-safe-owner'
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
    adapter.status.timestamp = 2_500_000
    adapter.publish_setpoint = Mock()
    adapter.command = Mock()
    adapter.control_tick()
    assert adapter.mode_sent_at > 0.0
    assert adapter.command.call_count == 2
    assert not adapter.safe()

    # Fresh status alone is insufficient if landed_at is still from before mode_sent_at.
    time.sleep(0.01)
    status = VehicleStatus()
    status.arming_state = VehicleStatus.ARMING_STATE_DISARMED
    status.pre_flight_checks_pass = True
    adapter.on_status(status)
    assert not adapter.safe()

    landed = VehicleLandDetected()
    landed.landed = True
    adapter.on_landed(landed)
    assert adapter.safe()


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
    adapter.status.timestamp = 2_500_000
    adapter.publish_setpoint = Mock()

    cmd_calls = 0
    threads = []

    def fake_command(*_args):
        nonlocal cmd_calls
        cmd_calls += 1
        if cmd_calls == 2:
            ev_status = threading.Event()
            ev_landed = threading.Event()
            pre_status = VehicleStatus()
            pre_status.arming_state = VehicleStatus.ARMING_STATE_DISARMED
            pre_status.pre_flight_checks_pass = True
            pre_landed = VehicleLandDetected()
            pre_landed.landed = True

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
            # Ensure both callbacks sample arrival timestamps before mode_sent_at is recorded.
            time.sleep(0.05)

    adapter.command = fake_command
    adapter.control_tick()
    for thread in threads:
        thread.join(timeout=5.0)
        assert not thread.is_alive()

    assert cmd_calls == 2
    assert adapter.mode_sent_at > 0.0
    assert adapter.status_at < adapter.mode_sent_at
    assert adapter.landed_at < adapter.mode_sent_at
    assert not adapter.safe()

    # An older blocked callback must not overwrite newer telemetry already recorded under lock.
    older_status = VehicleStatus()
    older_status.arming_state = VehicleStatus.ARMING_STATE_ARMED
    newer_status = VehicleStatus()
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
    adapter.on_status(post_status)
    adapter.on_landed(post_landed)
    assert adapter.safe()
