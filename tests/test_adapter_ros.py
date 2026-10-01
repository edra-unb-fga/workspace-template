"""Exercise execution admission and wall-clock safety with a real ROS node."""
import sys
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
