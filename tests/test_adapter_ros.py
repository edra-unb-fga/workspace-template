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
