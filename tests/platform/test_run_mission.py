"""Verify goal-UUID cancellation and reconciliation in tools/run_mission.py."""

import importlib.util
import math
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import rclpy
from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from flight_interfaces.msg import FlightCode, VehicleState
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, ReliabilityPolicy
from rclpy.task import Future

import edra_pytest

spec = importlib.util.spec_from_file_location('run_mission', edra_pytest.repo_root() / 'tools/run_mission.py')
run_mission = importlib.util.module_from_spec(spec)
spec.loader.exec_module(run_mission)


RUN = 'run-12eeac55-e18f-4b2d-b7c1-9b3933093763'


def _safe_msg(owner=RUN):
    """The drone is down, and this mission was the last one."""
    return VehicleState(
        phase=VehicleState.PHASE_IDLE, ground=VehicleState.GROUND_CAN_BE_PREPARED, last_mission_id=owner
    )


def _terminal(detail='landed and disarmed confirmed'):
    return SimpleNamespace(status=GoalStatus.STATUS_CANCELED, result=SimpleNamespace(return_message=RUN + ' ' + detail))


@pytest.fixture
def terminal(monkeypatch):
    result = Mock(return_value=_terminal())
    monkeypatch.setattr(run_mission, 'result_by_uuid', result)
    return result


def _fresh_state():
    return {'msg': _safe_msg(), 'seq': 1}


def test_send_goal_timeout_requires_fresh_safe_state_after_cancel(monkeypatch, capsys, terminal):
    rclpy.init(domain_id=175)
    node = rclpy.create_node('test_run_mission_timeout')
    try:
        sent_uuids = []

        class FakeClient:
            def send_goal_async(self, _goal, goal_uuid=None):
                sent_uuids.append(goal_uuid)
                return Future()

        monkeypatch.setattr(run_mission, 'MISSION_GOAL_ACCEPT_TIMEOUT_S', 0.05)
        monkeypatch.setattr(run_mission, 'MISSION_LATE_ACCEPT_WAIT_S', 0.03)
        cancel_calls = []

        def fake_cancel(_node, goal_uuid, timeout_s):
            cancel_calls.append((goal_uuid, timeout_s))
            return CancelGoal.Response(return_code=CancelGoal.Response.ERROR_NONE)

        # Case A: Cached preflight safe state (seq=1) with no fresh update is NOT sufficient.
        state = _fresh_state()
        with pytest.raises(TimeoutError):
            run_mission.execute_mission(
                node,
                FakeClient(),
                SimpleNamespace(),
                {'mission_timeout_s': 60.0, 'recovery_timeout_s': 0.08},
                state,
                cancel_by_uuid_fn=fake_cancel,
            )
        assert len(sent_uuids) == 1 and sent_uuids[0] is not None
        assert cancel_calls == [(sent_uuids[0], run_mission.MISSION_CANCEL_TIMEOUT_S)]
        err = capsys.readouterr().err
        assert 'unresolved mission execution' in err
        assert bytes(sent_uuids[0].uuid).hex() in err

        # Case B: Fresh safe /flight/state arriving AFTER cancel confirms reconciliation.
        cancel_calls.clear()
        state = _fresh_state()
        timer = node.create_timer(0.02, lambda: run_mission.record_flight_state(state, _safe_msg()))
        try:
            with pytest.raises(TimeoutError):
                run_mission.execute_mission(
                    node,
                    FakeClient(),
                    SimpleNamespace(),
                    {'mission_timeout_s': 60.0, 'recovery_timeout_s': 0.5},
                    state,
                    cancel_by_uuid_fn=fake_cancel,
                )
        finally:
            node.destroy_timer(timer)
        assert 'unresolved mission execution' not in capsys.readouterr().err

        # Case C: Failed cancel RPC emits explicit warning naming the UUID hex.
        cancel_calls.clear()

        def failed_cancel(_node, goal_uuid, timeout_s):
            cancel_calls.append((goal_uuid, timeout_s))
            return None

        state = {'msg': VehicleState(mission_id=RUN, phase=VehicleState.PHASE_MOVING), 'seq': 1}
        with pytest.raises(TimeoutError):
            run_mission.execute_mission(
                node,
                FakeClient(),
                SimpleNamespace(),
                {'mission_timeout_s': 60.0, 'recovery_timeout_s': 0.05},
                state,
                cancel_by_uuid_fn=failed_cancel,
            )
        err = capsys.readouterr().err
        assert 'unresolved mission execution' in err
        assert bytes(sent_uuids[-1].uuid).hex() in err
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_unknown_goal_id_reconciles_unsettled_late_accept_and_late_reject(monkeypatch, capsys, terminal):
    rclpy.init(domain_id=176)
    node = rclpy.create_node('test_run_mission_unknown_goal')
    try:
        monkeypatch.setattr(run_mission, 'MISSION_GOAL_ACCEPT_TIMEOUT_S', 0.03)
        monkeypatch.setattr(run_mission, 'MISSION_LATE_ACCEPT_WAIT_S', 0.12)

        def unknown_cancel(_node, _goal_uuid, _timeout_s):
            return CancelGoal.Response(return_code=CancelGoal.Response.ERROR_UNKNOWN_GOAL_ID)

        # Case A: Unsettled send_future + ERROR_UNKNOWN_GOAL_ID -> MUST warn even with cached safe state.
        sent_uuids = []

        class ForeverPendingClient:
            def send_goal_async(self, _goal, goal_uuid=None):
                sent_uuids.append(goal_uuid)
                return Future()

        with pytest.raises(TimeoutError):
            run_mission.execute_mission(
                node,
                ForeverPendingClient(),
                SimpleNamespace(),
                {'mission_timeout_s': 60.0, 'recovery_timeout_s': 0.05},
                _fresh_state(),
                cancel_by_uuid_fn=unknown_cancel,
            )
        err = capsys.readouterr().err
        assert 'unresolved mission execution' in err
        assert bytes(sent_uuids[-1].uuid).hex() in err

        # Case B: send_future resolves late to accepted handle -> cancels handle & requires fresh safe state.
        state = _fresh_state()
        late_send_future = Future()
        late_handle = Mock()
        late_handle.accepted = True
        late_handle.get_result_async.return_value = Future()
        cancel_done = Future()
        cancel_done.set_result(CancelGoal.Response(return_code=CancelGoal.Response.ERROR_NONE))
        late_handle.cancel_goal_async.return_value = cancel_done

        class LateAcceptClient:
            def send_goal_async(self, _goal, goal_uuid=None):
                return late_send_future

        timers = []

        def resolve_late_accept():
            if not late_send_future.done():
                late_send_future.set_result(late_handle)
            else:
                run_mission.record_flight_state(state, _safe_msg())

        def unknown_then_late_accept(_node, _goal_uuid, _timeout_s):
            timers.append(node.create_timer(0.02, resolve_late_accept))
            return CancelGoal.Response(return_code=CancelGoal.Response.ERROR_UNKNOWN_GOAL_ID)

        try:
            with pytest.raises(TimeoutError):
                run_mission.execute_mission(
                    node,
                    LateAcceptClient(),
                    SimpleNamespace(),
                    {'mission_timeout_s': 60.0, 'recovery_timeout_s': 0.4},
                    state,
                    cancel_by_uuid_fn=unknown_then_late_accept,
                )
        finally:
            for t in timers:
                node.destroy_timer(t)
        late_handle.cancel_goal_async.assert_called_once()
        assert 'unresolved mission execution' not in capsys.readouterr().err

        # Case C: send_future resolves late to rejected handle -> settled without warning.
        late_reject_future = Future()
        rejected_handle = Mock()
        rejected_handle.accepted = False
        timers.clear()

        class LateRejectClient:
            def send_goal_async(self, _goal, goal_uuid=None):
                return late_reject_future

        def unknown_then_late_reject(_node, _goal_uuid, _timeout_s):
            timers.append(
                node.create_timer(
                    0.02,
                    lambda: not late_reject_future.done() and late_reject_future.set_result(rejected_handle),
                )
            )
            return CancelGoal.Response(return_code=CancelGoal.Response.ERROR_UNKNOWN_GOAL_ID)

        try:
            with pytest.raises(TimeoutError):
                run_mission.execute_mission(
                    node,
                    LateRejectClient(),
                    SimpleNamespace(),
                    {'mission_timeout_s': 60.0, 'recovery_timeout_s': 0.1},
                    _fresh_state(),
                    cancel_by_uuid_fn=unknown_then_late_reject,
                )
        finally:
            for t in timers:
                node.destroy_timer(t)
        assert 'unresolved mission execution' not in capsys.readouterr().err
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_send_goal_interrupt_cancels_by_assigned_uuid(monkeypatch, capsys, terminal):
    rclpy.init(domain_id=177)
    node = rclpy.create_node('test_run_mission_interrupt')
    try:
        sent_uuids = []

        class PendingClient:
            def send_goal_async(self, _goal, goal_uuid=None):
                sent_uuids.append(goal_uuid)
                return Future()

        cancel_calls = []

        def fake_cancel(_node, goal_uuid, timeout_s):
            cancel_calls.append((goal_uuid, timeout_s))
            return CancelGoal.Response(return_code=CancelGoal.Response.ERROR_NONE)

        state = _fresh_state()
        orig_wait = run_mission.wait

        def interrupting_wait(_node, future, _seconds, launcher_token=None):
            raise KeyboardInterrupt()

        monkeypatch.setattr(run_mission, 'wait', interrupting_wait)
        timer = node.create_timer(0.01, lambda: run_mission.record_flight_state(state, _safe_msg()))
        monkeypatch.setattr(run_mission, 'MISSION_CANCEL_TIMEOUT_S', 0.2)
        try:
            with pytest.raises(KeyboardInterrupt):
                run_mission.execute_mission(
                    node,
                    PendingClient(),
                    SimpleNamespace(),
                    {'mission_timeout_s': 60.0},
                    state,
                    cancel_by_uuid_fn=fake_cancel,
                )
            assert len(sent_uuids) == 1
            assert cancel_calls == [(sent_uuids[0], 0.2)]
            assert 'unresolved mission execution' not in capsys.readouterr().err
        finally:
            node.destroy_timer(timer)
            monkeypatch.setattr(run_mission, 'wait', orig_wait)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_accepted_goal_result_timeout_reconciles_cancel_and_fresh_state(monkeypatch, capsys, terminal):
    rclpy.init(domain_id=178)
    node = rclpy.create_node('test_run_mission_result_timeout')
    try:
        speeds = []
        monkeypatch.setattr(
            run_mission, 'mission_result_timeout_s', lambda _params, max_rtf: speeds.append(max_rtf) or 0.03
        )

        def make_client(cancel_code):
            handle = Mock()
            handle.accepted = True
            handle.get_result_async.return_value = Future()
            cancel_done = Future()
            cancel_done.set_result(CancelGoal.Response(return_code=cancel_code))
            handle.cancel_goal_async.return_value = cancel_done
            send_future = Future()
            send_future.set_result(handle)

            class AcceptedClient:
                def send_goal_async(self, _goal, goal_uuid=None):
                    return send_future

                def server_is_ready(self):
                    return True

            return AcceptedClient(), handle

        # Case A: ERROR_REJECTED emits unresolved warning even if state is already safe.
        client_rej, handle_rej = make_client(CancelGoal.Response.ERROR_REJECTED)
        with pytest.raises(TimeoutError):
            run_mission.execute_mission(
                node,
                client_rej,
                SimpleNamespace(),
                {'mission_timeout_s': 60.0, 'recovery_timeout_s': 0.05},
                _fresh_state(),
            )
        handle_rej.cancel_goal_async.assert_called_once()
        assert 'unresolved mission execution' in capsys.readouterr().err

        # Case B: ERROR_NONE without fresh state update emits unresolved warning.
        client_stale, _ = make_client(CancelGoal.Response.ERROR_NONE)
        with pytest.raises(TimeoutError):
            run_mission.execute_mission(
                node,
                client_stale,
                SimpleNamespace(),
                {'mission_timeout_s': 60.0, 'recovery_timeout_s': 0.05},
                _fresh_state(),
            )
        assert 'unresolved mission execution' in capsys.readouterr().err

        # Case C: ERROR_NONE + fresh safe state confirms without warning.
        client_ok, handle_ok = make_client(CancelGoal.Response.ERROR_NONE)
        state = _fresh_state()
        timer = node.create_timer(0.02, lambda: run_mission.record_flight_state(state, _safe_msg()))
        try:
            with pytest.raises(TimeoutError):
                run_mission.execute_mission(
                    node,
                    client_ok,
                    SimpleNamespace(),
                    {'mission_timeout_s': 60.0, 'recovery_timeout_s': 0.4},
                    state,
                    max_rtf=0.25,
                )
        finally:
            node.destroy_timer(timer)
        assert speeds == [1.0, 1.0, 0.25]
        handle_ok.cancel_goal_async.assert_called_once()
        assert 'unresolved mission execution' not in capsys.readouterr().err
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_accepted_goal_result_interrupt_cancels_and_warns_when_unconfirmed(monkeypatch, capsys):
    rclpy.init(domain_id=179)
    node = rclpy.create_node('test_run_mission_result_interrupt')
    try:
        result_future = Future()
        handle = Mock()
        handle.accepted = True
        handle.get_result_async.return_value = result_future
        cancel_done = Future()
        cancel_done.set_result(CancelGoal.Response(return_code=CancelGoal.Response.ERROR_REJECTED))
        handle.cancel_goal_async.return_value = cancel_done
        send_future = Future()
        send_future.set_result(handle)

        class AcceptedClient:
            def send_goal_async(self, _goal, goal_uuid=None):
                return send_future

            def server_is_ready(self):
                return True

        def interrupting_result_wait(_n, _client, future, _seconds, _state, launcher_token=None):
            assert future is result_future
            raise KeyboardInterrupt()

        monkeypatch.setattr(run_mission, 'wait_for_result', interrupting_result_wait)
        with pytest.raises(KeyboardInterrupt):
            run_mission.execute_mission(
                node,
                AcceptedClient(),
                SimpleNamespace(),
                {'mission_timeout_s': 60.0, 'recovery_timeout_s': 0.05},
                _fresh_state(),
            )
        handle.cancel_goal_async.assert_called_once()
        assert 'unresolved mission execution' in capsys.readouterr().err
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_interrupt_during_uuid_cancel_still_emits_unresolved_warning(monkeypatch, capsys):
    rclpy.init(domain_id=180)
    node = rclpy.create_node('test_run_mission_interrupt_during_uuid_cancel')
    try:
        sent_uuids = []

        class PendingClient:
            def send_goal_async(self, _goal, goal_uuid=None):
                sent_uuids.append(goal_uuid)
                return Future()

        def interrupting_cancel(_node, _goal_uuid, _timeout_s):
            raise KeyboardInterrupt()

        monkeypatch.setattr(run_mission, 'MISSION_GOAL_ACCEPT_TIMEOUT_S', 0.03)
        with pytest.raises(KeyboardInterrupt):
            run_mission.execute_mission(
                node,
                PendingClient(),
                SimpleNamespace(),
                {'mission_timeout_s': 60.0, 'recovery_timeout_s': 0.05},
                _fresh_state(),
                cancel_by_uuid_fn=interrupting_cancel,
            )
        err = capsys.readouterr().err
        assert 'unresolved mission execution' in err
        assert bytes(sent_uuids[0].uuid).hex() in err
    finally:
        node.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize('release', ['', 'run-unrelated', RUN])
def test_interrupt_inside_send_uses_same_uuid_for_late_cancel_and_result(monkeypatch, terminal, capsys, release):
    rclpy.init(domain_id=175)
    node = rclpy.create_node('test_interrupt_in_dispatch')
    try:
        monkeypatch.setattr(run_mission, 'MISSION_CANCEL_TIMEOUT_S', 0.12)
        monkeypatch.setattr(run_mission, 'MISSION_LATE_ACCEPT_WAIT_S', 0.01)
        client = Mock()
        sent = []

        def dispatch(goal, goal_uuid):
            sent.append(goal_uuid)
            raise KeyboardInterrupt()

        client.send_goal_async.side_effect = dispatch
        cancel = Mock(
            side_effect=[
                CancelGoal.Response(return_code=CancelGoal.Response.ERROR_UNKNOWN_GOAL_ID),
                CancelGoal.Response(return_code=CancelGoal.Response.ERROR_NONE),
            ]
        )
        state = _fresh_state()
        node.create_timer(0.01, lambda: run_mission.record_flight_state(state, _safe_msg(release)))
        with pytest.raises(KeyboardInterrupt):
            run_mission.execute_mission(node, client, object(), {'recovery_timeout_s': 0.12}, state, cancel)
        assert len(sent) == 1 and any(sent[0].uuid)
        assert [call.args[1] for call in cancel.call_args_list] == sent * 2
        terminal.assert_called_once_with(node, sent[0], 0.12)
        assert ('unresolved mission execution' in capsys.readouterr().err) == (release != RUN)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_pre_begin_cancellation_requires_explicit_uuid_bound_terminal_result(terminal):
    node, goal = Mock(), Mock()
    terminal.return_value = _terminal('the mission had not begun')
    assert run_mission.reconcile_result(node, goal, _fresh_state(), 0.01)
    terminal.assert_called_once_with(node, goal, 0.01)
    terminal.return_value.status = GoalStatus.STATUS_UNKNOWN
    assert not run_mission.reconcile_result(node, goal, _fresh_state(), 0.01)
    terminal.return_value = None
    assert not run_mission.reconcile_result(node, goal, _fresh_state(), 0.01)


@pytest.mark.parametrize(
    'failure',
    [
        'start timed out',
        'action unavailable',
        'takeoff rejected',
        'acceptance timed out',
        'dispatch interrupted',
        'takeoff failed',
        'not airborne in Offboard',
    ],
)
def test_failsafe_cleanup_covers_begin_and_uncertain_acceptance(monkeypatch, failure):
    import failsafe

    node, begin, action = Mock(), Mock(), Mock()
    node.create_client.return_value = begin
    begin.call_async.return_value.done.return_value = failure != 'start timed out'
    begin.call_async.return_value.result.return_value.accepted = True
    action.wait_for_server.return_value = failure != 'action unavailable'
    action.send_goal_async.return_value.done.return_value = failure != 'acceptance timed out'
    handle = action.send_goal_async.return_value.result.return_value
    handle.accepted = failure in ('takeoff failed', 'not airborne in Offboard')
    code = failsafe.FlightCode.TIMEOUT if failure == 'takeoff failed' else failsafe.FlightCode.OK
    handle.get_result_async.return_value.result.return_value.result.code = code
    if failure == 'dispatch interrupted':
        action.send_goal_async.side_effect = RuntimeError(failure)
    monkeypatch.setattr(failsafe, 'ActionClient', Mock(return_value=action))
    monkeypatch.setattr(failsafe, 'spin_until', lambda node, done, seconds: seconds == 60 or done())
    cancel = Mock(side_effect=RuntimeError('cancel transport unavailable'))
    end = Mock(side_effect=RuntimeError('end transport unavailable'))
    monkeypatch.setattr(failsafe, 'cancel_goal_by_uuid', cancel)
    monkeypatch.setattr(failsafe, 'end_mission', end)
    with pytest.raises((SystemExit, RuntimeError), match=failure):
        failsafe.run_test(node)
    owner = begin.call_async.call_args.args[0].mission_id
    assert owner and end.call_args.args[1] == owner
    if failure in ('acceptance timed out', 'dispatch interrupted'):
        action.send_goal_async.assert_called_once()
        goal_uuid = action.send_goal_async.call_args.kwargs['goal_uuid']
        assert any(goal_uuid.uuid)
        cancel.assert_called_once_with(node, goal_uuid, 3.0, action='/flight/takeoff')
    else:
        cancel.assert_not_called()


def test_failsafe_begin_rejected_skips_the_cleanup(monkeypatch, capsys):
    import failsafe

    node, begin = Mock(), Mock()
    node.create_client.return_value = begin
    begin.call_async.return_value.done.return_value = True
    begin.call_async.return_value.result.return_value.accepted = False
    begin.call_async.return_value.result.return_value.message = 'busy'
    monkeypatch.setattr(failsafe, 'spin_until', lambda node, done, seconds: seconds == 60 or done())
    cleanup = Mock()
    monkeypatch.setattr(failsafe, 'cleanup', cleanup)
    with pytest.raises(SystemExit, match='flight mission rejected: busy'):
        failsafe.run_test(node)
    cleanup.assert_not_called()
    assert 'unconfirmed release' not in capsys.readouterr().err


def test_failsafe_resumes_before_cancellation_and_end(monkeypatch):
    import failsafe

    events = []
    monkeypatch.setattr(failsafe.os, 'kill', lambda pid, sig: events.append((pid, sig)))
    monkeypatch.setattr(
        failsafe, 'cancel_goal_by_uuid', lambda node, goal, timeout, action: events.append((goal, action))
    )
    monkeypatch.setattr(failsafe, 'end_mission', lambda node, owner, state, success, deadline: events.append(owner))
    failsafe.cleanup(Mock(), 54321, 'test-uuid', RUN, {}, False)
    assert events == [(54321, failsafe.signal.SIGCONT), ('test-uuid', '/flight/takeoff'), RUN]


@pytest.mark.parametrize('evidence', ['matching', 'answer-only', 'wrong-owner', 'stale', 'in-the-air'])
def test_failsafe_end_verifies_release_and_deadline(monkeypatch, evidence):
    import failsafe

    node = Mock()
    client = node.create_client.return_value
    # The answer alone proves nothing. It says so also when the mission ended long ago.
    client.call_async.return_value.result.return_value = failsafe.EndMission.Response(accepted=True, on_ground=True)
    now = [10.0]
    state = {'msg': _safe_msg(), 'at': 9.9 if evidence == 'stale' else 0.0}
    messages = {
        'matching': _safe_msg(),
        'wrong-owner': _safe_msg('other'),
        'in-the-air': _safe_msg(),
    }
    if evidence == 'in-the-air':
        messages[evidence].ground = VehicleState.GROUND_UNKNOWN

    def spin(node, done, seconds):
        now[0] += min(0.25, seconds)
        if evidence in messages:
            state.update(msg=messages[evidence], at=now[0])
        return done()

    monkeypatch.setattr(failsafe.rclpy, 'ok', lambda: True)
    monkeypatch.setattr(failsafe.time, 'monotonic', lambda: now[0])
    monkeypatch.setattr(failsafe, 'spin_until', spin)
    assert failsafe.end_mission(node, RUN, state, False, 11.0) == (evidence == 'matching')
    assert 10.0 < now[0] <= 11.0
    assert client.call_async.call_args_list
    assert all(call.args[0].mission_id == RUN for call in client.call_async.call_args_list)


@pytest.mark.parametrize(
    'landing',
    [
        'by PX4',
        'after 2.5 s in Offboard',
        'after a long time in Offboard',
        'another mode',
        'never',
        'but the mission is not released',
    ],
)
def test_failsafe_asks_whether_px4_lands_without_the_heartbeat(monkeypatch, capsys, landing):
    """The whole test, with a drone that flies and an adapter that is stopped."""
    import failsafe

    status, topics, sent = failsafe.VehicleStatus, {}, []
    now = [0.0]
    px4 = {'nav_state': status.NAVIGATION_STATE_AUTO_LOITER, 'arming_state': status.ARMING_STATE_DISARMED}
    state = _safe_msg('')
    stopped_at = [None]

    def px4_stamp():
        return round((now[0] + 500) * 1e6)  # PX4 has a clock of its own

    def spin_once(_node, timeout_sec):
        now[0] += timeout_sec
        flying = px4['arming_state'] == status.ARMING_STATE_ARMED
        if stopped_at[0] is None:
            topics['/flight/state'](state)
        else:
            frozen = now[0] - stopped_at[0]
            late = {'after 2.5 s in Offboard': 2.5, 'after a long time in Offboard': 31}
            if frozen > late.get(landing, 1) and px4['nav_state'] == status.NAVIGATION_STATE_OFFBOARD:
                px4['nav_state_timestamp'] = px4_stamp()
                other = status.NAVIGATION_STATE_AUTO_RTL
                px4['nav_state'] = other if landing == 'another mode' else status.NAVIGATION_STATE_AUTO_LAND
            if frozen > 40 and landing != 'never':
                px4['arming_state'] = status.ARMING_STATE_DISARMED
        topics[failsafe.VEHICLE_STATUS_TOPIC](status(pre_flight_checks_pass=True, **px4))
        position = failsafe.VehicleLocalPosition(timestamp=px4_stamp(), xy_valid=True, z_valid=True)
        topics[failsafe.VEHICLE_LOCAL_POSITION_TOPIC](position)
        topics[failsafe.VEHICLE_LAND_DETECTED_TOPIC](failsafe.VehicleLandDetected(landed=not flying))

    def takeoff(goal, goal_uuid):
        sent.append(goal)
        px4.update(nav_state=status.NAVIGATION_STATE_OFFBOARD, arming_state=status.ARMING_STATE_ARMED)
        handle = Mock(accepted=True)
        handle.get_result_async.return_value.result.return_value.result.code = failsafe.FlightCode.OK
        return Mock(result=Mock(return_value=handle))

    def signal(pid, number):
        assert pid == 54321
        if number == failsafe.signal.SIGSTOP:
            stopped_at[0] = now[0]
        else:
            stopped_at[0] = None
            if landing != 'but the mission is not released':
                state.last_mission_id = begin.call_async.call_args.args[0].mission_id

    node, begin, action = Mock(), Mock(), Mock()
    node.create_subscription.side_effect = lambda kind, topic, callback, qos: topics.update({topic: callback})
    node.get_clock.return_value.now.return_value.to_msg.return_value = rclpy.time.Time(seconds=7).to_msg()
    node.create_client.return_value = begin
    action.send_goal_async.side_effect = takeoff
    monkeypatch.setattr(failsafe, 'ActionClient', Mock(return_value=action))
    monkeypatch.setattr(failsafe, 'adapter_pid', lambda: 54321)
    monkeypatch.setattr(failsafe.os, 'kill', signal)
    monkeypatch.setattr(failsafe, 'time', SimpleNamespace(monotonic=lambda: now[0]))
    monkeypatch.setattr(failsafe, 'rclpy', SimpleNamespace(spin_once=spin_once, ok=lambda: True))
    assert failsafe.run_test(node) == (0 if landing == 'by PX4' else 1)
    released = landing != 'but the mission is not released'
    assert sent[0].height == 2.0 and (sent[0].mission_id == state.last_mission_id) == released
    # Without a sign of life the adapter itself would land, and the test would prove nothing.
    period, sign_of_life = node.create_timer.call_args.args
    sign_of_life()
    alive = node.create_publisher.return_value.publish.call_args.args[0]
    assert period <= 0.5 and alive.completed_ticks and alive.header.stamp.sec == 7
    assert alive.mission_id == sent[0].mission_id
    out = capsys.readouterr().out
    assert f'adapter_released={released}' in out
    took = float(out.split('left Offboard ')[1].split()[0])
    expected = {'after 2.5 s in Offboard': 2.5, 'after a long time in Offboard': math.inf}.get(landing, 1)
    assert took == pytest.approx(expected, abs=0.11)


def test_uuid_result_service_uses_assigned_goal_id():
    from unique_identifier_msgs.msg import UUID

    rclpy.init(domain_id=175)
    node = rclpy.create_node('test_uuid_result')
    try:
        goal_uuid = UUID(uuid=list(range(16)))
        seen = []

        def get_result(request, response):
            seen.append(request.goal_id)
            response.status = GoalStatus.STATUS_CANCELED
            response.result.return_message = RUN + ' the mission had not begun'
            return response

        node.create_service(
            run_mission.ExecuteTree.Impl.GetResultService, '/mission/execute/_action/get_result', get_result
        )
        assert run_mission.reconcile_result(node, goal_uuid, _fresh_state(), 2.0)
        assert seen == [goal_uuid]
    finally:
        node.destroy_node()
        rclpy.shutdown()


def _sample(stamp_s, *, active=False, owner=RUN, height=0.0, airborne=False, **changes):
    msg = _safe_msg('' if active else owner)
    msg.header.stamp = rclpy.time.Time(seconds=stamp_s).to_msg()
    if active:
        msg.mission_id = owner
        msg.phase = VehicleState.PHASE_WAITING
    if airborne:
        msg.armed = True
        msg.phase = VehicleState.PHASE_HOVERING
        msg.ground = VehicleState.GROUND_UNKNOWN
    for name, value in changes.items():
        setattr(msg, name, value)
    return msg, height


@pytest.fixture
def verify_execution(monkeypatch):
    """Drive the real CLI subscription before dispatch, during the action and after its result."""
    import json
    import sys

    def run(
        samples,
        *,
        params=None,
        baseline=None,
        release=None,
        result_id=RUN,
        verify=True,
        result_delay=0.0,
        mission_state='ready',
        server_ready=True,
        flight_updates=None,
        change_odometry=None,
    ):
        now = [10.0]
        monkeypatch.setattr(run_mission, 'time', SimpleNamespace(monotonic=lambda: now[0]))
        monkeypatch.setattr(sys, 'argv', ['run_mission.py'] + (['--verify-flight'] if verify else []))
        data = {'mission': {'parameters': params if params is not None else {'takeoff_m': 2.0}, 'tree': 'Test'}}
        path = Mock()
        path.return_value.read_text.return_value = json.dumps(data)
        monkeypatch.setattr(run_mission, 'Path', path)
        ros = Mock()
        monkeypatch.setattr(run_mission, 'rclpy', ros)
        client = Mock()
        client.server_is_ready.return_value = server_ready
        monkeypatch.setattr(run_mission, 'ActionClient', Mock(return_value=client))
        node = ros.create_node.return_value
        callbacks = {}
        delivered = []
        dispatched = False
        mission_updates = iter(mission_state if isinstance(mission_state, list) else [mission_state])
        flights = iter(flight_updates) if flight_updates is not None else None

        def subscribe(msg_type, topic, callback, qos):
            if topic == '/mission/state':
                assert msg_type is run_mission.MissionState
                assert qos.depth == 1 and qos.durability == DurabilityPolicy.TRANSIENT_LOCAL
                assert qos.reliability == ReliabilityPolicy.RELIABLE
            elif topic == '/flight/odometry':
                assert verify and msg_type is Odometry
            else:
                assert topic == '/flight/state' and qos == (1 if verify else 10)
                assert msg_type is run_mission.VehicleState
            callbacks[topic] = callback

        node.create_subscription.side_effect = subscribe

        def publish(sample):
            msg, height = sample
            if verify and height is not None:
                odometry = Odometry()
                odometry.header.stamp = rclpy.time.Time(nanoseconds=run_mission.state_stamp(msg)).to_msg()
                odometry.header.frame_id = 'map'
                odometry.pose.pose.position.z = 12.0 + height
                if change_odometry and dispatched:
                    change_odometry(odometry)
                callbacks['/flight/odometry'](odometry)
            callbacks['/flight/state'](msg)
            delivered.append(msg)

        def spin(_node, timeout_sec):
            now[0] += timeout_sec
            if not dispatched:
                run_mission.ActionClient.assert_called_once_with(node, run_mission.ExecuteTree, '/mission/execute')
                assert callbacks.keys() - {'/flight/odometry'} == {'/flight/state', '/mission/state'}
                update = next(mission_updates, None)
                if isinstance(update, str):
                    update = SimpleNamespace(mission='Test', state=update)
                if update is not None:
                    callbacks['/mission/state'](update)
                if flights is None:
                    publish(baseline if delivered and baseline is not None else _sample(now[0], owner=''))
                elif (msg := next(flights, None)) is not None:
                    publish(msg)
            elif release is not False:
                publish(release or _sample(now[0]))

        def dispatch(_node, _client, _goal, _params, state, max_rtf):
            nonlocal dispatched
            dispatched = True
            assert delivered and state['msg'] is delivered[-1]
            for at, msg in samples:
                now[0] = at
                publish(msg)
            now[0] += result_delay
            return SimpleNamespace(
                status=GoalStatus.STATUS_SUCCEEDED,
                result=SimpleNamespace(return_message=f'{result_id} landed and disarmed confirmed'),
            )

        ros.spin_once.side_effect = spin
        monkeypatch.setattr(run_mission, 'execute_mission', Mock(side_effect=dispatch))
        return run_mission.main()

    return run


@pytest.mark.parametrize('updates', [[None, 'ready'], ['recovering', 'succeeded']])
def test_mission_waits_for_idle_executor_before_dispatch(verify_execution, updates):
    assert verify_execution([], verify=False, mission_state=updates) == 0
    assert run_mission.rclpy.spin_once.call_count == 2
    run_mission.execute_mission.assert_called_once()


@pytest.mark.parametrize('terminal_state', ['succeeded', 'failed', 'cancelled', 'recovery_unconfirmed'])
def test_mission_accepts_previous_terminal_state(verify_execution, terminal_state):
    assert verify_execution([], verify=False, mission_state=terminal_state) == 0
    run_mission.execute_mission.assert_called_once()


@pytest.mark.parametrize(
    'options, error',
    [
        ({'mission_state': None}, 'mission executor not ready for flight state'),
        ({'server_ready': False}, 'mission executor unavailable'),
        ({'flight_updates': []}, 'flight adapter not ready'),
        ({'flight_updates': [_sample(10)], 'mission_state': [None] * 17 + ['ready']}, 'flight adapter not ready'),
    ],
)
def test_mission_readiness_timeout_prevents_dispatch(verify_execution, options, error):
    with pytest.raises(RuntimeError, match=error):
        verify_execution([], verify=False, **options)
    run_mission.execute_mission.assert_not_called()


def test_mission_rejects_scenario_mismatch_immediately(verify_execution):
    with pytest.raises(RuntimeError, match='mission executor scenario mismatch: expected Test, running Other'):
        verify_execution(
            [], verify=False, mission_state=SimpleNamespace(mission='Other', state='ready'), server_ready=False
        )
    run_mission.rclpy.spin_once.assert_called_once()
    run_mission.execute_mission.assert_not_called()


def test_mission_rejects_blocked_flight_immediately(verify_execution):
    msg = _sample(10, active=True, detail='blocked')
    with pytest.raises(RuntimeError, match='flight unavailable: blocked'):
        verify_execution([], verify=False, mission_state=None, flight_updates=[msg])
    run_mission.rclpy.spin_once.assert_called_once()
    run_mission.execute_mission.assert_not_called()


@pytest.mark.parametrize('down', [False, True])
def test_drone_that_is_not_ready(verify_execution, down):
    """On the ground the adapter is asked anyway. Its answer says why, and one cause goes away only by asking."""
    ground = VehicleState.GROUND_SAFE if down else VehicleState.GROUND_UNKNOWN
    updates = [_sample(at, ground=ground, not_ready_reason='no position') for at in range(10, 1000)]
    if down:
        assert verify_execution([], verify=False, flight_updates=updates) == 0
        run_mission.execute_mission.assert_called_once()
        return
    with pytest.raises(RuntimeError, match='flight adapter not ready: no position'):
        verify_execution([], verify=False, flight_updates=updates)
    run_mission.execute_mission.assert_not_called()


@pytest.mark.parametrize('missing', [None, 'px4_connected', 'position_valid', 'heading_valid'])
def test_a_drone_that_does_not_get_ready_by_itself_is_asked(verify_execution, missing):
    """For example with an old arm command, which only the next mission clears."""
    known = dict.fromkeys(['px4_connected', 'position_valid', 'heading_valid'], True)
    msg = _sample(
        10, ground=VehicleState.GROUND_SAFE, not_ready_reason='old', **{**known, missing: False} if missing else known
    )
    assert verify_execution([], verify=False, flight_updates=[msg] * 1000) == 0
    waited = run_mission.rclpy.spin_once.call_count
    assert waited == 1 if missing is None else waited > 100


def test_reason_is_shown_before_the_first_mission(verify_execution):
    """Until the drone is ready, a mission program that has just started says nothing."""
    updates = [_sample(at, ground=VehicleState.GROUND_SAFE, not_ready_reason='no position') for at in range(10, 1000)]
    with pytest.raises(RuntimeError, match='not ready for flight state: no position'):
        verify_execution([], verify=False, flight_updates=updates, mission_state=None)


def _flight(height=1.0, owner=RUN):
    return [
        (at, _sample(at, active=True, airborne=True, height=height, owner=owner))
        for at in (10.5, 10.75, 11, 11.25, 11.5)
    ]


@pytest.mark.parametrize('tree', ['BeginOnly', 'AlwaysSuccess', 'BetweenTicks'])
def test_immediate_success_cannot_replace_airborne_evidence(verify_execution, tree):
    samples = {
        'BeginOnly': [(10.4, _sample(10.4, active=True))],
        'AlwaysSuccess': [],
        # The only notification that arrives may be the release, even with the right ID.
        'BetweenTicks': [(10.35, _sample(10.35))],
    }
    with pytest.raises(RuntimeError, match=r'no matching active|no continuous'):
        verify_execution(samples[tree])


@pytest.mark.parametrize('params, threshold', [({'takeoff_m': 4}, 1.0), ({'takeoff_m': 0.5}, 0.25), ({}, 0.5)])
def test_one_second_above_grounded_baseline_and_safe_release(verify_execution, params, threshold):
    assert verify_execution(_flight(threshold), params=params) == 0
    for height in (0, threshold - 0.01):
        with pytest.raises(RuntimeError, match='no continuous'):
            verify_execution(_flight(height), params=params)


@pytest.mark.parametrize(
    'change',
    [
        {'armed': False},
        {'ground': VehicleState.GROUND_SAFE},
        {'phase': VehicleState.PHASE_HANDED_OVER},
        {'mission_ending': True},
        {'mission_id': ''},
        {'height': None},  # above the ground once, and then no new odometry
    ],
)
def test_airborne_duration_does_not_bridge_grounded_or_inactive_samples(verify_execution, change):
    samples = _flight()
    if 'height' in change:
        samples.append((11.9, _sample(11.9, active=True, airborne=True)))
        samples = [(at, (msg, 1.0 if i == 1 else None)) for i, (at, (msg, _)) in enumerate(samples)]
    else:
        samples[2] = (11, _sample(11, active=True, airborne=True, height=1.0, **change))
    with pytest.raises(RuntimeError, match='no continuous'):
        verify_execution(samples)


@pytest.mark.parametrize('error', ['MyNode: broken', 'MyNode: run-1 is broken; run-2 too', 'two\nlines'])
def test_result_after_an_error_in_the_tree_names_its_mission(error):
    """As TreeExecutionServer and mission_executor.hpp put it together."""
    ours = f'the tree threw an error: {error}; landed and disarmed confirmed'
    reply = SimpleNamespace(result=SimpleNamespace(return_message=f'Behavior Tree exception:{error}; {RUN} {ours}'))
    assert run_mission.execution_result(reply) == (RUN, ours)


@pytest.mark.parametrize('result_id', [RUN[4:], 'run-not-a-uuid', 'run-32eeac55-e18f-4b2d-b7c1-9b3933093763'])
def test_mission_id_must_be_canonical_and_match_active_owner(verify_execution, result_id):
    with pytest.raises(RuntimeError, match='no matching active'):
        verify_execution(_flight(), result_id=result_id)


@pytest.mark.parametrize('bad_sample', ['gap', 'rewind', 'stamp', 'frozen', 'owner', 'late-result'])
def test_broken_telemetry_cannot_qualify_a_flight(verify_execution, bad_sample):
    samples = _flight()
    if bad_sample == 'gap':
        samples.append((13, _sample(13)))
    elif bad_sample == 'rewind':
        samples[2] = (10.7, samples[2][1])
    elif bad_sample == 'stamp':
        samples[2][1][0].header = _sample(1)[0].header
    elif bad_sample == 'frozen':
        # The adapter lives, but PX4 measures nothing for 1.25 s: the seconds before and after do not add up.
        samples += [(at, _sample(10.75, active=True, airborne=True, height=1.0)) for at in (11.75, 11.9)]
        for _, (msg, _) in samples[2:]:
            msg.header = samples[1][1][0].header
        samples.append((12, _sample(12, active=True, airborne=True, height=1.0)))
    elif bad_sample == 'owner':
        samples[2][1][0].mission_id = 'another-run'
    with pytest.raises(RuntimeError, match=r'non-monotonic|no continuous|inconsistent|stale'):
        verify_execution(samples, result_delay=2.0 if bad_sample == 'late-result' else 0.0)


@pytest.mark.parametrize('problem', ['repeated', 'old', 'future', 'frame', 'unstamped'])
def test_height_must_advance_in_the_same_map_as_the_baseline(verify_execution, problem):
    samples = _flight()

    def change(odom):
        if problem == 'repeated':
            odom.header.stamp = _sample(10.5)[0].header.stamp
        elif problem in ('old', 'future'):
            odom.header.stamp.sec += 4 if problem == 'future' else -4
        elif problem == 'frame':
            odom.header.frame_id = 'mission'
        elif problem == 'unstamped':
            odom.header.stamp = _sample(0)[0].header.stamp

    with pytest.raises(RuntimeError, match=r'odometry|epoch'):
        verify_execution(samples, change_odometry=change)


@pytest.fixture
def evidence(monkeypatch):
    """Feed the real callbacks at 10 Hz. As in the adapter, a state arrives before the height of its position,
    except in the steps of height_first."""

    def run(height, *, epoch=lambda t: 0, jump=0.0, height_first=(), stalled=(), speed=1.0):
        now = [10.0]
        monkeypatch.setattr(run_mission, 'time', SimpleNamespace(monotonic=lambda: now[0]))
        state = {}

        def odometry(i):
            msg = Odometry()
            msg.header.stamp, msg.header.frame_id = rclpy.time.Time(nanoseconds=i * 10**8).to_msg(), 'map'
            msg.pose.pose.position.z = height(i / 10)
            run_mission.record_height(state, msg)

        def flight(i, **changes):
            msg, _ = _sample(i / 10, estimate_epoch=epoch(i / 10), **changes)
            if msg.estimate_epoch:
                msg.last_jump = rclpy.time.Time(nanoseconds=round(jump * 10) * 10**8).to_msg()
            run_mission.record_flight_state(state, msg)

        odometry(100)
        flight(100)
        state['evidence'] = run_mission.FlightEvidence(state, {'takeoff_m': 2.0})
        i = 100
        for tick in range(101, 130):
            now[0] = 10 + (tick / 10 - 10) / speed
            i += tick not in stalled  # after a stall the stamps go on from where they stopped
            steps = [lambda i=i: flight(i, active=True, airborne=True), lambda i=i: odometry(i)]
            for step in reversed(steps) if tick in height_first else steps:
                step()
        assert state['evidence'].error is None
        return state['evidence'].longest_s

    return run


@pytest.mark.parametrize('height_first', [(), range(200)], ids=['state first', 'height first'])
def test_the_order_of_state_and_height_does_not_matter(evidence, height_first):
    assert evidence(lambda t: 2.0 if t > 10.5 else 0.0, height_first=height_first) > 1.0


@pytest.mark.parametrize('height_first', [(), range(200)], ids=['state first', 'height first'])
@pytest.mark.parametrize('step', [-3.0, 0.0, 3.0])
def test_a_corrected_position_is_not_a_climb_and_does_not_spoil_a_flight(evidence, step, height_first):
    def change(base):
        return lambda t: base(t) + (step if t >= 11 else 0.0)

    options = {'epoch': lambda t: int(t >= 11), 'jump': 11, 'height_first': height_first}
    assert evidence(change(lambda t: 2.0 if t > 10.5 else 0.0), **options) > 1.0
    assert evidence(change(lambda t: 0.0), **options) == 0.0
    # A real climb after the correction counts, and a real descent ends the flight.
    assert evidence(change(lambda t: 2.0 if t > 11.5 else 0.0), **options) > 1.0
    assert evidence(change(lambda t: 2.0 if 10.5 < t < 11.5 else 0.0), **options) < 1.0


@pytest.mark.parametrize('speed', [0.25, 5.0])
def test_flight_duration_uses_measurement_times(evidence, speed):
    assert evidence(lambda t: 2.0 if t > 10.5 else 0.0, speed=speed) == pytest.approx(2.2)


def test_the_time_without_measurements_does_not_count(evidence):
    """PX4 measures nothing for 1.6 s. The next state arrives before its height."""
    assert evidence(lambda t: 2.0 if t > 10.2 else 0.0, stalled=range(106, 122), height_first=range(106)) < 1.0


def test_an_unknown_step_proves_nothing(evidence):
    """No height for 0.8 s around the jump. Taken as a step, the descent in that time would look like a flight."""
    assert evidence(lambda t: 2.0 if 10 < t < 10.4 else 0.0, epoch=lambda t: int(t > 10.3), jump=11.1) < 1.0


def test_baseline_waits_for_the_height_of_the_state(verify_execution):
    """The state comes first. The old height is 3 s older, or from before a jump."""
    first, late = _sample(10.1, owner=''), _sample(13.1, owner='')
    updates = [first, (late[0], None), late]
    flight = [(at, _sample(at + 4, active=True, airborne=True, height=h)) for at, (_, h) in _flight()]
    assert verify_execution(flight, flight_updates=updates, release=_sample(17)) == 0
    with pytest.raises(RuntimeError, match='baseline'):
        verify_execution(_flight(), flight_updates=[first, (late[0], None)])


def test_a_state_between_two_positions_does_not_interrupt_a_flight(verify_execution):
    """The adapter also publishes when something else changes, with the stamp of the position it has."""
    samples = _flight()
    samples[2][1][0].header = samples[1][1][0].header
    assert verify_execution(samples) == 0


@pytest.mark.parametrize(
    'baseline',
    [
        _sample(10.3, phase=VehicleState.PHASE_HANDED_OVER),
        _sample(10.3, ground=VehicleState.GROUND_UNKNOWN),
        _sample(0),
        _sample(10.2),
        _sample(10.3, height=math.nan),
    ],
)
def test_verification_refuses_unusable_baseline_before_dispatch(verify_execution, baseline):
    with pytest.raises(RuntimeError, match='grounded'):
        verify_execution(_flight(), baseline=baseline)


@pytest.mark.parametrize(
    'release', [False, _sample(11), _sample(12, owner='other'), _sample(12, ground=VehicleState.GROUND_UNKNOWN)]
)
def test_cached_release_is_insufficient_after_success(verify_execution, release):
    with pytest.raises(RuntimeError, match='missing fresh safe release'):
        verify_execution([*_flight(), (11.75, _sample(11.75))], release=release)


@pytest.mark.parametrize('code', [FlightCode.HOVERED_TOO_LONG, FlightCode.LAND_NOW])
def test_a_mission_that_did_not_end_well_is_no_success(verify_execution, code):
    with pytest.raises(RuntimeError, match=f'the mission ended with code {code}'):
        verify_execution(_flight(), release=_sample(12, last_mission_code=code))


def test_standard_mission_retains_success_output_without_verification(verify_execution, capsys):
    assert verify_execution([], verify=False) == 0
    assert capsys.readouterr().out == f'mission status=4: {RUN} landed and disarmed confirmed\n'


@pytest.mark.parametrize('ground_only', [False, True])
def test_verify_core_enables_observation_unless_declared_ground_only(monkeypatch, ground_only):
    import verify

    data = {
        'vehicle': {'cameras': {}},
        'mission': {'parameters': {'mission_timeout_s': 60}},
        'max_rtf': 0.5,
    }
    if ground_only:
        data['verification'] = {'expect_flight': False, 'reason': 'ground-only diagnostic'}
    run = Mock(
        side_effect=[
            SimpleNamespace(stdout='/flight/takeoff\n/flight/go_to\n/flight/hold\n/flight/land\n'),
            SimpleNamespace(stdout='/clock\n'),
            SimpleNamespace(returncode=0),
        ]
    )
    monkeypatch.setattr(verify.subprocess, 'run', run)
    verify.verify_core(data, verify.time.monotonic() + 2)
    assert ('--verify-flight' in run.call_args.args[0]) is not ground_only
    assert run.call_args.kwargs['timeout'] == verify.verify_mission_timeout_s(data['mission']['parameters'], 0.5)


@pytest.mark.parametrize('on_drone', [False, True])
def test_verify_core_waits_for_the_simulators_clock_only_with_a_simulator(monkeypatch, on_drone):
    import verify

    data = {'vehicle': {'cameras': {}}, 'mission': {'parameters': {'mission_timeout_s': 60}}}
    if on_drone:
        data['use_sim_time'] = False
    actions = SimpleNamespace(stdout='/flight/takeoff\n/flight/go_to\n/flight/hold\n/flight/land\n')

    def run(command, **_):
        listing = {'action': actions, 'topic': SimpleNamespace(stdout='/rosout\n')}
        return listing.get(command[1], SimpleNamespace(returncode=0))

    now = iter(range(100))
    monkeypatch.setattr(verify.subprocess, 'run', run)
    monkeypatch.setattr(verify.time, 'monotonic', lambda: next(now))
    monkeypatch.setattr(verify.time, 'sleep', lambda _: None)
    if on_drone:
        verify.verify_core(data, 5)
    else:
        with pytest.raises(SystemExit, match='unavailable'):
            verify.verify_core(data, 5)


@pytest.mark.parametrize('slow_exit', [False, True])
def test_verify_core_uses_live_topics_and_reaps_probe_on_mission_timeout(monkeypatch, slow_exit):
    import subprocess

    import verify

    data = {
        'vehicle': {'cameras': {'front': {'image_topic': '/rgb', 'info_topic': '/info', 'expected_frame': 'optical'}}},
        'mission': {'parameters': {'mission_timeout_s': 60}},
    }
    timeout = subprocess.TimeoutExpired('mission', 60)
    run = Mock(
        side_effect=[
            SimpleNamespace(stdout='/flight/takeoff\n/flight/go_to\n/flight/hold\n/flight/land\n'),
            SimpleNamespace(stdout='/clock\n/rgb\n/info\n'),
            timeout,
        ]
    )
    probe = Mock()
    probe.poll.return_value = None
    if slow_exit:
        probe.wait.side_effect = [subprocess.TimeoutExpired('probe', 5), -9]
    monkeypatch.setattr(verify.subprocess, 'run', run)
    monkeypatch.setattr(verify.subprocess, 'Popen', Mock(return_value=probe))
    with pytest.raises(subprocess.TimeoutExpired) as caught:
        verify.verify_core(data, verify.time.monotonic() + 2)
    assert caught.value is timeout
    assert run.call_args_list[0].args[0] == ['ros2', 'action', 'list']
    assert run.call_args_list[1].args[0] == ['ros2', 'topic', 'list', '--no-daemon', '--spin-time', '0.5']
    probe.terminate.assert_called_once_with()
    probe.wait.assert_any_call(timeout=5)
    if slow_exit:
        probe.kill.assert_called_once_with()
        probe.wait.assert_called_with()
    else:
        probe.kill.assert_not_called()


@pytest.mark.parametrize('failing', [None, 'camera', 'front'])
def test_verify_core_probes_every_camera_and_each_must_pass(monkeypatch, failing):
    import verify

    cameras = {
        name: {'image_topic': f'/{name}/image', 'info_topic': f'/{name}/info', 'expected_frame': f'{name}_frame'}
        for name in ('camera', 'front')
    }
    cameras['camera']['depth_topic'] = '/camera/depth'
    data = {'vehicle': {'cameras': cameras}, 'mission': {'parameters': {'mission_timeout_s': 60}}, 'max_rtf': 1.0}
    topics = ['/clock', '/camera/image', '/camera/info', '/camera/depth', '/front/image', '/front/info']
    listed = iter([topics[:-1], topics])  # the last camera appears late

    def run(command, **_):
        if command[:3] == ['ros2', 'action', 'list']:
            return SimpleNamespace(stdout='/flight/takeoff\n/flight/go_to\n/flight/hold\n/flight/land\n')
        if command[:3] == ['ros2', 'topic', 'list']:
            return SimpleNamespace(stdout='\n'.join(next(listed)))
        return SimpleNamespace(returncode=0)

    probes = []

    def probe(command):
        probes.append(command)
        code = int(command[command.index('--camera') + 1] == failing)
        return Mock(**{'wait.return_value': code, 'poll.return_value': code})

    monkeypatch.setattr(verify.subprocess, 'run', run)
    monkeypatch.setattr(verify.subprocess, 'Popen', probe)
    monkeypatch.setattr(verify.time, 'sleep', lambda _: None)
    if failing:
        with pytest.raises(SystemExit):
            verify.verify_core(data, verify.time.monotonic() + 5)
    else:
        verify.verify_core(data, verify.time.monotonic() + 5)
    assert next(listed, None) is None
    start = ['ros2', 'run', 'camera_tools', 'camera_probe', '--camera']
    assert probes == [
        [*start, 'camera', '--frame', 'camera_frame', '--seconds', '30', '--depth'],
        [*start, 'front', '--frame', 'front_frame', '--seconds', '30'],
    ]


def test_interrupt_waits_for_recovery_and_reports_outcome(monkeypatch, terminal, capsys):
    node = Mock()
    state = _fresh_state()
    client = Mock()
    client.send_goal_async.side_effect = KeyboardInterrupt
    cancel = Mock(return_value=CancelGoal.Response(return_code=CancelGoal.Response.ERROR_NONE))

    def landed(*_args):
        run_mission.record_flight_state(state, _safe_msg())
        return _terminal()

    terminal.side_effect = landed
    monkeypatch.setattr(run_mission.rclpy, 'ok', lambda: True)
    with pytest.raises(KeyboardInterrupt):
        run_mission.execute_mission(node, client, object(), {'recovery_timeout_s': 72}, state, cancel)
    assert terminal.call_args.args[2] == 72
    output = capsys.readouterr().err
    assert 'waiting' in output and '72' in output
    assert 'cancelled' in output and 'landed and disarmed confirmed' in output


def test_interrupted_before_dispatch_never_sends_goal(tmp_path, capsys):
    client = Mock()
    state = _fresh_state() | {'launcher_token': tmp_path / 'removed'}
    client.send_goal_async.side_effect = AssertionError('dispatched after interrupt')
    with pytest.raises(KeyboardInterrupt):
        run_mission.execute_mission(Mock(), client, object(), {}, state)
    client.send_goal_async.assert_not_called()
    assert 'not sent' in capsys.readouterr().err


@pytest.mark.parametrize('accepted', [False, True])
def test_removed_token_cancels_the_running_mission(monkeypatch, terminal, tmp_path, accepted):
    token = tmp_path / 'token'
    token.touch()
    handle = Mock(accepted=True)
    handle.get_result_async.return_value = Future()
    send_future = Future()
    if accepted:
        send_future.set_result(handle)
    client = Mock()
    client.send_goal_async.return_value = send_future
    cancelled = Future()
    cancelled.set_result(CancelGoal.Response(return_code=CancelGoal.Response.ERROR_NONE))
    handle.cancel_goal_async.return_value = cancelled
    cancel_by_uuid = Mock(return_value=cancelled.result())
    state = _fresh_state() | {'launcher_token': token}
    spins = []

    def spin_once(*_args, **_kwargs):
        spins.append(1)
        assert len(spins) < 20, 'the client never noticed the removed token'
        if len(spins) == 3:
            token.unlink()

    def landed(*_args):
        run_mission.record_flight_state(state, _safe_msg())
        return _terminal()

    terminal.side_effect = landed
    monkeypatch.setattr(run_mission.rclpy, 'ok', lambda: True)
    monkeypatch.setattr(run_mission.rclpy, 'spin_once', spin_once)
    with pytest.raises(KeyboardInterrupt):
        run_mission.execute_mission(Mock(), client, object(), {'mission_timeout_s': 60}, state, cancel_by_uuid)
    assert len(spins) == 3
    assert handle.cancel_goal_async.called is accepted
    assert cancel_by_uuid.called is not accepted


@pytest.mark.parametrize('ready', [False, True])
def test_main_watches_the_launcher_token(monkeypatch, tmp_path, ready):
    token = tmp_path / 'mission-token'
    token.touch()
    (tmp_path / 'scenario.json').write_text('{"max_rtf": 0.5, "mission": {"tree": "Tree", "parameters": {}}}')
    monkeypatch.setattr(run_mission, 'Path', lambda path: tmp_path / Path(path).relative_to('/run/reference'))
    monkeypatch.setattr(run_mission.sys, 'argv', ['run_mission.py', '--launcher-token', token.name])
    monkeypatch.setattr(run_mission, 'rclpy', Mock(**{'ok.return_value': True}))
    monkeypatch.setattr(run_mission, 'ActionClient', Mock())
    flight = _safe_msg('')
    flight.ground = VehicleState.GROUND_CAN_BE_PREPARED if ready else VehicleState.GROUND_UNKNOWN
    mission = SimpleNamespace(mission='Tree', state='ready')

    def subscribe(_type, topic, callback, _qos):
        callback(flight if topic == '/flight/state' else mission)

    run_mission.rclpy.create_node.return_value.create_subscription.side_effect = subscribe
    run_mission.rclpy.spin_once.side_effect = None if ready else lambda *_args, **_kwargs: token.unlink()
    execute = Mock(side_effect=KeyboardInterrupt)
    monkeypatch.setattr(run_mission, 'execute_mission', execute)
    with pytest.raises(KeyboardInterrupt):
        run_mission.main()
    if ready:
        assert execute.call_args.args[4]['launcher_token'] == token
        assert execute.call_args.kwargs == {'max_rtf': 0.5}
    else:
        execute.assert_not_called()


@pytest.mark.parametrize('dispatched', [False, True])
def test_interrupted_verify_stops_without_waiting_for_the_camera(monkeypatch, dispatched):
    import verify

    data = {
        'vehicle': {'cameras': {'front': {'image_topic': '/rgb', 'info_topic': '/info', 'expected_frame': 'optical'}}},
        'mission': {'parameters': {'mission_timeout_s': 60}},
    }
    run = Mock(
        side_effect=[
            SimpleNamespace(stdout='/flight/takeoff\n/flight/go_to\n/flight/hold\n/flight/land\n'),
            SimpleNamespace(stdout='/clock\n/rgb\n/info\n'),
            SimpleNamespace(returncode=130),
        ]
    )
    probe = Mock()
    probe.poll.return_value = None
    monkeypatch.setattr(verify, 'interrupted', Mock(side_effect=[not dispatched, True]))
    monkeypatch.setattr(verify.subprocess, 'run', run)
    monkeypatch.setattr(verify.subprocess, 'Popen', Mock(return_value=probe))
    with pytest.raises(SystemExit):
        verify.verify_core(data, verify.time.monotonic() + 2, 'mission-token')
    assert run.call_count == (3 if dispatched else 0)
    if dispatched:
        assert run.call_args.args[0][-3:] == ['--launcher-token', 'mission-token', '--verify-flight']
        probe.wait.assert_called_once_with(timeout=5)


@pytest.mark.parametrize('broken', [None, 'leg'])
def test_verify_flies_every_flight_trial_and_stops_at_the_first_that_fails(monkeypatch, broken):
    import verify

    started = []

    def start(command):
        started.append(command[-1])
        assert Path(command[-2]).name == 'record_flight.py' and Path(command[-2]).exists()
        return Mock(**{'poll.return_value': int(command[-1] == broken), 'returncode': int(command[-1] == broken)})

    listed = [SimpleNamespace(stdout='/flight/takeoff\n/flight/go_to\n/flight/hold\n/flight/land\n/clock\n')] * 2
    monkeypatch.setattr(verify.subprocess, 'run', Mock(side_effect=listed))
    monkeypatch.setattr(verify.subprocess, 'Popen', start)
    data = {'name': 'flight_report', 'vehicle': {'cameras': {}}}
    if broken is None:
        verify.verify_core(data, verify.time.monotonic() + 2)
        assert started == ['tour', 'leg', 'cancel']
        return
    with pytest.raises(SystemExit, match='flight trial leg failed'):
        verify.verify_core(data, verify.time.monotonic() + 2)
    assert started == ['tour', 'leg']


def test_an_interrupted_flight_trial_ends_with_land_now(monkeypatch):
    import verify

    trial, run = Mock(**{'poll.return_value': None}), Mock()
    monkeypatch.setattr(verify, 'interrupted', Mock(return_value=True))
    monkeypatch.setattr(verify.subprocess, 'Popen', Mock(return_value=trial))
    monkeypatch.setattr(verify.subprocess, 'run', run)
    with pytest.raises(SystemExit) as stopped:
        verify.fly_trials('mission-token')
    assert stopped.value.code == 130
    trial.terminate.assert_called_once()
    assert Path(run.call_args.args[0][-1]).name == 'land_now.py'


def test_pre_begin_abort_reconciles_without_asking_for_restart(terminal, capsys):
    node, goal = Mock(), Mock()
    terminal.return_value = SimpleNamespace(
        status=GoalStatus.STATUS_ABORTED,
        result=SimpleNamespace(return_message=RUN + ' missing server before takeoff; the mission had not begun'),
    )
    assert run_mission.reconcile_result(node, goal, _fresh_state(), 0.01)
    err = capsys.readouterr().err
    assert 'missing server before takeoff' in err
    assert 'restart' not in err


def test_aborted_mission_prints_plain_reason_without_status_code(capsys, monkeypatch):
    import json
    import sys

    def aborted_dispatch(_node, _client, _goal, _params, _state, max_rtf):
        return SimpleNamespace(
            status=GoalStatus.STATUS_ABORTED,
            result=SimpleNamespace(
                return_message=f'{RUN} outside flight limits: GoTo (flight/go_to) failed (code 105); landed and disarmed confirmed'
            ),
        )

    now = [10.0]
    monkeypatch.setattr(run_mission, 'time', SimpleNamespace(monotonic=lambda: now[0]))
    monkeypatch.setattr(sys, 'argv', ['run_mission.py'])
    data = {'mission': {'parameters': {'takeoff_m': 2.0}, 'tree': 'Test'}}
    path = Mock()
    path.return_value.read_text.return_value = json.dumps(data)
    monkeypatch.setattr(run_mission, 'Path', path)
    ros = Mock()
    monkeypatch.setattr(run_mission, 'rclpy', ros)
    client = Mock()
    client.server_is_ready.return_value = True
    monkeypatch.setattr(run_mission, 'ActionClient', Mock(return_value=client))
    node = ros.create_node.return_value
    callbacks = {}
    node.create_subscription.side_effect = lambda _t, topic, cb, _q: callbacks.update({topic: cb})

    def spin(_node, timeout_sec):
        now[0] += timeout_sec
        callbacks['/mission/state'](SimpleNamespace(mission='Test', state='ready'))
        callbacks['/flight/state'](_sample(now[0], owner='')[0])

    ros.spin_once.side_effect = spin
    monkeypatch.setattr(run_mission, 'execute_mission', Mock(side_effect=aborted_dispatch))
    assert run_mission.main() == 1
    captured = capsys.readouterr()
    assert captured.out == ''
    assert RUN in captured.err
    assert 'Mission failed' in captured.err
    assert 'GoTo (flight/go_to) failed (code 105)' in captured.err
    assert 'status=6' not in captured.err


def test_cancel_cli_prints_words_with_code(monkeypatch, capsys):
    import json
    import sys

    monkeypatch.setattr(sys, 'argv', ['run_mission.py', '--cancel'])
    path = Mock()
    path.return_value.read_text.return_value = json.dumps({'mission': {'parameters': {}, 'tree': 'Test'}})
    monkeypatch.setattr(run_mission, 'Path', path)
    ros = Mock()
    monkeypatch.setattr(run_mission, 'rclpy', ros)
    client = Mock()
    client.wait_for_service.return_value = True
    fut = Future()
    fut.set_result(CancelGoal.Response(return_code=CancelGoal.Response.ERROR_NONE))
    client.call_async.return_value = fut
    ros.create_node.return_value.create_client.return_value = client
    assert run_mission.main() == 0
    out = capsys.readouterr().out
    assert 'mission cancel accepted' in out and '(code 0)' in out


@pytest.mark.parametrize('trigger', ['server_gone', 'flight_ending_unnoticed'])
def test_killed_mission_runner_ends_quickly_with_reason_and_no_restart_warning(monkeypatch, capsys, trigger):
    now = [100.0]
    monkeypatch.setattr(run_mission, 'time', SimpleNamespace(monotonic=lambda: now[0]))
    ros = Mock()
    ros.ok.return_value = True

    def spin(_node, timeout_sec):
        now[0] += timeout_sec

    ros.spin_once.side_effect = spin
    monkeypatch.setattr(run_mission, 'rclpy', ros)

    handle = Mock(accepted=True)
    handle.get_result_async.return_value = Future()
    handle.cancel_goal_async.return_value = Future()
    send_future = Future()
    send_future.set_result(handle)
    client = Mock()
    client.send_goal_async.return_value = send_future
    client.server_is_ready.return_value = trigger != 'server_gone'
    cancel = Mock()

    if trigger == 'server_gone':
        # Pre-begin idle flight state: only client.server_is_ready() == False can trigger stop.
        flight = VehicleState(phase=VehicleState.PHASE_IDLE, ground=VehicleState.GROUND_CAN_BE_PREPARED)
        mstate = None
    else:
        flight = VehicleState(
            mission_id=RUN,
            phase=VehicleState.PHASE_LANDING,
            mission_ending=True,
            detail='land now: mission_runner has exited',
        )
        mstate = SimpleNamespace(mission_id=RUN, state='running')
    state = {'msg': flight, 'at': now[0], 'seq': 1, 'mission_state': {'msg': mstate}}

    with pytest.raises(run_mission.MissionProgramStopped) as caught:
        run_mission.execute_mission(Mock(), client, object(), {'mission_timeout_s': 60.0}, state, cancel)
    if trigger == 'flight_ending_unnoticed':
        assert 'mission_runner has exited' in str(caught.value)
    else:
        assert 'stopped unexpectedly' in str(caught.value)
    assert now[0] - 100.0 < 5.0
    handle.cancel_goal_async.assert_called_once()
    assert 'unresolved mission execution' not in capsys.readouterr().err


def test_server_discovery_glitch_while_flying_does_not_give_up(monkeypatch):
    now = [100.0]
    monkeypatch.setattr(run_mission, 'time', SimpleNamespace(monotonic=lambda: now[0]))
    ros = Mock()
    ros.ok.return_value = True

    flight = VehicleState(mission_id=RUN, phase=VehicleState.PHASE_HOLDING, detail='holding')
    state = {
        'msg': flight,
        'at': now[0],
        'seq': 1,
        'mission_state': {'msg': SimpleNamespace(mission_id=RUN, state='running')},
    }
    result_future = Future()
    expected = SimpleNamespace(
        status=GoalStatus.STATUS_SUCCEEDED,
        result=SimpleNamespace(return_message=f'{RUN} landed and disarmed confirmed'),
    )

    def spin(_node, timeout_sec):
        now[0] += timeout_sec
        state['at'] = now[0]
        if now[0] >= 104.0 and not result_future.done():
            result_future.set_result(expected)

    ros.spin_once.side_effect = spin
    monkeypatch.setattr(run_mission, 'rclpy', ros)

    handle = Mock(accepted=True)
    handle.get_result_async.return_value = result_future
    send_future = Future()
    send_future.set_result(handle)
    client = Mock()
    client.send_goal_async.return_value = send_future
    # Server disappears from discovery for 2.5 s while fresh /flight/state keeps flying normally.
    client.server_is_ready.side_effect = lambda: not (100.5 <= now[0] <= 103.0)

    got = run_mission.execute_mission(Mock(), client, object(), {'mission_timeout_s': 60.0}, state)
    assert got is expected
    handle.cancel_goal_async.assert_not_called()


def test_recovering_mission_waits_past_dead_watch_for_slow_end_mission(monkeypatch):
    now = [100.0]
    monkeypatch.setattr(run_mission, 'time', SimpleNamespace(monotonic=lambda: now[0]))
    ros = Mock()
    ros.ok.return_value = True

    flight = VehicleState(
        mission_id='',
        last_mission_id=RUN,
        phase=VehicleState.PHASE_IDLE,
        ground=VehicleState.GROUND_CAN_BE_PREPARED,
        detail='landed and disarmed',
    )
    mstate = SimpleNamespace(mission_id=RUN, state='recovering')
    state = {'msg': flight, 'at': now[0], 'seq': 1, 'mission_state': {'msg': mstate}}
    result_future = Future()
    expected = SimpleNamespace(
        status=GoalStatus.STATUS_SUCCEEDED,
        result=SimpleNamespace(return_message=f'{RUN} landed and disarmed confirmed'),
    )

    def spin(_node, timeout_sec):
        now[0] += timeout_sec
        state['at'] = now[0]
        if now[0] >= 103.5 and not result_future.done():
            result_future.set_result(expected)

    ros.spin_once.side_effect = spin
    monkeypatch.setattr(run_mission, 'rclpy', ros)

    handle = Mock(accepted=True)
    handle.get_result_async.return_value = result_future
    send_future = Future()
    send_future.set_result(handle)
    client = Mock()
    client.send_goal_async.return_value = send_future
    client.server_is_ready.return_value = True

    got = run_mission.execute_mission(Mock(), client, object(), {'mission_timeout_s': 60.0}, state)
    assert got is expected


def _vision_msgs(t_s=10.0, **overrides):
    stamp_us = round(t_s * 1e6)
    est = SimpleNamespace(
        timestamp=stamp_us,
        cs_ev_pos=True,
        cs_ev_hgt=True,
        cs_ev_vel=True,
        cs_ev_yaw=True,
        cs_gnss_pos=False,
        cs_gnss_vel=False,
        cs_gps_hgt=False,
        cs_gnss_yaw=False,
        cs_aux_gpos=False,
    )
    pos = SimpleNamespace(timestamp=stamp_us, xy_global=False, z_global=False)
    fs = SimpleNamespace(timestamp=stamp_us, global_position_invalid=True, global_position_invalid_relaxed=True)
    for key, value in overrides.items():
        for msg in (est, pos, fs):
            if hasattr(msg, key):
                setattr(msg, key, value)
    return est, pos, fs


def _flight_state_msg(t_s, *, phase=VehicleState.PHASE_MOVING, armed=True, mission_id=RUN, **extra):
    msg = VehicleState(phase=phase, armed=armed, mission_id=mission_id, **extra)
    msg.header.stamp.sec = int(t_s)
    msg.header.stamp.nanosec = round((t_s - int(t_s)) * 1e9)
    return msg


def test_vision_evidence_confirms_continuous_vision_without_gps_during_flight(capsys):
    vision = run_mission.VisionEvidence()
    for t in (10.0, 12.0, 14.0, 16.0):
        vision.observe_state(_flight_state_msg(t))
        est, pos, fs = _vision_msgs(t)
        vision.observe_estimator(est)
        vision.observe_local_position(pos)
        vision.observe_failsafe(fs)
    vision.confirm(RUN)
    assert (
        'PX4 reported vision aiding (4 estimator, 4 position, 4 failsafe samples in flight)' in capsys.readouterr().out
    )


@pytest.mark.parametrize(
    ('overrides', 'in_flight', 'match'),
    [
        ({}, False, 'invalid flight window'),
        ({'cs_ev_pos': False}, True, 'vision aiding'),
        ({'cs_ev_yaw': False}, True, 'vision aiding'),
        ({'cs_gnss_pos': True}, True, 'no GPS'),
        ({'cs_gps_hgt': True}, True, 'no GPS'),
        ({'xy_global': True}, True, 'no global position'),
        ({'z_global': True}, True, 'no global position'),
        ({'global_position_invalid': False}, True, 'no global position'),
        ({'global_position_invalid_relaxed': False}, True, 'no global position'),
    ],
)
def test_vision_evidence_rejects_gps_global_or_missing_vision(overrides, in_flight, match):
    vision = run_mission.VisionEvidence()
    for i, t in enumerate((10.0, 12.0, 14.0)):
        if in_flight:
            vision.observe_state(_flight_state_msg(t))
        est, pos, fs = _vision_msgs(t, **(overrides if i == 1 else {}))
        vision.observe_estimator(est)
        vision.observe_local_position(pos)
        vision.observe_failsafe(fs)
    with pytest.raises(RuntimeError, match=match):
        vision.confirm(RUN)


@pytest.mark.parametrize('drop', ['single', 'start', 'middle', 'end'])
def test_vision_evidence_rejects_stopped_stream(drop):
    vision = run_mission.VisionEvidence()
    for t in (10.0, 12.0, 14.0, 16.0, 18.0):
        vision.observe_state(_flight_state_msg(t))
    est_times = {
        'single': (14.0,),
        'start': (14.0, 15.0, 17.0),
        'middle': (10.5, 12.0, 16.0, 17.0),
        'end': (10.5, 12.5, 14.0),
    }[drop]
    for t in est_times:
        vision.observe_estimator(_vision_msgs(t)[0])
    for t in (10.0, 12.0, 14.0, 16.0, 18.0):
        _, pos, fs = _vision_msgs(t)
        vision.observe_local_position(pos)
        vision.observe_failsafe(fs)
    with pytest.raises(RuntimeError, match=r'estimator_status_flags: .* gap'):
        vision.confirm(RUN)


@pytest.mark.parametrize(
    ('problem', 'match'),
    [
        (None, None),
        ('gnss', 'no GPS'),
        ('gap', 'estimator_status_flags: .* gap'),
        ('global', 'no global position'),
    ],
)
def test_main_enforces_vision_check_on_vision_vehicle(monkeypatch, tmp_path, capsys, problem, match):
    from px4_flight_adapter import topics

    (tmp_path / 'scenario.json').write_text(
        '{"vehicle": {"localization": "vision"}, "mission": {"tree": "Tree", "parameters": {"takeoff_m": 2.0}}}'
    )
    monkeypatch.setattr(run_mission, 'Path', lambda path: tmp_path / Path(path).relative_to('/run/reference'))
    monkeypatch.setattr(run_mission.sys, 'argv', ['run_mission.py', '--verify-flight'])
    monkeypatch.setattr(run_mission, 'rclpy', Mock(**{'ok.return_value': True}))
    monkeypatch.setattr(run_mission, 'ActionClient', Mock())
    now = [100.0]
    monkeypatch.setattr(run_mission.time, 'monotonic', lambda: now[0])

    callbacks = {}

    def subscribe(_type, topic, callback, _qos):
        callbacks[topic] = callback

    run_mission.rclpy.create_node.return_value.create_subscription.side_effect = subscribe

    def odom(t, z):
        msg = Odometry()
        msg.header.stamp = rclpy.time.Time(seconds=t).to_msg()
        msg.header.frame_id = 'map'
        msg.pose.pose.position.z = z
        return msg

    stage = [0]

    def spin_once(*_args, **_kwargs):
        now[0] += 0.2
        if stage[0] == 0:
            callbacks['/mission/state'](SimpleNamespace(mission='Tree', state='ready'))
            callbacks['/flight/odometry'](odom(10.0, 0.0))
            callbacks['/flight/state'](
                _flight_state_msg(
                    10.0,
                    phase=VehicleState.PHASE_IDLE,
                    armed=False,
                    mission_id='',
                    ground=VehicleState.GROUND_CAN_BE_PREPARED,
                )
            )
            stage[0] = 1
        elif stage[0] == 1:
            callbacks['/flight/odometry'](odom(10.5, 0.0))
            callbacks['/flight/state'](
                _flight_state_msg(
                    10.5,
                    phase=VehicleState.PHASE_IDLE,
                    armed=False,
                    mission_id='',
                    ground=VehicleState.GROUND_CAN_BE_PREPARED,
                )
            )
            stage[0] = 2
        else:
            callbacks['/flight/state'](
                _flight_state_msg(
                    18.5,
                    phase=VehicleState.PHASE_IDLE,
                    armed=False,
                    mission_id='',
                    ground=VehicleState.GROUND_CAN_BE_PREPARED,
                    last_mission_id=RUN,
                    last_mission_code=FlightCode.OK,
                )
            )

    run_mission.rclpy.spin_once.side_effect = spin_once

    def execute(_node, _client, _goal, _params, _state, **_kwargs):
        for i, t in enumerate((11.0, 11.5, 12.0, 12.5, 13.0, 14.0, 15.0, 16.0, 17.0, 18.0)):
            now[0] += 0.5
            callbacks['/flight/odometry'](odom(t, 2.0 if t < 17.5 else 0.0))
            callbacks['/flight/state'](
                _flight_state_msg(
                    t,
                    phase=VehicleState.PHASE_LANDING if t >= 17.0 else VehicleState.PHASE_MOVING,
                    armed=True,
                    mission_id=RUN,
                    ground=VehicleState.GROUND_UNKNOWN,
                )
            )
            overrides = {}
            if problem == 'gnss' and i == 4:
                overrides['cs_gnss_pos'] = True
            if problem == 'global' and i == 4:
                overrides['xy_global'] = True
            est, pos, fs = _vision_msgs(t, **overrides)
            if topics.ESTIMATOR_STATUS_FLAGS_TOPIC in callbacks and not (problem == 'gap' and t > 13.0):
                callbacks[topics.ESTIMATOR_STATUS_FLAGS_TOPIC](est)
            if topics.VEHICLE_LOCAL_POSITION_TOPIC in callbacks:
                callbacks[topics.VEHICLE_LOCAL_POSITION_TOPIC](pos)
            if topics.FAILSAFE_FLAGS_TOPIC in callbacks:
                callbacks[topics.FAILSAFE_FLAGS_TOPIC](fs)
        return SimpleNamespace(
            status=GoalStatus.STATUS_SUCCEEDED,
            result=SimpleNamespace(return_message=f'{RUN} landed and disarmed confirmed'),
        )

    monkeypatch.setattr(run_mission, 'execute_mission', execute)

    if match is None:
        assert run_mission.main() == 0
        assert 'PX4 reported vision aiding' in capsys.readouterr().out
    else:
        with pytest.raises(RuntimeError, match=match):
            run_mission.main()


@pytest.fixture
def land(monkeypatch):
    """tools/demo land with a stand-in for the flight adapter: ``answers`` says after which wait each request is heard."""
    import land_now

    def run(answers):
        node = Mock()
        client = node.create_client.return_value
        sent, waits = [], []
        reply = land_now.LandNow.Response(accepted=True, message='landing')

        def spin(_node, _future, timeout_sec):
            waits.append(timeout_sec)
            for number, after in enumerate(answers):
                if after == len(waits):
                    sent[number].set_result(reply)

        client.call_async.side_effect = lambda _: sent.append(Future()) or sent[-1]
        monkeypatch.setattr(land_now.sys, 'argv', ['land_now'])
        for name, stand_in in {'create_node': lambda _: node, 'init': Mock(), 'shutdown': Mock()}.items():
            monkeypatch.setattr(rclpy, name, stand_in)
        monkeypatch.setattr(rclpy, 'spin_until_future_complete', spin)
        return land_now.main(), client, waits

    return run


@pytest.mark.parametrize(
    ('answers', 'asked'),
    [([1], 1), ([None, 2], 2), ([2], 2), ([3], 3)],
    ids=['at once', 'the first request got lost', 'slow', 'very slow'],
)
def test_land_hears_the_answer_to_any_of_its_requests(land, answers, asked):
    code, client, _ = land(answers)
    assert code == 0 and client.call_async.call_count == asked


def test_land_gives_up_after_three_requests_and_five_seconds(land):
    code, client, waits = land([])
    assert code == 1 and client.call_async.call_count == client.remove_pending_request.call_count == 3
    assert waits == pytest.approx([5 / 3, 5 / 2, 5.0], abs=0.1)  # nothing really waits here, so all is left each time


@pytest.mark.parametrize('broken', ['import', 'call'])
def test_land_still_asks_when_our_own_files_are_broken(land, monkeypatch, broken):
    if broken == 'import':
        monkeypatch.setitem(sys.modules, 'node_tools.service', None)
    else:
        monkeypatch.setattr('node_tools.service.RepeatableRequest.call', Mock(side_effect=NameError('oops')))
    code, client, _ = land([1])
    assert code == 0 and client.call_async.call_count == 1
