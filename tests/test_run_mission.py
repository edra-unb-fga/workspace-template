"""Verify goal-UUID cancellation and reconciliation in tools/run_mission.py."""

import importlib.util
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import rclpy
from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from rclpy.task import Future

spec = importlib.util.spec_from_file_location(
    'run_mission', Path(__file__).resolve().parents[1] / 'tools/run_mission.py'
)
run_mission = importlib.util.module_from_spec(spec)
spec.loader.exec_module(run_mission)


RUN = 'run-12eeac55-e18f-4b2d-b7c1-9b3933093763'


def _safe_msg(owner=RUN):
    return SimpleNamespace(
        active=False,
        recovering=False,
        safe=True,
        landed=True,
        armed=False,
        fault=False,
        execution_id='',
        last_released_execution_id=owner,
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

        state = {'msg': SimpleNamespace(active=True, recovering=False, safe=False), 'seq': 1}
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

        def interrupting_wait(_node, future, _seconds):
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
        monkeypatch.setattr(run_mission, 'mission_result_timeout_s', lambda _params: 0.03)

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
                )
        finally:
            node.destroy_timer(timer)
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

        orig_wait = run_mission.wait

        def selective_interrupt_wait(n, future, seconds):
            if future is result_future:
                raise KeyboardInterrupt()
            return orig_wait(n, future, seconds)

        monkeypatch.setattr(run_mission, 'wait', selective_interrupt_wait)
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
            run_mission.execute_mission(node, client, object(), {}, state, cancel)
        assert len(sent) == 1 and any(sent[0].uuid)
        assert [call.args[1] for call in cancel.call_args_list] == sent * 2
        terminal.assert_called_once_with(node, sent[0], 0.12)
        assert ('unresolved mission execution' in capsys.readouterr().err) == (release != RUN)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_pre_begin_cancellation_requires_explicit_uuid_bound_terminal_result(terminal):
    node, goal = Mock(), Mock()
    terminal.return_value = _terminal('cancelled before BeginExecution; no reservation')
    assert run_mission.reconcile_result(node, goal, _fresh_state(), 0.01)
    terminal.assert_called_once_with(node, goal, 0.01)
    terminal.return_value.status = GoalStatus.STATUS_UNKNOWN
    assert not run_mission.reconcile_result(node, goal, _fresh_state(), 0.01)
    terminal.return_value = None
    assert not run_mission.reconcile_result(node, goal, _fresh_state(), 0.01)


@pytest.mark.parametrize(
    'failure',
    ['reservation timed out', 'action unavailable', 'takeoff rejected', 'acceptance timed out', 'dispatch interrupted'],
)
def test_failsafe_cleanup_covers_begin_and_uncertain_acceptance(monkeypatch, failure):
    import failsafe

    node, begin, action = Mock(), Mock(), Mock()
    node.create_client.return_value = begin
    begin.call_async.return_value.done.return_value = failure != 'reservation timed out'
    begin.call_async.return_value.result.return_value.accepted = True
    action.wait_for_server.return_value = failure != 'action unavailable'
    action.send_goal_async.return_value.done.return_value = failure != 'acceptance timed out'
    action.send_goal_async.return_value.result.return_value.accepted = False
    if failure == 'dispatch interrupted':
        action.send_goal_async.side_effect = RuntimeError(failure)
    monkeypatch.setattr(failsafe, 'ActionClient', Mock(return_value=action))
    monkeypatch.setattr(failsafe, 'spin_until', lambda node, done, seconds: seconds == 60 or done())
    cancel = Mock(side_effect=RuntimeError('cancel transport unavailable'))
    finish = Mock(side_effect=RuntimeError('finish transport unavailable'))
    monkeypatch.setattr(failsafe, 'cancel_goal_by_uuid', cancel)
    monkeypatch.setattr(failsafe, 'finish_reservation', finish)
    with pytest.raises((SystemExit, RuntimeError), match=failure):
        failsafe.run_test(node)
    owner = begin.call_async.call_args.args[0].execution_id
    assert owner and finish.call_args.args[1] == owner
    if failure in ('acceptance timed out', 'dispatch interrupted'):
        action.send_goal_async.assert_called_once()
        goal_uuid = action.send_goal_async.call_args.kwargs['goal_uuid']
        assert any(goal_uuid.uuid)
        cancel.assert_called_once_with(node, goal_uuid, 3.0, action='/flight/takeoff')
    else:
        cancel.assert_not_called()


def test_failsafe_begin_rejected_skips_finish_cleanup(monkeypatch, capsys):
    import failsafe

    node, begin = Mock(), Mock()
    node.create_client.return_value = begin
    begin.call_async.return_value.done.return_value = True
    begin.call_async.return_value.result.return_value.accepted = False
    begin.call_async.return_value.result.return_value.message = 'busy'
    monkeypatch.setattr(failsafe, 'spin_until', lambda node, done, seconds: seconds == 60 or done())
    cleanup = Mock()
    monkeypatch.setattr(failsafe, 'cleanup', cleanup)
    with pytest.raises(SystemExit, match='flight execution reservation rejected: busy'):
        failsafe.run_test(node)
    cleanup.assert_not_called()
    assert 'unconfirmed release' not in capsys.readouterr().err


def test_failsafe_resumes_before_cancellation_and_finish(monkeypatch):
    import failsafe

    events = []
    monkeypatch.setattr(failsafe.os, 'kill', lambda pid, sig: events.append((pid, sig)))
    monkeypatch.setattr(
        failsafe, 'cancel_goal_by_uuid', lambda node, goal, timeout, action: events.append((goal, action))
    )
    monkeypatch.setattr(
        failsafe, 'finish_reservation', lambda node, owner, state, success, deadline: events.append(owner)
    )
    failsafe.cleanup(Mock(), 54321, 'test-uuid', RUN, {}, False)
    assert events == [(54321, failsafe.signal.SIGCONT), ('test-uuid', '/flight/takeoff'), RUN]


@pytest.mark.parametrize('evidence', ['typed', 'matching', 'wrong-owner', 'stale', 'contradictory'])
def test_failsafe_finish_verifies_release_and_deadline(monkeypatch, evidence):
    from flight_interfaces.srv import FinishExecution

    import failsafe

    node = Mock()
    client = node.create_client.return_value
    reply = FinishExecution.Response(
        accepted=True,
        safe=True,
        status=(
            FinishExecution.Response.STATUS_RELEASED
            if evidence == 'typed'
            else FinishExecution.Response.STATUS_RECOVERING
        ),
    )
    client.call_async.return_value.result.return_value = reply
    now = [10.0]
    state = {'msg': _safe_msg(), 'at': 9.9}

    def spin(node, done, seconds):
        now[0] += min(0.25, seconds)
        if evidence in ('matching', 'wrong-owner'):
            state.update(msg=_safe_msg(RUN if evidence == 'matching' else 'other'), at=now[0])
        return done()

    monkeypatch.setattr(failsafe.rclpy, 'ok', lambda: True)
    monkeypatch.setattr(failsafe.time, 'monotonic', lambda: now[0])
    monkeypatch.setattr(failsafe, 'spin_until', spin)
    assert failsafe.finish_reservation(node, RUN, state, False, 11.0) == (evidence in ('typed', 'matching'))
    assert 10.0 < now[0] <= 11.0
    assert all(call.args[0].execution_id == RUN for call in client.call_async.call_args_list)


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
            response.result.return_message = RUN + ' cancelled before BeginExecution; no reservation'
            return response

        node.create_service(
            run_mission.ExecuteTree.Impl.GetResultService, '/mission/execute/_action/get_result', get_result
        )
        assert run_mission.reconcile_result(node, goal_uuid, _fresh_state(), 2.0)
        assert seen == [goal_uuid]
    finally:
        node.destroy_node()
        rclpy.shutdown()
