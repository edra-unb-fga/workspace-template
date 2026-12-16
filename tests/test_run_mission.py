"""Verify goal-UUID cancellation and reconciliation in tools/run_mission.py."""
import importlib.util
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import rclpy
from action_msgs.srv import CancelGoal
from rclpy.task import Future

spec = importlib.util.spec_from_file_location('run_mission', Path(__file__).resolve().parents[1] / 'tools/run_mission.py')
run_mission = importlib.util.module_from_spec(spec)
spec.loader.exec_module(run_mission)


def test_send_goal_timeout_cancels_by_assigned_uuid_and_checks_safety(monkeypatch, capsys):
    rclpy.init(domain_id=175)
    node = rclpy.create_node('test_run_mission_timeout')
    try:
        sent_uuids = []

        class FakeClient:
            def send_goal_async(self, _goal, goal_uuid=None):
                sent_uuids.append(goal_uuid)
                return Future()

        monkeypatch.setattr(run_mission, 'MISSION_GOAL_ACCEPT_TIMEOUT_S', 0.05)
        cancel_calls = []

        def fake_cancel(_node, goal_uuid, timeout_s):
            cancel_calls.append((goal_uuid, timeout_s))
            return CancelGoal.Response(return_code=CancelGoal.Response.ERROR_NONE)

        state = [SimpleNamespace(active=False, recovering=False, safe=True)]
        with pytest.raises(TimeoutError):
            run_mission.execute_mission(node, FakeClient(), SimpleNamespace(), {'mission_timeout_s': 60.0}, state, cancel_by_uuid_fn=fake_cancel)
        assert len(sent_uuids) == 1 and sent_uuids[0] is not None
        assert cancel_calls == [(sent_uuids[0], run_mission.MISSION_CANCEL_TIMEOUT_S)]
        assert 'unresolved mission execution' not in capsys.readouterr().err

        # Unresolved cancel failure prints an explicit warning naming the UUID hex.
        cancel_calls.clear()

        def failed_cancel(_node, goal_uuid, timeout_s):
            cancel_calls.append((goal_uuid, timeout_s))
            return None

        state[0] = SimpleNamespace(active=True, recovering=False, safe=False)
        with pytest.raises(TimeoutError):
            run_mission.execute_mission(node, FakeClient(), SimpleNamespace(), {'mission_timeout_s': 60.0}, state, cancel_by_uuid_fn=failed_cancel)
        err = capsys.readouterr().err
        assert 'unresolved mission execution' in err
        assert bytes(sent_uuids[-1].uuid).hex() in err
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_send_goal_interrupt_cancels_by_assigned_uuid():
    rclpy.init(domain_id=176)
    node = rclpy.create_node('test_run_mission_interrupt')
    try:
        sent_uuids = []

        # Raise during wait rather than send_goal_async to test in-flight interruption.
        class PendingClient:
            def send_goal_async(self, _goal, goal_uuid=None):
                sent_uuids.append(goal_uuid)
                return Future()

        cancel_calls = []

        def fake_cancel(_node, goal_uuid, timeout_s):
            cancel_calls.append((goal_uuid, timeout_s))
            return CancelGoal.Response(return_code=CancelGoal.Response.ERROR_NONE)

        orig_wait = run_mission.wait
        try:
            def interrupting_wait(_node, _future, _seconds):
                raise KeyboardInterrupt()

            run_mission.wait = interrupting_wait
            state = [SimpleNamespace(active=False, recovering=False, safe=True)]
            with pytest.raises(KeyboardInterrupt):
                run_mission.execute_mission(node, PendingClient(), SimpleNamespace(), {'mission_timeout_s': 60.0}, state, cancel_by_uuid_fn=fake_cancel)
            assert len(sent_uuids) == 1
            assert cancel_calls == [(sent_uuids[0], run_mission.MISSION_CANCEL_TIMEOUT_S)]
        finally:
            run_mission.wait = orig_wait
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_accepted_goal_result_timeout_cancels_handle(monkeypatch):
    rclpy.init(domain_id=177)
    node = rclpy.create_node('test_run_mission_result_timeout')
    try:
        handle = Mock()
        handle.accepted = True
        handle.get_result_async.return_value = Future()
        cancel_done = Future()
        cancel_done.set_result(CancelGoal.Response(return_code=CancelGoal.Response.ERROR_NONE))
        handle.cancel_goal_async.return_value = cancel_done

        send_future = Future()
        send_future.set_result(handle)

        class AcceptedClient:
            def send_goal_async(self, _goal, goal_uuid=None):
                return send_future

        monkeypatch.setattr(run_mission, 'mission_result_timeout_s', lambda _params: 0.05)
        with pytest.raises(TimeoutError):
            run_mission.execute_mission(node, AcceptedClient(), SimpleNamespace(), {'mission_timeout_s': 60.0}, [None])
        handle.cancel_goal_async.assert_called_once()
    finally:
        node.destroy_node()
        rclpy.shutdown()
