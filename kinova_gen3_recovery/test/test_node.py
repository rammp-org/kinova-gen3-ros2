"""node.py's home call and world-state write, driven with fake futures.

These need rclpy and the RAMMP interfaces to import node.py, so they are
skipped where those are missing (the host `uv run` in the README)."""

import json
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

pytest.importorskip("rclpy")

from action_msgs.msg import GoalStatus  # noqa: E402

from kinova_gen3_recovery import node as node_module  # noqa: E402
from kinova_gen3_recovery.node import ArmRecoveryNode, _HomeCall, _Ports  # noqa: E402


class FakeFuture:
    """Like rclpy's Future: callbacks added after the result run at once."""

    def __init__(self):
        self._done, self._result, self._error, self._callbacks = False, None, None, []

    def done(self):
        return self._done

    def result(self):
        if self._error is not None:
            raise self._error
        return self._result

    def add_done_callback(self, callback):
        if self._done:
            callback(self)
        else:
            self._callbacks.append(callback)

    def set(self, result=None, error=None):
        self._done, self._result, self._error = True, result, error
        for callback in self._callbacks:
            callback(self)


def goal_handle(accepted=True):
    handle = Mock(accepted=accepted)
    handle.get_result_async.return_value = FakeFuture()
    return handle


def reply(status, error_code=0, error_string=""):
    return SimpleNamespace(
        status=status,
        result=SimpleNamespace(error_code=error_code, error_string=error_string),
    )


# _HomeCall


def test_home_call_waits_for_acceptance_then_the_result():
    goal = FakeFuture()
    call = _HomeCall(goal)
    assert not call.done() and not call.accepted()
    handle = goal_handle()
    goal.set(handle)
    assert call.accepted() and not call.done()
    handle.get_result_async.return_value.set(reply(GoalStatus.STATUS_SUCCEEDED))
    assert call.done()
    assert call.result() == (True, "Home move complete.")
    handle.get_result_async.assert_called_once()


def test_home_call_rejected_is_done_and_failed():
    goal = FakeFuture()
    call = _HomeCall(goal)
    goal.set(goal_handle(accepted=False))
    assert call.done() and not call.accepted()
    assert call.result() == (False, "Home move was rejected.")


def test_home_call_never_answered_stays_pending_without_blocking():
    # The server went away: nothing here waits, the engine bounds it.
    call = _HomeCall(FakeFuture())
    call.cancel()
    assert not call.done() and not call.accepted()


def test_home_call_cancel_before_acceptance_cancels_a_late_acceptance():
    goal = FakeFuture()
    call = _HomeCall(goal)
    call.cancel()
    call.cancel()  # asking twice sends one cancel
    handle = goal_handle()
    goal.set(handle)
    handle.cancel_goal_async.assert_called_once()
    assert not call.done()  # still unknown until the result arrives
    handle.get_result_async.return_value.set(reply(GoalStatus.STATUS_CANCELED, -6))
    assert call.done()
    assert call.result() == (False, "Home move stopped.")


def test_home_call_cancel_after_acceptance_cancels_at_once():
    goal = FakeFuture()
    call = _HomeCall(goal)
    handle = goal_handle()
    goal.set(handle)
    assert not call.done()
    call.cancel()
    handle.cancel_goal_async.assert_called_once()


def test_home_call_cancel_of_a_rejected_or_finished_goal_sends_nothing():
    rejected = FakeFuture()
    call = _HomeCall(rejected)
    call.cancel()
    handle = goal_handle(accepted=False)
    rejected.set(handle)
    handle.cancel_goal_async.assert_not_called()

    finished = FakeFuture()
    call = _HomeCall(finished)
    handle = goal_handle()
    finished.set(handle)
    call.done()
    handle.get_result_async.return_value.set(reply(GoalStatus.STATUS_SUCCEEDED))
    call.cancel()
    handle.cancel_goal_async.assert_not_called()


def test_home_call_reports_the_servers_error():
    goal = FakeFuture()
    call = _HomeCall(goal)
    handle = goal_handle()
    goal.set(handle)
    call.done()
    handle.get_result_async.return_value.set(
        reply(GoalStatus.STATUS_ABORTED, -9, "halted: arm fault or connection lost")
    )
    assert call.result() == (False, "halted: arm fault or connection lost")


def test_home_call_survives_a_failed_send_and_a_failed_result():
    goal = FakeFuture()
    call = _HomeCall(goal)
    call.cancel()
    goal.set(error=RuntimeError("send failed"))
    assert call.done()
    assert call.result()[0] is False

    goal = FakeFuture()
    call = _HomeCall(goal)
    handle = goal_handle()
    goal.set(handle)
    call.done()
    handle.get_result_async.return_value.set(error=RuntimeError("lost"))
    assert call.done()
    assert call.result() == (False, "Home move did not report its result.")


# write_arm_normal


def answered(result):
    future = FakeFuture()
    future.set(result)
    return future


def world_state(snapshot='{"system_status": {"arm": {"state": "error", "since": 3}}}'):
    """A stand-in for the node: just the world-state clients and a logger."""
    get_ws, write_ws = Mock(), Mock()
    get_ws.call_async.return_value = answered(
        SimpleNamespace(snapshot_json=snapshot, version=1)
    )
    write_ws.call_async.return_value = answered(
        SimpleNamespace(success=True, new_version=2, message="")
    )
    return SimpleNamespace(
        _get_ws=get_ws, _write_ws=write_ws, get_logger=lambda: Mock()
    )


@pytest.fixture(autouse=True)
def short_timeouts(monkeypatch):
    monkeypatch.setattr(node_module, "CALL_TIMEOUT_S", 0.05)


def test_write_arm_normal_is_true_once_the_orchestrator_confirms():
    node = world_state()
    assert ArmRecoveryNode.write_arm_normal(node) is True
    (request,) = node._write_ws.call_async.call_args.args
    assert json.loads(request.updates_json) == {
        "system_status": {
            "arm": {"state": "normal", "since": 3, "error_code": "", "message": ""}
        }
    }


def test_write_arm_normal_fails_when_the_services_are_missing():
    node = world_state()
    node._write_ws.service_is_ready.return_value = False
    assert ArmRecoveryNode.write_arm_normal(node) is False
    node._write_ws.call_async.assert_not_called()


def test_write_arm_normal_fails_when_the_read_times_out():
    node = world_state()
    node._get_ws.call_async.return_value = FakeFuture()
    assert ArmRecoveryNode.write_arm_normal(node) is False
    node._write_ws.call_async.assert_not_called()


def test_write_arm_normal_fails_on_an_unreadable_snapshot():
    node = world_state(snapshot="{not json")
    assert ArmRecoveryNode.write_arm_normal(node) is False
    node._write_ws.call_async.assert_not_called()


def test_write_arm_normal_fails_when_the_write_times_out():
    node = world_state()
    node._write_ws.call_async.return_value = FakeFuture()
    assert ArmRecoveryNode.write_arm_normal(node) is False


def test_write_arm_normal_fails_when_the_write_is_refused():
    node = world_state()
    node._write_ws.call_async.return_value = answered(
        SimpleNamespace(success=False, new_version=1, message="store is read-only")
    )
    assert ArmRecoveryNode.write_arm_normal(node) is False


def test_write_arm_normal_fails_when_a_call_raises():
    node = world_state()
    failed = FakeFuture()
    failed.set(error=RuntimeError("service call failed"))
    node._write_ws.call_async.return_value = failed
    assert ArmRecoveryNode.write_arm_normal(node) is False


# write_arm_normal gives up when the session is cancelled.


@pytest.fixture
def long_timeouts(monkeypatch):
    # Far longer than the test may take: only the cancel can end the wait.
    monkeypatch.setattr(node_module, "CALL_TIMEOUT_S", 30.0)


def promptly(call):
    import time

    start = time.monotonic()
    result = call()
    assert time.monotonic() - start < 2.0
    return result


def test_write_arm_normal_stops_waiting_for_the_services_when_cancelled(long_timeouts):
    node = world_state()
    node._get_ws.service_is_ready.return_value = False
    assert (
        promptly(lambda: ArmRecoveryNode.write_arm_normal(node, lambda: True)) is False
    )
    node._get_ws.call_async.assert_not_called()


def test_write_arm_normal_stops_waiting_for_the_read_when_cancelled(long_timeouts):
    node = world_state()
    node._get_ws.call_async.return_value = FakeFuture()
    assert (
        promptly(lambda: ArmRecoveryNode.write_arm_normal(node, lambda: True)) is False
    )
    node._write_ws.call_async.assert_not_called()


def test_write_arm_normal_sends_no_write_once_cancelled(long_timeouts):
    # Cancelled between the read and the write: the session no longer owns
    # the arm's status, so nothing is written for it.
    node = world_state()
    cancelled = lambda: node._get_ws.call_async.called  # noqa: E731
    assert promptly(lambda: ArmRecoveryNode.write_arm_normal(node, cancelled)) is False
    node._write_ws.call_async.assert_not_called()


def test_write_arm_normal_stops_waiting_for_the_confirmation_when_cancelled(
    long_timeouts,
):
    node = world_state()
    node._write_ws.call_async.return_value = FakeFuture()
    cancelled = lambda: node._write_ws.call_async.called  # noqa: E731
    assert promptly(lambda: ArmRecoveryNode.write_arm_normal(node, cancelled)) is False


def test_write_arm_normal_counts_a_confirmation_that_already_arrived(long_timeouts):
    node = world_state()
    cancelled = lambda: node._write_ws.call_async.called  # noqa: E731
    assert promptly(lambda: ArmRecoveryNode.write_arm_normal(node, cancelled)) is True


# The home move is the node's, not the session's.


def session(node, token):
    from rammp_orchestrator_interfaces.action import ExecuteAction

    request = ExecuteAction.Goal(token=[token] * 16)
    return _Ports(node, None, SimpleNamespace(request=request))


def arm_node():
    client = Mock()
    client.send_goal_async.side_effect = lambda goal: FakeFuture()
    return SimpleNamespace(home_client=client, home_call=None)


def test_a_home_move_left_unresolved_is_seen_by_the_next_session():
    node = arm_node()
    assert session(node, 1).unsettled_home() is None
    first = session(node, 1)
    call = first.go_home(hold_level=False)
    first.cancel_home()  # the session was cancelled; the server has not answered

    second = session(node, 2)
    assert second.unsettled_home() is call
    # The goal is accepted after its session ended: it is still cancelled.
    handle = goal_handle()
    call._goal.set(handle)
    handle.cancel_goal_async.assert_called_once()
    assert second.unsettled_home() is call  # accepted, cancel asked, no result yet
    handle.get_result_async.return_value.set(reply(GoalStatus.STATUS_CANCELED, -6))
    assert second.unsettled_home() is None


def test_forgetting_a_home_move_keeps_its_late_acceptance_cancelled():
    node = arm_node()
    first = session(node, 1)
    call = first.go_home(hold_level=False)
    first.cancel_home()

    second = session(node, 2)
    second.forget_home()  # the operator said the arm is still
    assert second.unsettled_home() is None
    handle = goal_handle()
    call._goal.set(handle)
    handle.cancel_goal_async.assert_called_once()


def test_cancel_home_reaches_a_move_sent_by_an_earlier_session():
    node = arm_node()
    call = session(node, 1).go_home(hold_level=True)
    handle = goal_handle()
    call._goal.set(handle)
    session(node, 2).cancel_home()
    handle.cancel_goal_async.assert_called_once()
