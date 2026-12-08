"""_Panel against a fake UI bridge: late replies, stale presses, bridge restarts.

The fake futures run their callbacks on the caller's thread, so each test steps
through one interleaving of the engine's poll and the bridge's replies.
"""

import json
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

pytest.importorskip("rclpy")

from kinova_gen3_recovery import node as node_module  # noqa: E402
from kinova_gen3_recovery.node import (  # noqa: E402
    CALL_TIMEOUT_S,
    ENGINE_ID,
    PANEL_RETRY_S,
    _Panel,
)

TOKEN = bytes(range(16))
A = {"title": "Arm", "message": "A", "buttons": [{"button_id": "recover"}]}
B = {"title": "Arm", "message": "B", "buttons": [{"button_id": "recover"}]}


class Future:
    def __init__(self):
        self._callbacks = []
        self._done = False
        self._result = None

    def add_done_callback(self, callback):
        if self._done:
            callback(self)
        else:
            self._callbacks.append(callback)

    def result(self):
        return self._result

    def resolve(self, result):
        self._done, self._result = True, result
        for callback in self._callbacks:
            callback(self)


class Goal:
    """One RequestUserInput goal as the bridge sees it."""

    def __init__(self, request):
        self.request = request
        self.panel = json.loads(json.loads(request.request_json)["panel_json"])
        self.sent = Future()
        self.result = Future()
        self.accepted = False
        self.cancels = 0

    # the bridge's side
    def accept(self):
        self.accepted = True
        self.sent.resolve(self)

    def reject(self):
        self.sent.resolve(self)

    def end(self, **result):
        self.result.resolve(
            SimpleNamespace(result=SimpleNamespace(result_json=json.dumps(result)))
        )

    # the client goal handle
    def get_result_async(self):
        return self.result

    def cancel_goal_async(self):
        self.cancels += 1


class Bridge:
    """The RequestUserInput action client."""

    def __init__(self):
        self.ready = True
        self.goals = []

    def server_is_ready(self):
        return self.ready

    def send_goal_async(self, request):
        self.goals.append(Goal(request))
        return self.goals[-1].sent


class Orchestrator:
    """The /rammp_orchestrator/acquire_ui_control client."""

    def __init__(self):
        self.ready = True
        self.calls = []

    def service_is_ready(self):
        return self.ready

    def call_async(self, request):
        self.calls.append((request, Future()))
        return self.calls[-1][1]

    def grant(self, token, accepted=True):
        self.calls[-1][1].resolve(SimpleNamespace(accepted=accepted, token=list(token)))


class Clock:
    def __init__(self):
        self.t = 100.0
        self.step = 0.0  # added on every read: lets a blocking wait run out

    def monotonic(self):
        self.t += self.step
        return self.t


@pytest.fixture
def rig(monkeypatch):
    clock = Clock()
    monkeypatch.setattr(node_module, "time", clock)
    bridge, orchestrator = Bridge(), Orchestrator()
    node = SimpleNamespace(
        restarts=0,
        ui_acquire_client=orchestrator,
        get_logger=lambda: Mock(),
    )
    node.bridge_restarts = lambda: node.restarts
    return SimpleNamespace(
        clock=clock,
        bridge=bridge,
        orchestrator=orchestrator,
        node=node,
        panel=_Panel(node, bridge, TOKEN),
    )


def test_show_opens_one_goal_and_a_press_is_handed_over_once(rig):
    rig.panel.show(A)

    (goal,) = rig.bridge.goals
    assert goal.request.engine_id == ENGINE_ID
    assert bytes(goal.request.token) == TOKEN
    assert goal.panel == A

    goal.accept()
    assert rig.panel.poll_button() is None
    goal.end(status="button", button_id="recover")
    assert rig.panel.poll_button() == "recover"
    assert rig.panel.poll_button() is None
    assert len(rig.bridge.goals) == 1  # a tap takes the panel down


def test_replacing_a_panel_waits_for_the_old_goal_to_end(rig):
    rig.panel.show(A)
    (a,) = rig.bridge.goals
    a.accept()

    rig.panel.show(B)
    assert a.cancels == 1
    assert len(rig.bridge.goals) == 1  # the bridge would reject B while A is open

    a.end(status="cancelled")
    b = rig.bridge.goals[1]
    assert b.panel == B


def test_a_submission_accepted_after_it_timed_out_is_not_orphaned(rig):
    rig.panel.show(A)
    (late,) = rig.bridge.goals

    rig.clock.t += CALL_TIMEOUT_S
    assert rig.panel.poll_button() is None
    retry = rig.bridge.goals[1]

    late.accept()  # the bridge now shows it and refuses every other goal
    retry.reject()
    assert late.cancels == 0  # still the wanted panel: kept

    late.end(status="button", button_id="recover")
    assert rig.panel.poll_button() == "recover"


def test_a_second_goal_for_the_same_panel_is_cancelled(rig):
    rig.panel.show(A)
    (late,) = rig.bridge.goals
    rig.clock.t += CALL_TIMEOUT_S
    rig.panel.poll_button()
    retry = rig.bridge.goals[1]

    retry.accept()
    late.accept()

    assert (retry.cancels, late.cancels) == (0, 1)
    late.end(status="button", button_id="recover")
    assert rig.panel.poll_button() is None  # only the goal being tracked counts


def test_a_goal_accepted_after_its_panel_was_replaced_is_cancelled(rig):
    rig.panel.show(A)
    (a,) = rig.bridge.goals
    rig.panel.show(B)
    assert len(rig.bridge.goals) == 1  # one submission at a time

    a.accept()
    assert a.cancels == 1

    a.end(status="button", button_id="recover")  # tapped before the cancel landed
    assert rig.panel.poll_button() is None  # a press on A is not a press on B

    b = rig.bridge.goals[1]
    assert b.panel == B
    b.accept()
    b.end(status="button", button_id="recover")
    assert rig.panel.poll_button() == "recover"


def test_a_goal_accepted_after_cancel_is_cancelled(rig):
    rig.panel.show(A)
    (a,) = rig.bridge.goals
    rig.clock.step = 1.0  # the submission never answers within cancel()'s wait
    rig.panel.cancel()
    rig.clock.step = 0.0

    a.accept()
    assert a.cancels == 1
    a.end(status="button", button_id="recover")
    assert rig.panel.poll_button() is None
    assert len(rig.bridge.goals) == 1


def test_a_press_not_yet_polled_is_dropped_by_the_next_show(rig):
    rig.panel.show(A)
    (a,) = rig.bridge.goals
    a.accept()
    a.end(status="button", button_id="recover")

    rig.panel.show(B)
    rig.bridge.goals[1].reject()

    assert rig.panel.poll_button() is None


def test_cancel_returns_once_the_bridge_has_ended_the_goal(rig):
    rig.panel.show(A)
    (a,) = rig.bridge.goals
    a.accept()
    a.cancel_goal_async = lambda: a.end(status="cancelled")

    rig.panel.cancel()  # would wait CALL_TIMEOUT_S of real time otherwise

    assert rig.panel.poll_button() is None
    assert len(rig.bridge.goals) == 1


def test_a_rejected_panel_is_retried_after_a_delay(rig):
    rig.panel.show(A)
    rig.bridge.goals[0].reject()

    rig.panel.poll_button()
    assert len(rig.bridge.goals) == 1

    rig.clock.t += PANEL_RETRY_S
    rig.panel.poll_button()
    assert len(rig.bridge.goals) == 2


def test_a_panel_waits_for_the_bridge_to_come_up(rig):
    rig.bridge.ready = False
    rig.panel.show(A)
    assert rig.bridge.goals == []

    rig.bridge.ready = True
    rig.clock.t += PANEL_RETRY_S
    rig.panel.poll_button()
    assert [g.panel for g in rig.bridge.goals] == [A]


def test_a_panel_the_bridge_aborted_is_put_back_up(rig):
    rig.panel.show(A)
    rig.bridge.goals[0].accept()
    rig.bridge.goals[0].end(status="aborted", reason="ui_control was reclaimed")

    assert rig.panel.poll_button() is None
    rig.clock.t += PANEL_RETRY_S
    rig.panel.poll_button()
    assert [g.panel for g in rig.bridge.goals] == [A, A]


def test_a_bridge_restart_reacquires_ui_control_and_reopens_the_panel(rig):
    rig.panel.show(A)
    (old,) = rig.bridge.goals
    old.accept()

    rig.node.restarts += 1  # the new process has neither the goal nor the grant
    assert rig.panel.poll_button() is None

    assert old.cancels == 0  # nothing to cancel on a process that is gone
    assert len(rig.bridge.goals) == 1  # the pushed token is dead: no goal yet
    ((request, _),) = rig.orchestrator.calls
    assert request.owner_id == ENGINE_ID

    fresh = bytes(reversed(TOKEN))
    rig.orchestrator.grant(fresh)
    new = rig.bridge.goals[1]
    assert new.panel == A
    assert bytes(new.request.token) == fresh

    old.end(status="button", button_id="recover")  # a reply from the dead goal
    assert rig.panel.poll_button() is None

    new.accept()
    new.end(status="button", button_id="recover")
    assert rig.panel.poll_button() == "recover"


def test_a_bridge_restart_drops_a_submission_in_flight(rig):
    rig.panel.show(A)
    (lost,) = rig.bridge.goals

    rig.node.restarts += 1
    rig.panel.poll_button()
    rig.orchestrator.grant(TOKEN)
    assert len(rig.bridge.goals) == 2  # not held up by the lost submission

    lost.accept()  # were it still alive, it must not stay open unwatched
    assert lost.cancels == 1


def test_a_refused_grant_is_asked_for_again(rig):
    rig.panel.show(A)
    rig.bridge.goals[0].accept()
    rig.node.restarts += 1
    rig.panel.poll_button()

    rig.orchestrator.grant(bytes(16), accepted=False)
    rig.panel.poll_button()
    assert len(rig.orchestrator.calls) == 1

    rig.clock.t += PANEL_RETRY_S
    rig.panel.poll_button()
    assert len(rig.orchestrator.calls) == 2
    assert len(rig.bridge.goals) == 1


def test_cancel_does_not_wait_on_a_goal_lost_to_a_bridge_restart(rig):
    rig.panel.show(A)
    rig.bridge.goals[0].accept()
    rig.node.restarts += 1

    rig.panel.cancel()  # would wait CALL_TIMEOUT_S of real time otherwise

    assert rig.orchestrator.calls == []  # no panel wanted: ui_control left alone
