"""ArmRecoveryNode's execute-goal admission: one recovery session at a time."""

import threading
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

rclpy = pytest.importorskip("rclpy")

from rclpy.action import GoalResponse  # noqa: E402
from rammp_orchestrator_interfaces.action import ExecuteAction  # noqa: E402
from rammp_orchestrator_interfaces.msg import Result  # noqa: E402
from rammp_orchestrator_interfaces.srv import Hibernate  # noqa: E402

from kinova_gen3_recovery import node as node_module  # noqa: E402
from kinova_gen3_recovery.engine import Outcome  # noqa: E402


@pytest.fixture(scope="module")
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture
def node(ros):
    node = (
        node_module.ArmRecoveryNode()
    )  # never spun: the callbacks are called directly
    yield node
    node.destroy_node()


@pytest.fixture
def engine(monkeypatch):
    """Stands in for RecoveryEngine: reports what run() saw and returns `outcome`."""
    engine = SimpleNamespace(
        outcome=Outcome.SUCCESS, cancelled=None, error=None, ports=None
    )

    class Engine:
        def __init__(self, ports):
            engine.ports = ports

        def run(self, cancelled):
            engine.cancelled = cancelled()
            if engine.error:
                raise engine.error
            return Outcome.CANCELLED if engine.cancelled else engine.outcome

    monkeypatch.setattr(node_module, "RecoveryEngine", Engine)
    return engine


def goal_handle(cancel_requested=False):
    return SimpleNamespace(
        request=ExecuteAction.Goal(action_id="recover", token=list(range(16))),
        is_cancel_requested=cancel_requested,
        succeed=Mock(),
        canceled=Mock(),
    )


def admit(node):
    return node._on_goal(ExecuteAction.Goal())


def hibernate(node):
    node._on_hibernate(Hibernate.Request(), Hibernate.Response())


def test_a_second_goal_is_rejected_before_the_first_starts_executing(node, engine):
    assert admit(node) == GoalResponse.ACCEPT
    assert admit(node) == GoalResponse.REJECT

    node._on_execute(goal_handle())
    assert admit(node) == GoalResponse.ACCEPT


def test_goals_racing_for_the_slot_admit_exactly_one(node, engine):
    barrier = threading.Barrier(16)
    responses = []

    def race():
        barrier.wait()
        responses.append(admit(node))

    threads = [threading.Thread(target=race) for _ in range(16)]
    for t in threads:
        t.start()
    for t in threads:
        t.join()

    assert responses.count(GoalResponse.ACCEPT) == 1


def test_the_slot_is_released_when_the_engine_raises(node, engine):
    engine.error = RuntimeError("boom")
    admit(node)

    with pytest.raises(RuntimeError):
        node._on_execute(goal_handle())

    assert admit(node) == GoalResponse.ACCEPT


def test_the_slot_is_released_when_closing_the_panel_raises(node, engine, monkeypatch):
    panel = Mock()
    panel.cancel.side_effect = RuntimeError("bridge client is gone")
    monkeypatch.setattr(node_module, "_Panel", lambda *args: panel)
    admit(node)

    with pytest.raises(RuntimeError):
        node._on_execute(goal_handle())

    assert admit(node) == GoalResponse.ACCEPT


def test_a_goal_cancelled_before_it_executes_releases_the_slot(node, engine):
    admit(node)
    handle = goal_handle(cancel_requested=True)

    result = node._on_execute(handle)

    assert engine.cancelled
    handle.canceled.assert_called_once()
    assert result.result.status == Result.STATUS_CANCELLED
    assert admit(node) == GoalResponse.ACCEPT


def test_hibernate_between_admission_and_execution_ends_the_session(node, engine):
    admit(node)
    hibernate(node)
    handle = goal_handle()

    result = node._on_execute(handle)

    assert engine.cancelled
    handle.succeed.assert_called_once()  # hibernated: as the reference does
    assert result.result.status == Result.STATUS_CANCELLED
    assert admit(node) == GoalResponse.ACCEPT


def test_hibernate_after_a_session_does_not_end_the_next_one(node, engine):
    hibernate(node)  # the orchestrator hibernates the engine after every attempt
    admit(node)
    handle = goal_handle()

    result = node._on_execute(handle)

    assert not engine.cancelled
    assert result.result.status == Result.STATUS_SUCCESS


def test_a_lower_ui_control_generation_counts_as_a_bridge_restart(node):
    before = node.bridge_restarts()
    for generation in (3, 4, 4, 0, 1):  # grants, then a new process, then a grant
        node._on_ui_control_status(SimpleNamespace(generation=generation))

    assert node.bridge_restarts() == before + 1


def test_an_unresolved_home_move_does_not_block_admission_but_reaches_the_session(
    node, engine
):
    # A home move the last session left unresolved: the next goal is still
    # admitted (the engine holds its commands back, not the slot).
    pending = Mock()
    pending.done.return_value = False
    node.home_call = pending

    assert admit(node) == GoalResponse.ACCEPT
    assert admit(node) == GoalResponse.REJECT
    node._on_execute(goal_handle())
    assert engine.ports.unsettled_home() is pending
    assert admit(node) == GoalResponse.ACCEPT
