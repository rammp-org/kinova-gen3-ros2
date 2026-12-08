from types import SimpleNamespace
from unittest.mock import Mock

import pytest


@pytest.mark.parametrize("hold_level", [False, True])
def test_home_goal_sends_selected_hold_with_the_session_token(hold_level):
    pytest.importorskip("rclpy")
    from rammp_arm_interfaces.action import GoToPreset
    from rammp_orchestrator_interfaces.action import ExecuteAction

    from kinova_gen3_recovery.node import _Ports

    client = Mock()
    request = ExecuteAction.Goal(token=list(range(16)))
    ports = _Ports(
        SimpleNamespace(home_client=client), None, SimpleNamespace(request=request)
    )

    ports.go_home(hold_level=hold_level)

    (goal,) = client.send_goal_async.call_args.args
    assert goal.preset_name == "home"
    assert goal.orientation_hold == (
        GoToPreset.Goal.HOLD_LEVEL if hold_level else GoToPreset.Goal.HOLD_NONE
    )
    assert list(goal.token) == list(request.token)
