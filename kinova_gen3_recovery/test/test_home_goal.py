from types import SimpleNamespace
from unittest.mock import Mock

import pytest


def test_home_goal_always_requests_level_with_the_session_token():
    pytest.importorskip("rclpy")
    from rammp_arm_interfaces.action import GoToPreset
    from rammp_orchestrator_interfaces.action import ExecuteAction

    from kinova_gen3_recovery.node import _Ports

    client = Mock()
    request = ExecuteAction.Goal(token=list(range(16)))
    ports = _Ports(
        SimpleNamespace(home_client=client), None, SimpleNamespace(request=request)
    )

    ports.go_home()

    (goal,) = client.send_goal_async.call_args.args
    assert goal.preset_name == "home"
    assert goal.orientation_hold == GoToPreset.Goal.HOLD_LEVEL
    assert list(goal.token) == list(request.token)
