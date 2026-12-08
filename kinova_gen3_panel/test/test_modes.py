import pytest

from kinova_gen3_panel.modes import MODES, controller_for, gains_for


def test_modes():
    assert MODES == ("position", "soft", "medium", "stiff")
    assert controller_for("ee", "stiff") == "ee_twist_impedance"
    assert controller_for("ee", "position") == "ee_twist"
    assert controller_for("joint", "position") == "joint_velocity"
    assert controller_for("joint", "soft") == "joint_velocity_impedance"
    assert gains_for("position") == (0, 0)
    assert gains_for("soft") == (1, 1)
    assert gains_for("medium") == (1, 2)
    assert gains_for("stiff") == (1, 3)


def test_unknown_inputs_raise():
    with pytest.raises(ValueError):
        gains_for("custom")
    with pytest.raises(ValueError):
        controller_for("ee", "custom")
    with pytest.raises(ValueError):
        controller_for("base", "soft")
