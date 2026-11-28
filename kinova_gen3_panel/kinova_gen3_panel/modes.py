"""Mode -> (controller, gains). The one place this is decided. No ROS imports."""

MODES = ("position", "soft", "medium", "stiff")

# rammp_arm_interfaces: action CONTROL_MODE_POSITION/IMPEDANCE, ImpedanceGains.PROFILE_*.
_CONTROL_MODE_POSITION = 0
_CONTROL_MODE_IMPEDANCE = 1
_GAINS = {
    "position": (_CONTROL_MODE_POSITION, 0),  # PROFILE_SESSION_DEFAULT
    "soft": (_CONTROL_MODE_IMPEDANCE, 1),  # PROFILE_SOFT
    "medium": (_CONTROL_MODE_IMPEDANCE, 2),  # PROFILE_MEDIUM
    "stiff": (_CONTROL_MODE_IMPEDANCE, 3),  # PROFILE_STIFF
}
_CONTROLLERS = {"joint": "joint_velocity", "ee": "ee_twist"}


def gains_for(mode: str) -> tuple:
    if mode not in _GAINS:
        raise ValueError(f"unknown mode {mode!r}")
    return _GAINS[mode]


def controller_for(target: str, mode: str) -> str:
    if target not in _CONTROLLERS:
        raise ValueError(f"unknown target {target!r}")
    base = _CONTROLLERS[target]
    return base if gains_for(mode)[0] == _CONTROL_MODE_POSITION else base + "_impedance"
