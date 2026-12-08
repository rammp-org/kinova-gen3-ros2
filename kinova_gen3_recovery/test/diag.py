"""Fake /diagnostics statuses, shaped like the kinova node publishes them."""

OK, WARN, ERROR, STALE = 0, 1, 2, 3
PREFIX = "kinova_gen3_bringup: "


def link_running():
    return {
        "name": PREFIX + "Arm link",
        "level": OK,
        "message": "running",
        "values": {"link_state": "running", "reason": ""},
    }


def link_faulted(reason):
    return {
        "name": PREFIX + "Arm link",
        "level": ERROR,
        "message": "faulted, waiting for /clear_faults: " + reason,
        "values": {"link_state": "faulted", "reason": reason},
    }


def link_connecting():
    return {
        "name": PREFIX + "Arm link",
        "level": STALE,
        "message": "waiting for the arm at 192.168.1.10",
        "values": {"link_state": "connecting", "reason": ""},
    }


def contact_armed(residual="[0.10, 0.20, 0.30, 0.10, 0.05, 0.02, 0.01]"):
    return {
        "name": PREFIX + "Contact detection",
        "level": OK,
        "message": "armed (profile default)",
        "values": {
            "detection": "enforce",
            "phase": "armed",
            "profile": "default",
            "residual_nm": residual,
            "thresholds_nm": "[5.00, 5.00, 5.00, 4.00, 2.00, 2.00, 2.00]",
        },
    }


def contact_stopped(residual="[0.10, 0.20, 0.30, 0.10, 0.05, 0.02, 0.01]"):
    return {
        "name": PREFIX + "Contact detection",
        "level": ERROR,
        "message": "stopped on contact: joint 2, |r| = 6.10 N·m > θ = 5.00 N·m "
        "at the trip (profile now default); call /clear_faults",
        "values": {
            "detection": "enforce",
            "phase": "latched",
            "profile": "default",
            "residual_nm": residual,
            "thresholds_nm": "[5.00, 5.00, 5.00, 4.00, 2.00, 2.00, 2.00]",
        },
    }


def limits_within():
    return {
        "name": PREFIX + "Joint limits",
        "level": OK,
        "message": "within limits",
        "values": {"state": "within", "recoveries_done": "0"},
    }


def limits_unchecked():
    # The link is down, or this run's feedback has not been checked yet.
    return {
        "name": PREFIX + "Joint limits",
        "level": STALE,
        "message": "waiting for arm feedback; limits not checked",
        "values": {"state": "unchecked", "recoveries_done": "0"},
    }


def limits_out():
    return {
        "name": PREFIX + "Joint limits",
        "level": ERROR,
        "message": "joint 4 is 0.104 rad past its lower limit; call /recover_joint_limits",
        "values": {"state": "out_of_limits", "recoveries_done": "0"},
    }


def limits_recovering():
    return {
        "name": PREFIX + "Joint limits",
        "level": WARN,
        "message": "recovering: joint 4, 0.06 rad to go",
        "values": {"state": "recovering", "recoveries_done": "0"},
    }


def healthy():
    return [link_running(), contact_armed(), limits_within()]


def starting_up(task):
    """What diagnostic_updater publishes for `task` ("Arm link", ...) from the
    moment it is added until its first real update: OK, and no values."""
    return {
        "name": PREFIX + task,
        "level": OK,
        "message": "Node starting up",
        "values": {},
    }


def all_starting_up():
    return [starting_up(t) for t in ("Arm link", "Contact detection", "Joint limits")]
