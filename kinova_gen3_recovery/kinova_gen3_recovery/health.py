"""Arm health from /diagnostics, the failure case it shows, and the panel for it.

Pure (no ROS). The kinova node publishes three diagnostics tasks this reads:
`Arm link`, `Contact detection` and `Joint limits` (docs/interface.md). A task
that has not been seen counts as "waiting for the arm", never as healthy, and
so do joint limits the driver has not checked on this run's feedback. A task
still at diagnostic_updater's "Node starting up" has not been seen either. A
link fault that was reported stays visible beside tasks that have not reported,
and so does a contact stop once the link has said whether it is running.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum

OK, WARN, ERROR, STALE = 0, 1, 2, 3

LINK, CONTACT, LIMITS = "Arm link", "Contact detection", "Joint limits"

# A value each task publishes on every real update. diagnostic_updater
# announces a task as OK "Node starting up", with no values, from the moment it
# is added until that first update: a status without its key is that
# placeholder, not a reading of the arm.
_OWN_KEY = {LINK: "link_state", CONTACT: "phase", LIMITS: "state"}

BUTTON_ID = "recover"
MOTION_STOPPED_ID = "motion_stopped"
TITLE = "Arm recovery"


@dataclass(frozen=True)
class Task:
    level: int
    message: str
    values: dict = field(default_factory=dict)


@dataclass(frozen=True)
class ArmHealth:
    link: Task | None = None
    contact: Task | None = None
    limits: Task | None = None


def _level(level) -> int:
    # diagnostic_msgs/DiagnosticStatus.level is a byte; rclpy hands it over as bytes.
    return level[0] if isinstance(level, (bytes, bytearray)) else int(level)


def _matches(name: str, task: str) -> bool:
    # The updater prefixes the node name: "kinova_gen3_bringup: Arm link".
    return name == task or name.endswith(": " + task)


def health_from_diagnostics(statuses: list[dict]) -> ArmHealth:
    """`statuses`: the latest `{name, level, message, values}` per task. A
    task whose latest status is the startup placeholder reads as not seen."""
    found = {}
    for s in statuses:
        for task in (LINK, CONTACT, LIMITS):
            if _matches(s["name"], task):
                values = dict(s.get("values", {}))
                found[task] = (
                    Task(_level(s["level"]), s["message"], values)
                    if _OWN_KEY[task] in values
                    else None
                )
    return ArmHealth(found.get(LINK), found.get(CONTACT), found.get(LIMITS))


class Case(Enum):
    # In the design's table order: the first one that is true wins.
    UNREACHABLE = "unreachable"
    CONTACT_AND_FAULT = "contact_and_fault"
    CONTACT_STOP = "contact_stop"
    ARM_FAULT = "arm_fault"
    FAULT_PERSISTS = "fault_persists"
    TAKEN_OVER = "taken_over"
    CONNECTION_DROPPED = "connection_dropped"
    NO_FEEDBACK = "no_feedback"
    OUT_OF_LIMITS = "out_of_limits"
    RECOVERING = "recovering"
    HEALTHY = "healthy"


_FAULT_REASONS = [
    ("fault persists after clear", Case.FAULT_PERSISTS),
    ("the base left low-level servoing", Case.TAKEN_OVER),
    ("connection lost", Case.CONNECTION_DROPPED),
    ("the arm reports a fault", Case.ARM_FAULT),
]


def classify(h: ArmHealth) -> Case:
    # A task that has not reported (None) is never read as healthy, but it does
    # not hide what the others did report: a contact stop and a link fault are
    # decided before anything asks for the tasks they do not depend on.
    #
    # Everything depends on the link, though. Until it has said whether it is
    # running, a latched contact stop offers no clear either: the observer may
    # be live with something pressing on the arm, or frozen, and only the
    # link's own report tells which.
    if (
        h.link is None
        or h.link.level == STALE
        or h.link.values.get("link_state") == "connecting"
    ):
        return Case.UNREACHABLE
    if h.contact is not None and h.contact.level == ERROR:
        # The contact observer only runs while the link does. With the link
        # faulted its reading is frozen at the end of the last run, so this is
        # not a contact stop whose residual can be trusted.
        return Case.CONTACT_STOP if h.link.level == OK else Case.CONTACT_AND_FAULT
    if h.link.level != OK:
        reason = h.link.values.get("reason") or h.link.message
        for prefix, case in _FAULT_REASONS:
            if prefix in reason:
                return case
        return Case.ARM_FAULT  # an unknown fault reason: /clear_faults still applies
    if h.contact is None or h.limits is None:
        return Case.UNREACHABLE
    if h.limits.level == STALE:
        # The driver has not checked the limits on this run's feedback, so the
        # task's values are the previous run's. It is STALE for as long as the
        # link is down too, which is why the link's own faults are read first.
        return Case.NO_FEEDBACK
    if h.limits.level == ERROR:
        return Case.OUT_OF_LIMITS
    if h.limits.level != OK:
        return Case.RECOVERING
    # Contact WARN (settling after a clear, observe mode, disabled) is healthy.
    return Case.HEALTHY


def _joint_list(text: str) -> list[float]:
    # contact_diagnostics writes "[0.12, -3.40, ...]" (7 values, 2 decimals).
    return [float(x) for x in text.strip().strip("[]").split(",")]


def still_pressing(h: ArmHealth) -> bool:
    """True when a live residual still reaches its threshold on some joint.
    Missing or unreadable values count as not pressing: the clear is then
    tried, and a real contact trips the stop again. So does a residual read
    while the link is not running: it is frozen, not live."""
    if h.contact is None or h.link is None or h.link.level != OK:
        return False
    try:
        r = _joint_list(h.contact.values["residual_nm"])
        theta = _joint_list(h.contact.values["thresholds_nm"])
    except (KeyError, ValueError):
        return False
    return len(r) == len(theta) and any(abs(ri) >= ti for ri, ti in zip(r, theta))


_MESSAGES = {
    Case.HEALTHY: "The arm is ready.",
    Case.UNREACHABLE: "Waiting for the arm. Check that it is switched on and connected.",
    Case.CONTACT_AND_FAULT: "The arm stopped because it touched something, and it "
    "also reports a fault, so it cannot tell whether something is still touching "
    "it. Move anything touching it out of the way and check that the red button "
    "on the arm is released first.",
    Case.CONTACT_STOP: "The arm stopped because it touched something. "
    "Move anything touching it out of the way first.",
    Case.ARM_FAULT: "The arm reported a fault and stopped.",
    Case.FAULT_PERSISTS: "The arm still reports a fault. Check that the red button on "
    "the arm is released, then tap Try again.",
    Case.TAKEN_OVER: "Another program took control of the arm, so it stopped.",
    Case.CONNECTION_DROPPED: "The connection to the arm dropped, so it stopped.",
    Case.NO_FEEDBACK: "Waiting for a reading from the arm.",
    Case.OUT_OF_LIMITS: "A joint is past its limit. The arm will move it slowly back inside.",
    Case.RECOVERING: "Moving the arm back inside its limits.",
}
_STILL_TOUCHING = (
    "Something is still touching the arm. Move it away, then tap Try again."
)
_NO_BUTTON = (Case.UNREACHABLE, Case.NO_FEEDBACK, Case.RECOVERING)


def panel_for(case: Case, first: bool, still_touching: bool = False) -> dict:
    """The InteractionPanel for `case` (rammp-UI-bridge USER_INPUT_JSON_SCHEMA §6).
    `first`: no tap yet this run ("Recover arm"; "Try again" after).
    `still_touching`: the last tap on a contact stop found it still pressed."""
    message = _STILL_TOUCHING if still_touching else _MESSAGES[case]
    buttons = []
    if case not in (*_NO_BUTTON, Case.HEALTHY):
        retry = not first or still_touching or case is Case.FAULT_PERSISTS
        label = "Try again" if retry else "Recover arm"
        buttons = [{"button_id": BUTTON_ID, "label": label, "style": "normal"}]
    if case in (Case.HEALTHY, Case.OUT_OF_LIMITS):
        commands = [
            ("open_gripper", "Open gripper"),
            ("close_gripper", "Close gripper"),
        ]
        if case is Case.HEALTHY:
            commands.extend(
                [
                    ("go_home", "GO HOME"),
                    ("go_home_level", "GO HOME LEVEL"),
                    ("done", "Done"),
                ]
            )
        buttons.extend(
            {"button_id": command, "label": label, "style": "normal"}
            for command, label in commands
        )
    return {"title": TITLE, "message": message, "buttons": buttons}


def step_panel() -> dict:
    """Shown while /clear_faults runs (a tap ends the bridge goal)."""
    return {"title": TITLE, "message": "Clearing the fault.", "buttons": []}


def motion_unknown_panel(why: str) -> dict:
    """Shown when a home move never confirmed that it ended (`why`: what was
    seen). Its only button is the operator saying the arm is still."""
    message = (
        f"{why} It did not confirm that it stopped, so the arm may still be "
        "moving. Keep clear of it, and use the emergency stop if it must stop "
        "now. When the arm is still, tap Arm has stopped."
    )
    button = {
        "button_id": MOTION_STOPPED_ID,
        "label": "Arm has stopped",
        "style": "normal",
    }
    return {"title": TITLE, "message": message, "buttons": [button]}
