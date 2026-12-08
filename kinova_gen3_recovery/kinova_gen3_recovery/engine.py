"""The recovery loop: read the arm's health, show the case, run a step on tap.

Pure (no ROS): everything it touches goes through `Ports`, so the tests drive
it with a fake arm, a fake UI and a fake clock. node.py supplies the real ports.
Operator commands use the arm interfaces through the execute goal's ports.
"""

from __future__ import annotations

from enum import Enum
from typing import Callable, Protocol

from .health import (
    MOTION_STOPPED_ID,
    ArmHealth,
    Case,
    classify,
    motion_unknown_panel,
    panel_for,
    step_panel,
    still_pressing,
)

_WRITE_FAILED = "The arm's status could not be saved. Tap Done to try again."
_EARLIER_HOME = "A home move from an earlier recovery was stopped."


class Outcome(Enum):
    SUCCESS = "success"
    CANCELLED = "cancelled"


class Call(Protocol):
    """A Trigger call in flight."""

    def done(self) -> bool: ...
    def result(self) -> tuple[bool, str]: ...


class HomeCall(Call, Protocol):
    """A home move in flight. `done()` turns true once the server rejected it
    or reported its result, which a server that went away never does."""

    def accepted(self) -> bool: ...


class Ports(Protocol):
    def health(self) -> ArmHealth: ...
    def show(self, panel: dict) -> None: ...
    def cancel_panel(self) -> None: ...
    def poll_button(self) -> str | None: ...
    def clear_faults(self) -> Call: ...
    def recover_joint_limits(self) -> Call: ...
    def set_gripper(self, closed: bool) -> str: ...
    def go_home(self, *, hold_level: bool) -> HomeCall: ...
    def cancel_home(self) -> None: ...

    def unsettled_home(self) -> HomeCall | None:
        """The last home move sent, by this session or an earlier one, while
        it has not reported its end."""

    def forget_home(self) -> None:
        """The operator said the arm is still: stop tracking that move."""

    def progress(self, phase: str, pct: float, message: str) -> None: ...

    def write_arm_normal(self, cancelled: Callable[[], bool]) -> bool:
        """True once the write is confirmed. Gives up (False) as soon as
        `cancelled()` turns true, and does not start the write after that."""

    def now(self) -> float: ...
    def sleep(self, s: float) -> None: ...


class RecoveryEngine:
    """One `run()` per execute goal. Ends with SUCCESS on Done once the arm has read
    healthy for `healthy_hold_s` and system_status.arm was written normal, or
    CANCELLED when `cancelled()` turns true. Never fails on its own: a failed
    step leaves the case's panel up with "Try again", and a failed write leaves
    Done up."""

    def __init__(
        self,
        ports: Ports,
        progress_period_s: float = 10.0,
        poll_period_s: float = 0.25,
        healthy_hold_s: float = 2.0,
        step_timeout_s: float = 60.0,
        home_accept_timeout_s: float = 10.0,
        home_stop_timeout_s: float = 10.0,
    ):
        self._p = ports
        self._progress_period_s = progress_period_s
        self._poll_period_s = poll_period_s
        # Each diagnostics task publishes on its own ~1 Hz tick, so right after a
        # clear `Arm link` can read running before `Joint limits` reads the
        # joint that is out. Holding HEALTHY a couple of ticks rules that out.
        self._healthy_hold_s = healthy_hold_s
        # The driver bounds /clear_faults (10 s) and /recover_joint_limits (30 s);
        # this only catches a node that died mid-call. A home move still
        # running by then is cancelled.
        self._step_timeout_s = step_timeout_s
        # A home goal the server has not accepted by then is cancelled, and a
        # cancelled one that has not settled by then is of unknown motion.
        self._home_accept_timeout_s = home_accept_timeout_s
        self._home_stop_timeout_s = home_stop_timeout_s

    def run(self, cancelled: Callable[[], bool]) -> Outcome:
        p = self._p
        self._last_progress = (None, None)  # (time, message)
        tapped = False  # any tap this run: "Try again" from then on
        still_touching = False
        shown = None  # the panel the bridge is showing, None if none
        healthy_since = None
        notice = ""
        notice_case = None
        unsettled = None  # (call, why): a home move that never confirmed its end
        # A session can end (cancel, hibernate) with its home move still
        # stopping. Until that move reports, this session offers nothing either.
        earlier = p.unsettled_home()
        if earlier is not None:
            unsettled = (earlier, _EARLIER_HOME)
        while True:
            if cancelled():
                return self._cancel(shown)
            h = p.health()
            case = classify(h)
            if unsettled is not None:
                # Nothing else is offered meanwhile: a second command could
                # overlap a move that is still running.
                healthy_since = None
                call, why = unsettled
                if call.done():
                    unsettled = None
                    notice, notice_case = call.result()[1], case
                    continue
                panel = motion_unknown_panel(why)
                if panel != shown:
                    p.show(panel)
                    shown = panel
                self._tick("motion_unknown", panel["message"])
                button = p.poll_button()
                if button is None:
                    p.sleep(self._poll_period_s)
                    continue
                shown = None
                if button == MOTION_STOPPED_ID:
                    p.forget_home()
                    unsettled = None
                    notice = ""
                continue
            if case is Case.HEALTHY:
                if healthy_since is None:
                    healthy_since = p.now()
                if p.now() - healthy_since < self._healthy_hold_s:
                    self._tick("waiting", "Checking arm health")
                    p.sleep(self._poll_period_s)
                    continue
            else:
                healthy_since = None
            if notice_case != case:
                notice = ""
            if case is not Case.CONTACT_STOP:
                still_touching = False

            panel = panel_for(case, first=not tapped, still_touching=still_touching)
            if notice:
                panel["message"] += " " + notice
            if panel != shown:
                p.show(panel)
                shown = panel
            self._tick(case.value, panel["message"])

            button = p.poll_button()
            if button is None:
                p.sleep(self._poll_period_s)
                continue
            shown = None  # a tap ends the bridge's goal
            if button not in {item["button_id"] for item in panel["buttons"]}:
                continue
            if cancelled():
                return self._cancel(shown)
            if classify(p.health()) != case:
                healthy_since = None
                continue
            if button == "done":
                if not p.write_arm_normal(cancelled):
                    # Cancelled meanwhile: the loop's next turn ends the session.
                    notice, notice_case = _WRITE_FAILED, case
                    continue
                p.progress("done", 1.0, "the arm is healthy")
                return Outcome.SUCCESS
            if button in ("open_gripper", "close_gripper"):
                notice = p.set_gripper(closed=button == "close_gripper")
                notice_case = case
                continue
            if button in ("go_home", "go_home_level"):
                hold_level = button == "go_home_level"
                busy = dict(
                    panel,
                    message="Moving home while holding the current tool tilt."
                    if hold_level
                    else "Moving to the home preset.",
                    buttons=[],
                )
                p.show(busy)
                shown = busy
                if cancelled() or classify(p.health()) is not Case.HEALTHY:
                    healthy_since = None
                    continue
                call = p.go_home(hold_level=hold_level)
                why = self._home(call, button, busy["message"], cancelled)
                if why is None:
                    return self._cancel(busy)
                if call.done():
                    notice, notice_case = call.result()[1], case
                else:
                    unsettled = (call, why)
                healthy_since = None
                continue
            notice = ""
            tapped = True
            if case is Case.CONTACT_STOP and still_pressing(h):
                still_touching = True
                continue
            still_touching = False
            if case is Case.OUT_OF_LIMITS:
                name, shown = "recover_joint_limits", panel_for(Case.RECOVERING, False)
            else:
                name, shown = "clear_faults", step_panel()
            p.show(shown)
            if not self._step(name, cancelled):
                return self._cancel(shown)

    def _home(self, call: HomeCall, phase: str, moving: str, cancelled) -> str | None:
        """Waits for a home move, keeping the feedback flowing. Returns None on
        `cancelled()`, else why it was told to stop ("" if it was not). Every
        wait is bounded, so the call may still be pending on return: its motion
        is then unknown."""
        p = self._p
        start = p.now()
        stop_at = None
        why = ""
        try:
            while not call.done():
                if cancelled():
                    return None
                now = p.now()
                if stop_at is None:
                    if classify(p.health()) is not Case.HEALTHY:
                        why = "The home move was interrupted by a problem with the arm."
                    elif (
                        not call.accepted()
                        and now - start >= self._home_accept_timeout_s
                    ):
                        why = "The home move was not accepted in time."
                    elif now - start >= self._step_timeout_s:
                        why = "The home move did not finish in time."
                    if why:
                        p.cancel_home()
                        stop_at = now
                elif now - stop_at >= self._home_stop_timeout_s:
                    return why
                self._tick(phase, "Stopping the home move" if why else moving)
                p.sleep(self._poll_period_s)
            return why
        finally:
            # On every way out, and before the caller touches the panel: taking
            # a panel down can block for seconds, and the arm must be told to
            # stop first. Asking again, or after the move ended, does nothing.
            p.cancel_home()

    def _step(self, name: str, cancelled) -> bool:
        """Runs /<name>, keeping the feedback flowing, until it replies or times
        out (True) or `cancelled()` (False). Its success is only reported: the
        next read of the arm's health decides what comes next."""
        p = self._p
        call = getattr(p, name)()
        start = p.now()
        self._tick(name, f"calling /{name}", force=True)
        while not call.done():
            if cancelled():
                return False
            if p.now() - start >= self._step_timeout_s:
                self._tick(
                    name,
                    f"/{name}: no reply within {self._step_timeout_s:.0f} s",
                    force=True,
                )
                return True
            self._tick(name, f"calling /{name}")
            p.sleep(self._poll_period_s)
        _, message = call.result()
        self._tick(name, f"/{name}: {message}", force=True)
        return True

    def _tick(self, phase: str, message: str, force: bool = False) -> None:
        """Progress on every change of message, else every progress_period_s."""
        now = self._p.now()
        last_t, last_message = self._last_progress
        if force or message != last_message or now - last_t >= self._progress_period_s:
            self._p.progress(phase, 0.0, message)
            self._last_progress = (now, message)

    def _cancel(self, shown) -> Outcome:
        if shown is not None:
            self._p.cancel_panel()
        return Outcome.CANCELLED
