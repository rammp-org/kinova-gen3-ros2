import pytest

import diag
from kinova_gen3_recovery.engine import Outcome, RecoveryEngine
from kinova_gen3_recovery.health import (
    BUTTON_ID,
    MOTION_STOPPED_ID,
    health_from_diagnostics,
)

ARM_FAULT = [
    diag.link_faulted("the arm reports a fault"),
    diag.contact_armed(),
    diag.limits_within(),
]


class FakeCall:
    """A pending Trigger call that replies after `delay` seconds of fake time."""

    def __init__(self, ports, reply, delay):
        self._ports, self._reply, self._at = ports, reply, ports.t + delay

    def done(self):
        return self._ports.t >= self._at

    def result(self):
        return self._reply


class FakeHome:
    """A home move in fake time: accepted `accept_delay` after it was sent,
    finished `delay` after that, and a cancel settles it `cancel_delay` after
    it lands (it cannot land before the goal is accepted). `None` for a delay
    means never, like a server that went away."""

    def __init__(self, ports, accept_delay=0.0, delay=1.0, cancel_delay=0.5):
        never = float("inf")
        self._ports = ports
        self._accepted_at = never if accept_delay is None else ports.t + accept_delay
        self._done_at = never if delay is None else self._accepted_at + delay
        self._cancel_delay = cancel_delay
        self._reply = (True, "Reached home.")
        self.cancelled = False

    def accepted(self):
        return self._ports.t >= self._accepted_at

    def done(self):
        return self._ports.t >= self._done_at

    def result(self):
        return self._reply

    def cancel(self):
        if self.cancelled or self.done():
            return
        self.cancelled = True
        if self._cancel_delay is not None:
            stops_at = max(self._ports.t, self._accepted_at) + self._cancel_delay
            if stops_at < self._done_at:
                self._done_at, self._reply = stops_at, (False, "Home move stopped.")


class FakePorts:
    """Fake arm + UI + clock. `statuses` is what /diagnostics reads now; the
    step handlers (`on_clear`, `on_recover`) change it like the driver would.
    `taps` buttons are pressed, one per poll, while a panel with a button is
    shown. `show_delay` / `cancel_panel_delay` make the UI slow; `on_ui` runs
    once such a UI call has taken its time. Like the node, it outlives a run:
    `home` is still there for the next session's `run()`."""

    def __init__(self, statuses, taps=0, step_delay=1.0):
        self.t = 0.0
        self.statuses = statuses
        self.ready_commands = ["done"]
        self.taps = taps
        self.step_delay = step_delay
        self.on_clear = lambda: (True, "cleared")
        self.on_recover = lambda: (True, "within limits")
        self.panel = None
        self.events = []
        self.event_times = []
        self.progress_times = []
        self.show_delay = lambda panel: 0.0
        self.cancel_panel_delay = 0.0
        self.on_ui = lambda: None
        self.make_home = lambda: FakeHome(self, delay=self.step_delay)
        self.home = None
        self.write_replies = []  # one per Done; True once it runs out
        self.write_delay = 0.0  # how long the orchestrator takes to confirm
        self.confirms_stopped = 0  # taps on "Arm has stopped"

    # Ports
    def health(self):
        return health_from_diagnostics(self.statuses)

    def _event(self, *event):
        self.events.append(event)
        self.event_times.append(self.t)

    def show(self, panel):
        self.panel = panel
        self._event("show", panel)
        self.t += self.show_delay(panel)
        self.on_ui()

    def cancel_panel(self):
        self.panel = None
        self._event("cancel")
        self.t += self.cancel_panel_delay
        self.on_ui()

    def poll_button(self):
        ids = [b["button_id"] for b in self.panel["buttons"]] if self.panel else []
        if MOTION_STOPPED_ID in ids:
            if not self.confirms_stopped:
                return None
            self.confirms_stopped -= 1
            self.panel = None
            self._event("confirm_stopped")
            return MOTION_STOPPED_ID
        if self.panel and any(b["button_id"] == "done" for b in self.panel["buttons"]):
            if self.ready_commands:
                self.panel = None
                return self.ready_commands.pop(0)
            return None
        if self.taps and self.panel and self.panel["buttons"]:
            self.taps -= 1
            self.panel = None  # a tap ends the bridge goal
            self._event("tap")
            return BUTTON_ID
        return None

    def clear_faults(self):
        self._event("clear")
        return FakeCall(self, self.on_clear(), self.step_delay)

    def recover_joint_limits(self):
        self._event("recover")
        return FakeCall(self, self.on_recover(), self.step_delay)

    def set_gripper(self, closed):
        self._event("gripper", closed)
        return "Command sent."

    def go_home(self, *, hold_level):
        self._event("home", hold_level)
        self.home = self.make_home()
        return self.home

    def cancel_home(self):
        self._event("cancel_home")
        if self.home is not None:
            self.home.cancel()

    def unsettled_home(self):
        return None if self.home is None or self.home.done() else self.home

    def forget_home(self):
        self._event("forget_home")
        self.home = None

    def progress(self, phase, pct, message):
        self.progress_times.append(self.t)

    def write_arm_normal(self, cancelled):
        self._event("normal")
        confirmed_at = self.t + self.write_delay
        while self.t < confirmed_at:
            if cancelled():
                return False
            self.t += 0.01
        return self.write_replies.pop(0) if self.write_replies else True

    def now(self):
        return self.t

    def sleep(self, s):
        assert self.t < 3600, "engine never finished"
        self.t += s

    # Helpers
    def names(self):
        return [e[0] for e in self.events]

    def steps(self):
        return [e[0] for e in self.events if e[0] in ("clear", "recover")]

    def shown(self):
        return [e[1] for e in self.events if e[0] == "show"]

    def first(self, name):
        """When `name` first happened."""
        return self.event_times[self.names().index(name)]


def run(ports, cancelled=lambda: False):
    return RecoveryEngine(ports).run(cancelled)


def becomes(ports, statuses, reply=(True, "ok")):
    def step():
        ports.statuses = statuses
        return reply

    return step


# Each row's tap does the right call.


def test_arm_fault_tap_clears_then_succeeds():
    p = FakePorts(ARM_FAULT, taps=1)
    p.on_clear = becomes(p, diag.healthy())
    assert run(p) is Outcome.SUCCESS
    assert p.steps() == ["clear"]
    assert p.names()[-1] == "normal"


def test_taken_over_tap_clears():
    p = FakePorts(
        [
            diag.link_faulted("the base left low-level servoing"),
            diag.contact_armed(),
            diag.limits_within(),
        ],
        taps=1,
    )
    p.on_clear = becomes(p, diag.healthy())
    assert run(p) is Outcome.SUCCESS
    assert p.steps() == ["clear"]


def test_connection_dropped_tap_clears():
    p = FakePorts(
        [
            diag.link_faulted("connection lost: UDP timeout"),
            diag.contact_armed(),
            diag.limits_within(),
        ],
        taps=1,
    )
    p.on_clear = becomes(p, diag.healthy())
    assert run(p) is Outcome.SUCCESS
    assert p.steps() == ["clear"]


def test_contact_stop_not_pressing_tap_clears():
    p = FakePorts(
        [diag.link_running(), diag.contact_stopped(), diag.limits_within()], taps=1
    )
    p.on_clear = becomes(p, diag.healthy())
    assert run(p) is Outcome.SUCCESS
    assert p.steps() == ["clear"]


def test_out_of_limits_tap_recovers():
    p = FakePorts(
        [diag.link_running(), diag.contact_armed(), diag.limits_out()], taps=1
    )
    p.on_recover = becomes(p, diag.healthy())
    assert run(p) is Outcome.SUCCESS
    assert p.steps() == ["recover"]


def test_recovering_shows_no_button_and_waits():
    p = FakePorts(
        [diag.link_running(), diag.contact_armed(), diag.limits_recovering()], taps=5
    )
    engine = RecoveryEngine(p)
    original_sleep = p.sleep

    def sleep(s):
        original_sleep(s)
        if p.t >= 20:
            p.statuses = diag.healthy()

    p.sleep = sleep
    assert engine.run(lambda: False) is Outcome.SUCCESS
    assert p.steps() == []
    assert p.shown()[0]["buttons"] == []
    assert p.shown()[0]["message"].startswith("Moving the arm back inside its limits")


def test_unreachable_shows_no_button_and_polls():
    p = FakePorts(
        [diag.link_connecting(), diag.contact_armed(), diag.limits_within()], taps=5
    )
    original_sleep = p.sleep

    def sleep(s):
        original_sleep(s)
        if p.t == 60:  # the link comes back, faulted
            p.statuses = ARM_FAULT

    p.sleep = sleep
    p.on_clear = becomes(p, diag.healthy())
    assert run(p) is Outcome.SUCCESS
    first = p.shown()[0]
    assert first["buttons"] == []
    assert first["message"].startswith("Waiting for the arm")
    # Once the link reads faulted the button appears and the tap clears.
    assert p.shown()[1]["buttons"][0]["label"] == "Recover arm"
    assert p.steps() == ["clear"]


# "Try again" loop.


def test_fault_persists_offers_try_again_then_clears_again():
    persists = [
        diag.link_faulted("fault persists after clear"),
        diag.contact_armed(),
        diag.limits_within(),
    ]
    p = FakePorts(ARM_FAULT, taps=2)
    replies = iter(
        [
            (persists, (False, "fault persists after clear")),
            (diag.healthy(), (True, "cleared")),
        ]
    )

    def clear():
        p.statuses, reply = next(replies)
        return reply

    p.on_clear = clear
    assert run(p) is Outcome.SUCCESS
    assert p.steps() == ["clear", "clear"]
    labels = [s["buttons"][0]["label"] for s in p.shown() if s["buttons"]]
    assert labels == ["Recover arm", "Try again", "Open gripper"]
    retry = [s for s in p.shown() if s["buttons"]][1]
    assert "Check that the red button on the arm is released" in retry["message"]


def test_failed_step_with_unchanged_case_offers_try_again():
    p = FakePorts(ARM_FAULT, taps=2)
    replies = iter([(False, "/clear_faults is not available"), (True, "cleared")])

    def clear():
        reply = next(replies)
        if reply[0]:
            p.statuses = diag.healthy()
        return reply

    p.on_clear = clear
    assert run(p) is Outcome.SUCCESS
    labels = [s["buttons"][0]["label"] for s in p.shown() if s["buttons"]]
    assert labels == ["Recover arm", "Try again", "Open gripper"]


def test_contact_stop_still_pressing_does_not_clear():
    pressing = "[0.10, 6.20, 0.30, 0.10, 0.05, 0.02, 0.01]"
    p = FakePorts(
        [diag.link_running(), diag.contact_stopped(pressing), diag.limits_within()],
        taps=2,
    )
    p.on_clear = becomes(p, diag.healthy())
    original_poll = p.poll_button

    def poll():
        button = original_poll()
        if button == BUTTON_ID:  # the hand comes off after the recovery tap
            p.statuses = [
                diag.link_running(),
                diag.contact_stopped(),
                diag.limits_within(),
            ]
        return button

    p.poll_button = poll
    assert run(p) is Outcome.SUCCESS
    touching = [
        s
        for s in p.shown()
        if s["message"].startswith("Something is still touching the arm")
    ]
    assert len(touching) == 1
    assert touching[0]["buttons"][0]["label"] == "Try again"
    assert p.steps() == ["clear"]  # only the second tap cleared


def test_clear_then_joint_out_recovers_next():
    p = FakePorts(
        [diag.link_running(), diag.contact_stopped(), diag.limits_within()], taps=2
    )
    p.on_clear = becomes(
        p, [diag.link_running(), diag.contact_armed(), diag.limits_out()]
    )
    p.on_recover = becomes(p, diag.healthy())
    assert run(p) is Outcome.SUCCESS
    assert p.steps() == ["clear", "recover"]


def test_stale_within_limits_right_after_a_clear_does_not_finish_early():
    # Right after a clear the link reads running before the Joint limits task
    # publishes its fresh ERROR; the engine must not declare success on that.
    p = FakePorts(ARM_FAULT, taps=2)
    out = [diag.link_running(), diag.contact_armed(), diag.limits_out()]

    def clear():
        p.statuses = diag.healthy()  # stale "within limits"
        p.flip_at = p.t + p.step_delay + 1.0
        return (True, "cleared")

    p.on_clear = clear
    p.on_recover = becomes(p, diag.healthy())
    p.flip_at = None
    original_sleep = p.sleep

    def sleep(s):
        original_sleep(s)
        if p.flip_at is not None and p.t >= p.flip_at:
            p.flip_at = None
            p.statuses = out

    p.sleep = sleep
    assert run(p) is Outcome.SUCCESS
    assert p.steps() == ["clear", "recover"]
    assert p.names().count("normal") == 1


# Self-clearing.


def test_self_clearing_fault_cancels_the_panel_and_succeeds():
    p = FakePorts(ARM_FAULT, taps=0)
    original_sleep = p.sleep

    def sleep(s):
        original_sleep(s)
        if p.t >= 30:
            p.statuses = diag.healthy()

    p.sleep = sleep
    assert run(p) is Outcome.SUCCESS
    assert p.steps() == []
    assert p.names()[-2:] == ["show", "normal"]


def test_healthy_at_start_offers_commands_after_hold():
    p = FakePorts(diag.healthy())
    assert run(p) is Outcome.SUCCESS
    assert p.t >= 2
    assert [b["button_id"] for b in p.shown()[0]["buttons"]] == [
        "open_gripper",
        "close_gripper",
        "go_home",
        "go_home_level",
        "done",
    ]
    assert p.names() == ["show", "normal"]


# Panel only re-sent on change.


def test_panel_is_not_resent_while_unchanged():
    p = FakePorts(ARM_FAULT, taps=0)
    original_sleep = p.sleep

    def sleep(s):
        original_sleep(s)
        if p.t >= 100:
            p.statuses = diag.healthy()

    p.sleep = sleep
    run(p)
    assert len(p.shown()) == 2  # fault then healthy


# Feedback cadence.


def test_progress_gap_never_exceeds_10_s_over_a_300_s_wait():
    p = FakePorts(ARM_FAULT, taps=0)
    original_sleep = p.sleep

    def sleep(s):
        original_sleep(s)
        if p.t >= 300:
            p.statuses = diag.healthy()

    p.sleep = sleep
    run(p)
    times = [0.0] + p.progress_times
    assert max(b - a for a, b in zip(times, times[1:])) <= 10.0
    assert p.progress_times[-1] >= 300


def test_progress_keeps_flowing_during_a_slow_step():
    p = FakePorts(
        [diag.link_running(), diag.contact_armed(), diag.limits_out()],
        taps=1,
        step_delay=30.0,
    )
    p.on_recover = becomes(p, diag.healthy())
    run(p)
    times = p.progress_times
    assert max(b - a for a, b in zip(times, times[1:])) <= 10.0


def test_a_step_that_never_replies_is_treated_as_failed():
    p = FakePorts(ARM_FAULT, taps=2, step_delay=1e9)
    calls = []

    def clear():
        calls.append(p.t)
        if len(calls) == 2:
            p.step_delay = 1.0
            p.statuses = diag.healthy()
        return (True, "cleared")

    p.on_clear = clear
    assert run(p) is Outcome.SUCCESS
    assert p.steps() == ["clear", "clear"]


# Hibernate.


def test_hibernate_returns_cancelled_and_takes_the_panel_down():
    p = FakePorts(ARM_FAULT, taps=0)
    assert run(p, cancelled=lambda: p.t >= 15) is Outcome.CANCELLED
    assert p.names()[-1] == "cancel"
    assert "normal" not in p.names()


def test_hibernate_during_a_step_returns_cancelled():
    p = FakePorts(
        [diag.link_running(), diag.contact_armed(), diag.limits_out()],
        taps=1,
        step_delay=30.0,
    )
    assert run(p, cancelled=lambda: p.t >= 5) is Outcome.CANCELLED
    assert p.steps() == ["recover"]
    assert "normal" not in p.names()


def test_operator_can_command_gripper_and_home_before_done():
    p = FakePorts(diag.healthy())
    p.ready_commands = [
        "open_gripper",
        "close_gripper",
        "go_home",
        "go_home_level",
        "done",
    ]
    assert run(p) is Outcome.SUCCESS
    commands = [e for e in p.events if e[0] in ("gripper", "home", "normal")]
    assert commands == [
        ("gripper", False),
        ("gripper", True),
        ("home", False),
        ("home", True),
        ("normal",),
    ]
    assert "Reached home." in p.shown()[-1]["message"]


def test_hibernate_during_home_requests_cancel():
    p = FakePorts(diag.healthy(), step_delay=30)
    p.ready_commands = ["go_home"]
    assert run(p, cancelled=lambda: p.t >= 5) is Outcome.CANCELLED
    assert "cancel_home" in p.names()
    assert "normal" not in p.names()


def test_operator_can_leave_ready_panel_open():
    p = FakePorts(diag.healthy())
    p.ready_commands = []
    assert run(p, cancelled=lambda: p.t >= 25) is Outcome.CANCELLED
    assert len(p.shown()) == 1
    assert "normal" not in p.names()


# A home move is told to stop before anything that can block.


def test_cancel_during_home_stops_the_arm_before_a_slow_panel_teardown():
    p = FakePorts(diag.healthy(), step_delay=30)
    p.ready_commands = ["go_home_level"]
    p.cancel_panel_delay = 10.0  # the bridge takes its time to end the panel
    assert run(p, cancelled=lambda: p.t >= 5) is Outcome.CANCELLED
    names = p.names()
    assert names.index("cancel_home") < names.index("cancel")
    assert p.first("cancel_home") <= 5.5
    assert p.home.cancelled
    assert "normal" not in names


def busy(panel):
    return not panel["buttons"] and panel["message"].startswith("Moving")


def test_fault_while_a_slow_busy_panel_opens_sends_no_home():
    p = FakePorts(diag.healthy())
    p.ready_commands = ["go_home"]
    p.show_delay = lambda panel: 20.0 if busy(panel) else 0.0

    def fault_once_busy():
        if busy(p.shown()[-1]):
            p.statuses = ARM_FAULT

    p.on_ui = fault_once_busy
    assert run(p, cancelled=lambda: p.t >= 60) is Outcome.CANCELLED
    assert "home" not in p.names()
    assert p.shown()[-1]["message"].startswith("The arm reported a fault")


def test_cancel_while_a_slow_busy_panel_opens_sends_no_home():
    p = FakePorts(diag.healthy())
    p.ready_commands = ["go_home"]
    p.show_delay = lambda panel: 20.0 if busy(panel) else 0.0
    assert run(p, cancelled=lambda: p.t >= 10) is Outcome.CANCELLED
    assert "home" not in p.names()


# A home server that goes away never leaves the engine waiting.


def unknown(panel):
    return [b["button_id"] for b in panel["buttons"]] == [MOTION_STOPPED_ID]


def test_home_never_accepted_is_cancelled_then_reads_unknown_until_confirmed():
    p = FakePorts(diag.healthy())
    p.ready_commands = ["go_home", "go_home", "done"]
    p.make_home = lambda: FakeHome(p, accept_delay=None)
    original_sleep = p.sleep

    def sleep(s):
        original_sleep(s)
        if p.t >= 120 and not p.confirms_stopped and "confirm_stopped" not in p.names():
            # The operator sees the arm is still; the server is back by then.
            p.confirms_stopped = 1
            p.make_home = lambda: FakeHome(p)

    p.sleep = sleep
    assert run(p) is Outcome.SUCCESS
    home_t0 = p.first("home")
    assert 10.0 <= p.first("cancel_home") - home_t0 <= 10.5
    asked = [(t, e[1]) for t, e in zip(p.event_times, p.events) if e[0] == "show"]
    unknown_at = next(t for t, panel in asked if unknown(panel))
    assert 20.0 <= unknown_at - home_t0 <= 20.5
    message = next(panel for _, panel in asked if unknown(panel))["message"]
    assert message.startswith("The home move was not accepted in time.")
    assert "may still be moving" in message
    # No second move, gripper command or Done until the operator confirmed.
    names = p.names()
    confirmed = names.index("confirm_stopped")
    assert [n for n in names[:confirmed] if n in ("home", "gripper", "normal")] == [
        "home"
    ]
    assert names[confirmed:].count("home") == 1
    assert names[-1] == "normal"


def test_late_acceptance_after_the_accept_timeout_is_cancelled_and_settles():
    p = FakePorts(diag.healthy())
    p.ready_commands = ["go_home", "done"]
    p.make_home = lambda: FakeHome(p, accept_delay=15.0, delay=30.0)
    assert run(p) is Outcome.SUCCESS
    assert p.home.cancelled
    assert p.first("cancel_home") - p.first("home") <= 10.5  # before it was accepted
    assert not any(unknown(panel) for panel in p.shown())
    assert "Home move stopped." in p.shown()[-1]["message"]
    assert p.names().count("home") == 1


def test_home_server_disappearing_mid_move_reads_unknown_and_stays_cancellable():
    p = FakePorts(diag.healthy())
    p.ready_commands = ["go_home", "go_home", "done"]
    p.make_home = lambda: FakeHome(p, delay=None, cancel_delay=None)
    assert run(p, cancelled=lambda: p.t >= 600) is Outcome.CANCELLED
    home_t0 = p.first("home")
    assert 60.0 <= p.first("cancel_home") - home_t0 <= 60.5
    last = p.shown()[-1]
    assert unknown(last)
    assert last["message"].startswith("The home move did not finish in time.")
    assert p.names().count("home") == 1
    assert "normal" not in p.names()
    assert p.names()[-1] == "cancel"
    times = p.progress_times
    assert max(b - a for a, b in zip(times, times[1:])) <= 10.0


def test_unknown_motion_clears_itself_when_the_move_settles_late():
    p = FakePorts(diag.healthy())
    p.ready_commands = ["go_home", "done"]
    p.make_home = lambda: FakeHome(p, accept_delay=40.0, delay=30.0)
    assert run(p) is Outcome.SUCCESS
    assert any(unknown(panel) for panel in p.shown())
    assert "confirm_stopped" not in p.names()
    assert "Home move stopped." in p.shown()[-1]["message"]
    assert p.names().count("home") == 1


def test_fault_during_home_cancels_it_then_shows_the_fault():
    p = FakePorts(diag.healthy(), step_delay=30)
    p.ready_commands = ["go_home"]
    original_sleep = p.sleep

    def sleep(s):
        original_sleep(s)
        if p.t >= 8:
            p.statuses = ARM_FAULT

    p.sleep = sleep
    assert run(p, cancelled=lambda: p.t >= 40) is Outcome.CANCELLED
    assert p.first("cancel_home") <= 8.5
    assert not any(unknown(panel) for panel in p.shown())
    assert p.shown()[-1]["buttons"][0]["label"] == "Recover arm"


def test_fault_during_home_that_never_confirms_stopping_reads_unknown_first():
    p = FakePorts(diag.healthy())
    p.ready_commands = ["go_home"]
    p.make_home = lambda: FakeHome(p, delay=None, cancel_delay=None)
    original_sleep = p.sleep

    def sleep(s):
        original_sleep(s)
        if p.t >= 8:
            p.statuses = ARM_FAULT
        if p.t >= 40:
            p.confirms_stopped = 1

    p.sleep = sleep
    assert run(p, cancelled=lambda: p.t >= 60) is Outcome.CANCELLED
    panels = [panel for panel in p.shown() if panel["buttons"]]
    assert unknown(panels[1])
    assert panels[1]["message"].startswith("The home move was interrupted")
    assert panels[2]["buttons"][0]["label"] == "Recover arm"
    assert p.steps() == []


# Done needs the world state written.


def test_done_with_a_failed_write_keeps_the_panel_and_retries():
    p = FakePorts(diag.healthy())
    p.ready_commands = ["done", "done"]
    p.write_replies = [False, True]
    assert run(p) is Outcome.SUCCESS
    assert p.names().count("normal") == 2
    retry = p.shown()[-1]
    assert "done" in [b["button_id"] for b in retry["buttons"]]
    assert "could not be saved" in retry["message"]


def test_done_never_succeeds_while_the_write_keeps_failing():
    p = FakePorts(diag.healthy())
    p.ready_commands = ["done"] * 3
    p.write_replies = [False] * 3
    assert run(p, cancelled=lambda: p.t >= 30) is Outcome.CANCELLED
    assert p.names().count("normal") == 3
    assert "done" in [b["button_id"] for b in p.shown()[-1]["buttons"]]


# A contact stop together with a fault: the residual is frozen, not live.

FROZEN = "[0.10, 6.20, 0.30, 0.10, 0.05, 0.02, 0.01]"  # over its threshold


def test_contact_stop_with_a_fault_clears_on_tap_despite_the_frozen_residual():
    p = FakePorts(
        [
            diag.link_faulted("the arm reports a fault"),
            diag.contact_stopped(FROZEN),
            diag.limits_within(),
        ],
        taps=1,
    )
    p.on_clear = becomes(p, diag.healthy())
    assert run(p) is Outcome.SUCCESS
    assert p.steps() == ["clear"]
    first = p.shown()[0]
    assert "touched something" in first["message"]
    assert "red button on the arm is released" in first["message"]
    assert first["buttons"][0]["label"] == "Recover arm"
    assert not any("Something is still" in panel["message"] for panel in p.shown())


def test_contact_stop_with_a_fault_then_the_usual_contact_and_estop_handling():
    p = FakePorts(
        [
            diag.link_faulted("the arm reports a fault"),
            diag.contact_stopped(FROZEN),
            diag.limits_within(),
        ],
        taps=4,
    )
    live_stop = [diag.link_running(), diag.contact_stopped(), diag.limits_within()]
    replies = iter(
        [
            # The red button is still pressed: nothing ran, the residual stays frozen.
            (
                [
                    diag.link_faulted("fault persists after clear"),
                    diag.contact_stopped(FROZEN),
                    diag.limits_within(),
                ],
                (False, "contact stop cleared; fault persists after clear"),
            ),
            # Released: the arm runs again and trips on what still presses on it.
            (
                [
                    diag.link_running(),
                    diag.contact_stopped(FROZEN),
                    diag.limits_within(),
                ],
                (True, "contact stop cleared; running"),
            ),
            (diag.healthy(), (True, "contact stop cleared")),
        ]
    )

    def clear():
        p.statuses, reply = next(replies)
        return reply

    p.on_clear = clear
    original_poll = p.poll_button
    taps = []

    def poll():
        button = original_poll()
        if button == BUTTON_ID:
            taps.append(p.t)
            if len(taps) == 3:  # the hand comes off after the refused tap
                p.statuses = live_stop
        return button

    p.poll_button = poll
    assert run(p) is Outcome.SUCCESS
    # Tap 3 found a live residual over its threshold and did not clear.
    assert p.steps() == ["clear", "clear", "clear"]
    with_button = [panel for panel in p.shown() if panel["buttons"]]
    assert [panel["buttons"][0]["label"] for panel in with_button[:4]] == [
        "Recover arm",
        "Try again",
        "Try again",
        "Try again",
    ]
    assert "red button on the arm is released" in with_button[1]["message"]
    assert with_button[2]["message"].startswith("The arm stopped because it touched")
    assert with_button[3]["message"].startswith("Something is still touching the arm")


# A home move outlives the session that sent it.


def commands(p):
    return [n for n in p.names() if n in ("home", "gripper", "normal", "clear")]


def session_cancelled_mid_home(p, at=5.0):
    """Session 1: GO HOME, then hibernated `at` seconds in. Returns the move."""
    p.ready_commands = ["go_home"]
    assert run(p, cancelled=lambda: p.t >= at) is Outcome.CANCELLED
    assert p.home.cancelled  # asked to stop as the session ended
    p.events.clear()
    p.event_times.clear()
    return p.home


def test_home_unresolved_when_its_session_ended_gates_the_next_session():
    p = FakePorts(diag.healthy())
    p.make_home = lambda: FakeHome(p, delay=None, cancel_delay=None)  # server gone
    first = session_cancelled_mid_home(p)

    p.ready_commands = ["open_gripper", "go_home_level", "done"]
    p.make_home = lambda: FakeHome(p)
    original_sleep = p.sleep

    def sleep(s):
        original_sleep(s)
        if p.t >= 60 and "confirm_stopped" not in p.names():
            p.confirms_stopped = 1

    p.sleep = sleep
    assert run(p) is Outcome.SUCCESS
    opening = p.shown()[0]
    assert unknown(opening)
    assert opening["message"].startswith("A home move from an earlier recovery")
    assert "may still be moving" in opening["message"]
    # Nothing was commanded, and Done was not offered, until the operator
    # said the arm was still.
    names = p.names()
    confirmed = names.index("confirm_stopped")
    assert commands(p) == ["gripper", "home", "normal"]
    assert not any(n in ("gripper", "home", "normal") for n in names[:confirmed])
    assert p.first("gripper") >= 60
    assert not first.done()  # it never did report; the operator reconciled it
    assert p.home is not first


def test_next_session_clears_itself_when_the_earlier_home_settles():
    p = FakePorts(diag.healthy())
    p.make_home = lambda: FakeHome(p, delay=None, cancel_delay=20.0)  # slow to stop
    session_cancelled_mid_home(p)
    started = p.t

    p.ready_commands = ["go_home", "done"]
    p.make_home = lambda: FakeHome(p)
    assert run(p) is Outcome.SUCCESS
    assert unknown(p.shown()[0])
    assert "confirm_stopped" not in p.names()
    assert p.first("home") - started >= 19.0  # not before the first one ended
    assert any("Home move stopped." in panel["message"] for panel in p.shown())
    assert commands(p) == ["home", "normal"]


def test_next_session_is_untouched_once_the_earlier_home_has_settled():
    p = FakePorts(diag.healthy())
    p.make_home = lambda: FakeHome(p, delay=30.0, cancel_delay=0.5)
    session_cancelled_mid_home(p)
    p.t += 1.0  # the cancel has landed by the time the next session starts

    p.ready_commands = ["go_home", "done"]
    assert run(p) is Outcome.SUCCESS
    assert not any(unknown(panel) for panel in p.shown())
    assert commands(p) == ["home", "normal"]


def test_hibernate_while_motion_is_unknown_keeps_it_unknown_next_session():
    p = FakePorts(diag.healthy())
    p.ready_commands = ["go_home"]
    p.make_home = lambda: FakeHome(p, delay=None, cancel_delay=None)
    assert run(p, cancelled=lambda: p.t >= 100) is Outcome.CANCELLED
    assert unknown(p.shown()[-1])
    p.events.clear()
    p.event_times.clear()

    p.ready_commands = ["go_home", "done"]
    assert run(p, cancelled=lambda: p.t >= 200) is Outcome.CANCELLED
    assert [unknown(panel) for panel in p.shown()] == [True]
    assert commands(p) == []


def test_operator_confirmation_is_not_asked_again_by_the_next_session():
    p = FakePorts(diag.healthy())
    p.ready_commands = ["go_home", "done"]
    p.make_home = lambda: FakeHome(p, delay=None, cancel_delay=None)
    p.confirms_stopped = 1
    assert run(p) is Outcome.SUCCESS
    assert "forget_home" in p.names()
    p.events.clear()
    p.event_times.clear()

    p.ready_commands = ["done"]
    assert run(p) is Outcome.SUCCESS
    assert not any(unknown(panel) for panel in p.shown())


# Done while the orchestrator is slow to confirm.


def test_done_gives_the_session_back_when_cancelled_before_the_write_confirms():
    p = FakePorts(diag.healthy())
    p.ready_commands = ["done"]
    p.write_delay = 30.0
    assert run(p, cancelled=lambda: p.t >= 5) is Outcome.CANCELLED
    assert p.t <= 5.5  # not held for the rest of the write
    assert p.names().count("normal") == 1


def test_done_whose_write_was_confirmed_succeeds_even_if_cancelled_meanwhile():
    p = FakePorts(diag.healthy())
    p.ready_commands = ["done"]
    assert run(p, cancelled=lambda: "normal" in p.names()) is Outcome.SUCCESS


# Joint limits the driver has not checked on this run's feedback.

FAULT_UNCHECKED = [
    diag.link_faulted("the arm reports a fault"),
    diag.contact_armed(),
    diag.limits_unchecked(),
]
RUNNING_UNCHECKED = [diag.link_running(), diag.contact_armed(), diag.limits_unchecked()]


def test_a_fault_with_unchecked_limits_still_offers_the_clear():
    p = FakePorts(FAULT_UNCHECKED, taps=1)
    p.on_clear = becomes(p, diag.healthy())
    assert run(p) is Outcome.SUCCESS
    assert p.shown()[0]["message"].startswith("The arm reported a fault")
    assert p.shown()[0]["buttons"][0]["label"] == "Recover arm"
    assert p.steps() == ["clear"]


def test_unchecked_limits_after_a_clear_wait_and_never_read_healthy():
    # The clear worked and the link runs, but the limits task still carries
    # the last run's "within": no Done until the driver has checked this run.
    p = FakePorts(FAULT_UNCHECKED, taps=1)
    p.on_clear = becomes(p, RUNNING_UNCHECKED)
    assert run(p, cancelled=lambda: p.t >= 120) is Outcome.CANCELLED
    last = p.shown()[-1]
    assert last["buttons"] == []
    assert last["message"].startswith("Waiting for a reading from the arm")
    assert not any(
        "done" in [b["button_id"] for b in panel["buttons"]] for panel in p.shown()
    )
    assert "normal" not in p.names()
    assert p.steps() == ["clear"]


def test_unchecked_limits_after_a_clear_then_the_check_finds_a_joint_out():
    p = FakePorts(FAULT_UNCHECKED, taps=2)
    checked_at = []

    def clear():
        p.statuses = RUNNING_UNCHECKED
        checked_at.append(p.t + p.step_delay + 5.0)
        return (True, "running")

    p.on_clear = clear
    p.on_recover = becomes(p, diag.healthy())
    original_sleep = p.sleep

    def sleep(s):
        original_sleep(s)
        if checked_at and p.t >= checked_at[0]:
            checked_at.clear()
            p.statuses = [diag.link_running(), diag.contact_armed(), diag.limits_out()]

    p.sleep = sleep
    assert run(p) is Outcome.SUCCESS
    assert p.steps() == ["clear", "recover"]
    messages = [panel["message"] for panel in p.shown()]
    waiting = next(
        i for i, m in enumerate(messages) if m.startswith("Waiting for a reading")
    )
    out = next(i for i, m in enumerate(messages) if m.startswith("A joint is past"))
    assert waiting < out
    assert p.names().count("normal") == 1


def test_unchecked_limits_at_the_start_wait_then_offer_the_commands():
    p = FakePorts(RUNNING_UNCHECKED)
    original_sleep = p.sleep

    def sleep(s):
        original_sleep(s)
        if p.t >= 10:
            p.statuses = diag.healthy()

    p.sleep = sleep
    assert run(p) is Outcome.SUCCESS
    assert p.shown()[0]["buttons"] == []
    assert p.first("normal") >= 12.0  # the healthy hold starts at the check


# diagnostic_updater's "Node starting up" placeholders: OK, with no values.


def placeholders_for(statuses, *tasks):
    kept = [s for s in statuses if not any(s["name"].endswith(t) for t in tasks)]
    return kept + [diag.starting_up(t) for t in tasks]


def offered_done(p):
    return any(
        "done" in [b["button_id"] for b in panel["buttons"]] for panel in p.shown()
    )


def test_startup_placeholders_never_offer_done_however_long_they_last():
    # Well past the 2 s healthy hold: nothing here is a reading of the arm.
    p = FakePorts(diag.all_starting_up())
    assert run(p, cancelled=lambda: p.t >= 30) is Outcome.CANCELLED
    assert not offered_done(p)
    assert "normal" not in p.names()
    assert [panel["buttons"] for panel in p.shown()] == [[]]
    assert p.shown()[0]["message"].startswith("Waiting for the arm")


@pytest.mark.parametrize(
    "tasks",
    [
        ["Arm link"],
        ["Contact detection"],
        ["Joint limits"],
        ["Arm link", "Contact detection"],
        ["Arm link", "Joint limits"],
        ["Contact detection", "Joint limits"],
    ],
)
def test_a_placeholder_beside_real_healthy_tasks_never_offers_done(tasks):
    p = FakePorts(placeholders_for(diag.healthy(), *tasks))
    assert run(p, cancelled=lambda: p.t >= 30) is Outcome.CANCELLED
    assert not offered_done(p)
    assert "normal" not in p.names()
    assert commands(p) == []


def test_done_is_offered_only_once_every_task_has_really_reported():
    p = FakePorts(diag.all_starting_up())
    stages = [
        (5.0, placeholders_for(diag.healthy(), "Contact detection", "Joint limits")),
        (10.0, placeholders_for(diag.healthy(), "Joint limits")),
        (15.0, diag.healthy()),
    ]
    original_sleep = p.sleep

    def sleep(s):
        original_sleep(s)
        while stages and p.t >= stages[0][0]:
            p.statuses = stages.pop(0)[1]

    p.sleep = sleep
    assert run(p) is Outcome.SUCCESS
    assert p.first("normal") >= 17.0  # the healthy hold starts at the last report
    assert p.names().count("normal") == 1


def test_a_real_link_fault_beside_placeholders_still_clears_on_tap():
    p = FakePorts(
        placeholders_for(ARM_FAULT, "Contact detection", "Joint limits"), taps=1
    )
    p.on_clear = becomes(p, diag.healthy())
    assert run(p) is Outcome.SUCCESS
    assert p.shown()[0]["message"].startswith("The arm reported a fault")
    assert p.shown()[0]["buttons"][0]["label"] == "Recover arm"
    assert p.steps() == ["clear"]


def test_a_real_contact_stop_beside_a_limits_placeholder_still_clears_on_tap():
    stopped = [diag.link_running(), diag.contact_stopped(), diag.limits_within()]
    p = FakePorts(placeholders_for(stopped, "Joint limits"), taps=1)
    p.on_clear = becomes(p, diag.healthy())
    assert run(p) is Outcome.SUCCESS
    assert p.shown()[0]["message"].startswith("The arm stopped because it touched")
    assert p.steps() == ["clear"]


# A contact stop while the link has not said what state it is in.

LINK_REPORTS_AT = 20.0


def contact_stop_with_unknown_link(unknown, then_link, taps):
    """A latched contact stop whose residual is over its threshold. The link
    is `unknown` (a status, or None for none at all) until LINK_REPORTS_AT,
    when `then_link` arrives. Three presses are forced on the engine early in
    that interval, though the waiting panel has no button to press."""
    rest = [diag.contact_stopped(FROZEN), diag.limits_within()]
    p = FakePorts(rest + ([unknown] if unknown else []), taps=taps)
    original_sleep, original_poll = p.sleep, p.poll_button
    forced = [BUTTON_ID] * 3
    reports = [] if then_link is None else [then_link]

    def sleep(s):
        original_sleep(s)
        if reports and p.t >= LINK_REPORTS_AT:
            p.statuses = rest + [reports.pop()]

    def poll():
        if forced and 1.0 <= p.t < LINK_REPORTS_AT:
            p._event("forced_tap")
            return forced.pop()
        return original_poll()

    p.sleep, p.poll_button = sleep, poll
    return p


UNKNOWN_LINKS = [diag.starting_up("Arm link"), None, diag.link_connecting()]
UNKNOWN_IDS = ["placeholder", "missing", "connecting"]


@pytest.mark.parametrize("unknown", UNKNOWN_LINKS, ids=UNKNOWN_IDS)
def test_contact_stop_with_an_unknown_link_cannot_be_cleared_by_a_tap(unknown):
    p = contact_stop_with_unknown_link(unknown, then_link=None, taps=5)
    assert run(p, cancelled=lambda: p.t >= 60) is Outcome.CANCELLED
    assert p.names().count("forced_tap") == 3
    assert p.steps() == []  # /clear_faults was never called
    assert "tap" not in p.names()  # and no panel ever had a button to tap
    assert all(panel["buttons"] == [] for panel in p.shown())
    assert all(m["message"].startswith("Waiting for the arm") for m in p.shown())


@pytest.mark.parametrize("unknown", UNKNOWN_LINKS, ids=UNKNOWN_IDS)
def test_contact_stop_then_a_running_link_goes_by_the_live_residual(unknown):
    p = contact_stop_with_unknown_link(unknown, diag.link_running(), taps=2)
    p.on_clear = becomes(p, diag.healthy())
    taps = []
    original_poll = p.poll_button

    def poll():
        button = original_poll()
        if button == BUTTON_ID and p.t >= LINK_REPORTS_AT:
            taps.append(p.t)
            if len(taps) == 1:  # the hand comes off after the refused tap
                p.statuses = [
                    diag.link_running(),
                    diag.contact_stopped(),
                    diag.limits_within(),
                ]
        return button

    p.poll_button = poll
    assert run(p) is Outcome.SUCCESS
    assert p.steps() == ["clear"]
    assert p.first("clear") >= LINK_REPORTS_AT
    with_button = [panel for panel in p.shown() if panel["buttons"]]
    assert with_button[0]["message"].startswith("The arm stopped because it touched")
    assert "fault" not in with_button[0]["message"]
    # The first real tap found the live residual over its threshold.
    assert with_button[1]["message"].startswith("Something is still touching the arm")
    assert len(taps) == 2


@pytest.mark.parametrize("unknown", UNKNOWN_LINKS, ids=UNKNOWN_IDS)
def test_contact_stop_then_a_faulted_link_clears_on_the_operators_check(unknown):
    faulted = diag.link_faulted("the arm reports a fault")
    p = contact_stop_with_unknown_link(unknown, faulted, taps=1)
    p.on_clear = becomes(p, diag.healthy())
    assert run(p) is Outcome.SUCCESS
    assert p.steps() == ["clear"]
    assert p.first("clear") >= LINK_REPORTS_AT
    with_button = [panel for panel in p.shown() if panel["buttons"]]
    assert "also reports a fault" in with_button[0]["message"]
    assert "red button on the arm is released" in with_button[0]["message"]
    assert not any("Something is still" in panel["message"] for panel in p.shown())


def test_a_node_restart_after_healthy_takes_done_away():
    # Healthy and ready, then the node restarts: its tasks are placeholders
    # again, and the panel must stop offering Done.
    p = FakePorts(diag.healthy())
    p.ready_commands = []
    original_sleep = p.sleep

    def sleep(s):
        original_sleep(s)
        if p.t >= 10:
            p.statuses = diag.all_starting_up()
            p.ready_commands = ["done"]  # the operator would tap it if it were there

    p.sleep = sleep
    assert run(p, cancelled=lambda: p.t >= 40) is Outcome.CANCELLED
    assert "normal" not in p.names()
    assert p.shown()[-1]["buttons"] == []
