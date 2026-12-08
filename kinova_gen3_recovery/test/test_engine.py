import diag
from kinova_gen3_recovery.engine import Outcome, RecoveryEngine
from kinova_gen3_recovery.health import BUTTON_ID, health_from_diagnostics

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


class FakePorts:
    """Fake arm + UI + clock. `statuses` is what /diagnostics reads now; the
    step handlers (`on_clear`, `on_recover`) change it like the driver would.
    `taps` buttons are pressed, one per poll, while a panel with a button is
    shown."""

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
        self.progress_times = []

    # Ports
    def health(self):
        return health_from_diagnostics(self.statuses)

    def show(self, panel):
        self.panel = panel
        self.events.append(("show", panel))

    def cancel_panel(self):
        self.panel = None
        self.events.append(("cancel",))

    def poll_button(self):
        if self.panel and any(b["button_id"] == "done" for b in self.panel["buttons"]):
            if self.ready_commands:
                self.panel = None
                return self.ready_commands.pop(0)
            return None
        if self.taps and self.panel and self.panel["buttons"]:
            self.taps -= 1
            self.panel = None  # a tap ends the bridge goal
            self.events.append(("tap",))
            return BUTTON_ID
        return None

    def clear_faults(self):
        self.events.append(("clear",))
        return FakeCall(self, self.on_clear(), self.step_delay)

    def recover_joint_limits(self):
        self.events.append(("recover",))
        return FakeCall(self, self.on_recover(), self.step_delay)

    def set_gripper(self, closed):
        self.events.append(("gripper", closed))
        return "Command sent."

    def go_home(self, *, hold_level):
        self.events.append(("home", hold_level))
        return FakeCall(self, (True, "Reached home."), self.step_delay)

    def cancel_home(self):
        self.events.append(("cancel_home",))

    def progress(self, phase, pct, message):
        self.progress_times.append(self.t)

    def write_arm_normal(self):
        self.events.append(("normal",))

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
