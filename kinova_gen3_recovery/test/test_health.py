import pytest

import diag
from kinova_gen3_recovery.health import (
    BUTTON_ID,
    MOTION_STOPPED_ID,
    Case,
    classify,
    health_from_diagnostics,
    motion_unknown_panel,
    panel_for,
    still_pressing,
)


def case_of(*statuses):
    return classify(health_from_diagnostics(list(statuses)))


# One test per row of the design's failure table, plus healthy.


def test_healthy_when_every_task_reads_ok():
    assert case_of(*diag.healthy()) is Case.HEALTHY


def test_unreachable_while_connecting():
    assert (
        case_of(diag.link_connecting(), diag.contact_armed(), diag.limits_within())
        is Case.UNREACHABLE
    )


def test_contact_stop():
    assert (
        case_of(diag.link_running(), diag.contact_stopped(), diag.limits_within())
        is Case.CONTACT_STOP
    )


def test_arm_fault():
    assert (
        case_of(
            diag.link_faulted("the arm reports a fault"),
            diag.contact_armed(),
            diag.limits_within(),
        )
        is Case.ARM_FAULT
    )


def test_fault_persists():
    assert (
        case_of(
            diag.link_faulted("fault persists after clear"),
            diag.contact_armed(),
            diag.limits_within(),
        )
        is Case.FAULT_PERSISTS
    )


def test_taken_over():
    assert (
        case_of(
            diag.link_faulted("the base left low-level servoing"),
            diag.contact_armed(),
            diag.limits_within(),
        )
        is Case.TAKEN_OVER
    )


def test_connection_dropped():
    assert (
        case_of(
            diag.link_faulted("connection lost: UDP timeout"),
            diag.contact_armed(),
            diag.limits_within(),
        )
        is Case.CONNECTION_DROPPED
    )


def test_out_of_limits():
    assert (
        case_of(diag.link_running(), diag.contact_armed(), diag.limits_out())
        is Case.OUT_OF_LIMITS
    )


def test_recovering():
    assert (
        case_of(diag.link_running(), diag.contact_armed(), diag.limits_recovering())
        is Case.RECOVERING
    )


# Ordering and edge cases.


@pytest.mark.parametrize(
    "reason",
    [
        "the arm reports a fault",
        "fault persists after clear",
        "the base left low-level servoing",
        "connection lost: UDP timeout",
    ],
)
def test_contact_stop_with_a_link_fault_is_its_own_case(reason):
    # The contact observer only runs while the link does, so this reading is
    # frozen: neither a plain contact stop nor a plain fault.
    assert (
        case_of(
            diag.link_faulted(reason),
            diag.contact_stopped(),
            diag.limits_out(),
        )
        is Case.CONTACT_AND_FAULT
    )


def test_contact_stop_while_connecting_is_unreachable():
    assert (
        case_of(diag.link_connecting(), diag.contact_stopped(), diag.limits_within())
        is Case.UNREACHABLE
    )


def test_link_fault_comes_before_joint_limits():
    assert (
        case_of(
            diag.link_faulted("connection lost: x"),
            diag.contact_armed(),
            diag.limits_out(),
        )
        is Case.CONNECTION_DROPPED
    )


def test_unknown_fault_reason_is_an_arm_fault():
    assert (
        case_of(
            diag.link_faulted("something new"),
            diag.contact_armed(),
            diag.limits_within(),
        )
        is Case.ARM_FAULT
    )


def test_no_diagnostics_is_unreachable_never_healthy():
    assert case_of() is Case.UNREACHABLE


@pytest.mark.parametrize("missing", ["Arm link", "Contact detection", "Joint limits"])
def test_a_missing_task_is_unreachable(missing):
    statuses = [s for s in diag.healthy() if not s["name"].endswith(missing)]
    assert case_of(*statuses) is Case.UNREACHABLE


def test_contact_warn_counts_as_healthy():
    # "settling" after a clear, "DISABLED" when contact detection is off.
    settling = dict(diag.contact_armed(), level=diag.WARN, message="settling")
    assert case_of(diag.link_running(), settling, diag.limits_within()) is Case.HEALTHY


def test_names_match_with_or_without_the_node_prefix():
    bare = [dict(s, name=s["name"].split(": ", 1)[1]) for s in diag.healthy()]
    assert case_of(*bare) is Case.HEALTHY
    other = [dict(s, name="x: Not arm link") for s in diag.healthy()]
    assert case_of(*other) is Case.UNREACHABLE


def test_level_may_arrive_as_bytes():
    faulted = dict(diag.link_faulted("the arm reports a fault"), level=b"\x02")
    assert (
        case_of(faulted, diag.contact_armed(), diag.limits_within()) is Case.ARM_FAULT
    )


# still_pressing


def test_still_pressing_when_any_residual_reaches_its_threshold():
    h = health_from_diagnostics(
        [
            diag.link_running(),
            diag.contact_stopped("[0.10, -5.00, 0.30, 0.10, 0.05, 0.02, 0.01]"),
        ]
    )
    assert still_pressing(h)


@pytest.mark.parametrize(
    "link", [diag.link_faulted("the arm reports a fault"), diag.link_connecting(), None]
)
def test_a_residual_frozen_by_a_stopped_link_is_not_pressing(link):
    # Over its threshold, but read at the end of the last run: not live.
    frozen = diag.contact_stopped("[0.10, 6.20, 0.30, 0.10, 0.05, 0.02, 0.01]")
    statuses = [frozen] if link is None else [link, frozen]
    assert not still_pressing(health_from_diagnostics(statuses))


def test_not_pressing_when_every_residual_is_below_its_threshold():
    h = health_from_diagnostics(
        [
            diag.link_running(),
            diag.contact_stopped("[0.10, -4.99, 0.30, 3.99, 1.99, 0.02, 0.01]"),
        ]
    )
    assert not still_pressing(h)


def test_not_pressing_without_contact_values():
    assert not still_pressing(health_from_diagnostics([]))
    bad = diag.contact_stopped("garbage")
    assert not still_pressing(health_from_diagnostics([diag.link_running(), bad]))


# panel_for


def test_first_panel_says_recover_arm_then_try_again():
    first = panel_for(Case.ARM_FAULT, first=True)
    assert first["buttons"] == [
        {"button_id": BUTTON_ID, "label": "Recover arm", "style": "normal"}
    ]
    assert panel_for(Case.ARM_FAULT, first=False)["buttons"][0]["label"] == "Try again"


@pytest.mark.parametrize("case", [Case.UNREACHABLE, Case.RECOVERING])
def test_waiting_cases_have_no_button(case):
    assert panel_for(case, first=True)["buttons"] == []


def test_plain_messages():
    assert panel_for(Case.UNREACHABLE, True)["message"].startswith(
        "Waiting for the arm"
    )
    assert panel_for(Case.CONTACT_STOP, False, still_touching=True)[
        "message"
    ].startswith("Something is still touching the arm")
    assert (
        "Check that the red button on the arm is released"
        in panel_for(Case.FAULT_PERSISTS, False)["message"]
    )
    assert panel_for(Case.RECOVERING, True)["message"].startswith(
        "Moving the arm back inside its limits"
    )


def test_fault_persists_always_offers_try_again():
    assert (
        panel_for(Case.FAULT_PERSISTS, first=True)["buttons"][0]["label"] == "Try again"
    )


def test_contact_and_fault_panel_guides_both_checks_and_offers_the_clear():
    first = panel_for(Case.CONTACT_AND_FAULT, first=True)
    assert "touched something" in first["message"]
    assert "red button on the arm is released" in first["message"]
    assert first["buttons"] == [
        {"button_id": BUTTON_ID, "label": "Recover arm", "style": "normal"}
    ]
    again = panel_for(Case.CONTACT_AND_FAULT, first=False)
    assert again["buttons"][0]["label"] == "Try again"


def test_motion_unknown_panel_offers_only_the_confirmation():
    panel = motion_unknown_panel("The home move did not finish in time.")
    assert panel["message"].startswith("The home move did not finish in time.")
    assert "may still be moving" in panel["message"]
    assert [b["button_id"] for b in panel["buttons"]] == [MOTION_STOPPED_ID]


# Joint limits not checked on this run's feedback yet.


def test_unchecked_limits_with_the_link_running_is_waiting_never_healthy():
    case = case_of(diag.link_running(), diag.contact_armed(), diag.limits_unchecked())
    assert case is Case.NO_FEEDBACK
    panel = panel_for(case, first=True)
    assert panel["buttons"] == []
    assert panel["message"].startswith("Waiting for a reading from the arm")


@pytest.mark.parametrize(
    "reason, case",
    [
        ("the arm reports a fault", Case.ARM_FAULT),
        ("fault persists after clear", Case.FAULT_PERSISTS),
        ("the base left low-level servoing", Case.TAKEN_OVER),
        ("connection lost: UDP timeout", Case.CONNECTION_DROPPED),
    ],
)
def test_unchecked_limits_do_not_hide_a_link_fault(reason, case):
    # The limits are unchecked for as long as the link is down: the fault is
    # what the operator can act on.
    assert (
        case_of(
            diag.link_faulted(reason), diag.contact_armed(), diag.limits_unchecked()
        )
        is case
    )
    assert panel_for(case, first=True)["buttons"][0]["button_id"] == BUTTON_ID


def test_unchecked_limits_do_not_hide_a_contact_stop():
    assert (
        case_of(diag.link_running(), diag.contact_stopped(), diag.limits_unchecked())
        is Case.CONTACT_STOP
    )
    assert (
        case_of(
            diag.link_faulted("the arm reports a fault"),
            diag.contact_stopped(),
            diag.limits_unchecked(),
        )
        is Case.CONTACT_AND_FAULT
    )


def test_unchecked_limits_while_connecting_is_unreachable():
    assert (
        case_of(diag.link_connecting(), diag.contact_armed(), diag.limits_unchecked())
        is Case.UNREACHABLE
    )


# diagnostic_updater's "Node starting up": OK, but not a reading of the arm.

TASKS = ["Arm link", "Contact detection", "Joint limits"]


def with_placeholders(statuses, *tasks):
    """`statuses` with the named tasks still at "Node starting up"."""
    kept = [s for s in statuses if not any(s["name"].endswith(t) for t in tasks)]
    return kept + [diag.starting_up(t) for t in tasks]


def test_startup_placeholders_are_waiting_never_healthy():
    assert case_of(*diag.all_starting_up()) is Case.UNREACHABLE


@pytest.mark.parametrize("task", TASKS)
def test_one_placeholder_beside_real_healthy_tasks_is_waiting(task):
    assert case_of(*with_placeholders(diag.healthy(), task)) is Case.UNREACHABLE


@pytest.mark.parametrize("real", TASKS)
def test_one_real_healthy_task_beside_placeholders_is_waiting(real):
    others = [t for t in TASKS if t != real]
    assert case_of(*with_placeholders(diag.healthy(), *others)) is Case.UNREACHABLE


def test_a_status_without_the_tasks_own_key_is_a_placeholder():
    # OK and carrying values, but not the ones the task always publishes.
    odd = dict(diag.starting_up("Joint limits"), values={"hardware": "kinova_gen3"})
    assert case_of(diag.link_running(), diag.contact_armed(), odd) is Case.UNREACHABLE


@pytest.mark.parametrize(
    "reason, case",
    [
        ("the arm reports a fault", Case.ARM_FAULT),
        ("fault persists after clear", Case.FAULT_PERSISTS),
        ("the base left low-level servoing", Case.TAKEN_OVER),
        ("connection lost: UDP timeout", Case.CONNECTION_DROPPED),
    ],
)
@pytest.mark.parametrize(
    "placeholders",
    [["Contact detection"], ["Joint limits"], ["Contact detection", "Joint limits"]],
)
def test_a_real_link_fault_shows_beside_placeholders(reason, case, placeholders):
    statuses = [diag.link_faulted(reason), diag.contact_armed(), diag.limits_within()]
    assert case_of(*with_placeholders(statuses, *placeholders)) is case
    assert panel_for(case, first=True)["buttons"][0]["button_id"] == BUTTON_ID


def test_a_real_contact_stop_shows_beside_a_limits_placeholder():
    statuses = [diag.link_running(), diag.contact_stopped(), diag.limits_within()]
    assert case_of(*with_placeholders(statuses, "Joint limits")) is Case.CONTACT_STOP


@pytest.mark.parametrize("placeholders", [["Arm link"], ["Arm link", "Joint limits"]])
@pytest.mark.parametrize("missing", [False, True])
def test_a_contact_stop_without_a_link_report_waits_with_no_button(
    placeholders, missing
):
    # The link may be running, and the contact observer with it: there is no
    # telling yet whether the residual is live, so no clear is offered.
    pressing = diag.contact_stopped("[0.10, 6.20, 0.30, 0.10, 0.05, 0.02, 0.01]")
    statuses = with_placeholders(
        [diag.link_running(), pressing, diag.limits_within()], *placeholders
    )
    if missing:  # no Arm link status at all, not even the placeholder
        statuses = [s for s in statuses if not s["name"].endswith("Arm link")]
    case = case_of(*statuses)
    assert case is Case.UNREACHABLE
    assert panel_for(case, first=True)["buttons"] == []
    assert not still_pressing(health_from_diagnostics(statuses))


def test_the_contact_and_fault_panel_is_only_for_a_link_that_reports_a_fault():
    stopped = diag.contact_stopped()
    faulted = diag.link_faulted("the arm reports a fault")
    assert case_of(faulted, stopped, diag.limits_within()) is Case.CONTACT_AND_FAULT
    for link in (diag.starting_up("Arm link"), diag.link_connecting(), None):
        statuses = [stopped, diag.limits_within()] + ([link] if link else [])
        assert case_of(*statuses) is Case.UNREACHABLE


def test_a_connecting_link_beside_placeholders_is_unreachable():
    statuses = [diag.link_connecting(), diag.contact_stopped(), diag.limits_within()]
    assert (
        case_of(*with_placeholders(statuses, "Contact detection", "Joint limits"))
        is Case.UNREACHABLE
    )


def test_out_of_limits_waits_for_the_contact_task():
    # /recover_joint_limits is refused on a contact stop, and that is unknown.
    statuses = [diag.link_running(), diag.contact_armed(), diag.limits_out()]
    assert (
        case_of(*with_placeholders(statuses, "Contact detection")) is Case.UNREACHABLE
    )
