from kinova_gen3_panel.control import Control, Decision, Status


def st(owned=False, owner="", gen=0, estopped=False):
    return Status(
        owned=owned,
        owner_id=owner,
        generation=gen,
        estopped=estopped,
        arbitration_enabled=True,
    )


def holding_ctl(gen=5, client="a", now=0.0):
    c = Control()
    c.on_status(st())
    assert c.request(client, False, now)[0] is Decision.ACQUIRE
    c.acquired(b"t" * 16, gen)
    return c


def test_first_command_acquires():
    c = Control()
    c.on_status(st())
    assert c.request("a", False, 0.0)[0] is Decision.ACQUIRE
    assert not c.holding
    c.acquired(b"t" * 16, 3)
    assert c.holding and c.token == b"t" * 16 and c.controller_client == "a"
    assert c.request("a", False, 1.0)[0] is Decision.PROCEED


def test_foreign_owner_needs_confirm_then_acquires():
    c = Control()
    c.on_status(st(True, "orchestrator", 2))
    d, text, _ = c.request("a", False, 0.0)
    assert d is Decision.CONFIRM
    assert text == "orchestrator has the arm. Take it? Its arm motion stops."
    assert c.controller_client is None
    assert c.request("a", True, 1.0)[0] is Decision.ACQUIRE


def test_owner_named_like_us_without_token_is_foreign():
    c = Control()
    c.on_status(st(True, "arm_panel", 2))
    assert c.request("a", False, 0.0)[0] is Decision.CONFIRM


def test_on_status_before_acquire_never_reports_loss():
    c = Control()
    assert c.on_status(st(True, "x", 9)) is None
    assert c.on_status(st(False, "", 9)) is None


def test_generation_bump_is_loss_and_no_reacquire():
    c = holding_ctl(gen=5)
    assert c.on_status(st(True, "arm_panel", 5)) is None
    assert c.on_status(st(True, "orchestrator", 6)) == "orchestrator"
    assert not c.holding and c.token is None
    assert c.request("a", False, 1.0)[0] is Decision.CONFIRM


def test_estop_clearing_ownership_is_loss():
    c = holding_ctl(gen=5)
    assert c.on_status(st(False, "", 5, estopped=True)) == "e-stop"
    assert not c.holding


def test_nobody_loss():
    c = holding_ctl(gen=5)
    assert c.on_status(st(False, "", 5)) == "nobody"


def test_stale_status_ignored():
    c = holding_ctl(gen=5)
    assert c.on_status(st(True, "other", 4)) is None
    assert c.holding


def test_idle_release_after_60s_not_while_busy():
    c = holding_ctl(now=10.0)
    assert not c.should_idle_release(69.9, False)
    assert c.should_idle_release(70.0, False)
    assert not c.should_idle_release(500.0, True)
    c.touch(500.0)
    assert not c.should_idle_release(559.0, False)
    c.released()
    assert not c.holding and c.token is None
    assert not c.should_idle_release(900.0, False)


def test_controller_disconnect_releases():
    c = holding_ctl(client="a")
    assert c.client_gone("a") is True
    assert c.controller_client is None


def test_viewer_disconnect_does_not_release():
    c = holding_ctl(client="a")
    assert c.client_gone("b") is False
    assert c.controller_client == "a"


def test_second_browser_needs_takeover_confirm():
    c = holding_ctl(client="a")
    d, text, _ = c.request("b", False, 1.0)
    assert d is Decision.CONFIRM
    assert text == "Another browser has control. Take over?"
    assert c.controller_client == "a"
    assert c.request("b", True, 2.0)[0] is Decision.PROCEED
    assert c.controller_client == "b"


def test_both_reasons_one_confirm_then_force_acquires():
    c = Control()
    c.on_status(st(True, "orchestrator", 2))
    assert c.request("a", True, 0.0) == (Decision.ACQUIRE, "", None)
    d, text, prev = c.request("b", False, 1.0)
    assert d is Decision.CONFIRM and prev is None
    assert (
        text
        == "Another browser has control. orchestrator has the arm. Take it? Its arm motion stops."
    )
    d, _, prev = c.request("b", True, 2.0)
    assert d is Decision.ACQUIRE and prev == "a"
    assert c.controller_client == "b"


def test_takeover_reports_previous_controller():
    c = holding_ctl(client="a")
    assert c.request("a", False, 1.0)[2] is None
    assert c.request("b", True, 2.0) == (Decision.PROCEED, "", "a")


def test_request_after_own_release_acquires():
    c = holding_ctl(gen=5)
    c.on_status(st(True, "arm_panel", 5))
    c.released()
    assert c.controller_client is None
    assert c.request("a", False, 1.0)[0] is Decision.ACQUIRE


def test_other_browser_after_idle_release_acquires():
    c = holding_ctl(client="a", now=0.0)
    c.on_status(st(True, "arm_panel", 5))
    assert c.should_idle_release(60.0, False)
    c.released()
    assert c.request("b", False, 61.0)[0] is Decision.ACQUIRE


def test_release_then_status_reports_no_loss():
    c = holding_ctl(gen=5)
    c.released()
    assert c.on_status(st(False, "", 5)) is None
    assert c.on_status(st(True, "other", 6)) is None


def test_loss_clears_controller():
    c = holding_ctl(client="a", gen=5)
    c.on_status(st(True, "other", 6))
    assert c.controller_client is None


def test_lower_generation_ignored_when_not_holding():
    c = Control()
    c.on_status(st(True, "x", 7))
    c.on_status(st(False, "", 3))
    assert c.request("a", False, 0.0)[0] is Decision.CONFIRM


def test_reset_while_holding_reports_restart_and_accepts_low_generation():
    c = holding_ctl(client="a", gen=9)
    c.on_status(st(True, "arm_panel", 9))
    assert c.reset() == "arm node restarted"
    assert not c.holding and c.token is None and c.controller_client is None
    # The restarted arm node counts generations from scratch: not stale.
    c.on_status(st(True, "x", 1))
    assert c.request("a", False, 0.0)[0] is Decision.CONFIRM
    c.on_status(st(False, "", 2))
    assert c.request("a", False, 0.0)[0] is Decision.ACQUIRE
    c.acquired(b"u" * 16, 3)
    assert c.holding and c.generation == 3


def test_reset_when_not_holding_reports_nothing():
    c = Control()
    c.on_status(st(True, "x", 7))
    assert c.reset() is None
    c.on_status(st(False, "", 1))
    assert c.request("a", False, 0.0)[0] is Decision.ACQUIRE


def test_reset_mid_acquire_clears_controller():
    c = Control()
    c.on_status(st())
    assert c.request("a", False, 0.0)[0] is Decision.ACQUIRE
    assert c.reset() is None
    assert c.controller_client is None
    assert c.request("b", False, 1.0)[0] is Decision.ACQUIRE
