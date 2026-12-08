from kinova_gen3_panel.estop import EStop, Seen, serial_ge

ENG, OK = 1, 0


def attempt(seq, target="arm_panel", source="mib", state=OK, pub_seq=50):
    return Seen(
        state=state,
        source=source,
        pub_seq=pub_seq,
        clear_target=target,
        clear_pub_seq=seq,
    )


def heartbeat(source="mib", pub_seq=50):
    return Seen(
        state=OK, source=source, pub_seq=pub_seq, clear_target="", clear_pub_seq=0
    )


def test_press_sends_now_and_every_tick():
    e = EStop()
    out = e.press(0.0)
    assert [(o.state, o.pub_seq) for o in out] == [(ENG, 1)]
    assert e.state == "engaged"
    assert [(o.state, o.pub_seq) for o in e.tick(0.1)] == [(ENG, 2)]
    assert [(o.state, o.pub_seq) for o in e.tick(0.2)] == [(ENG, 3)]


def test_idle_is_silent():
    e = EStop()
    assert e.state == "idle"
    assert e.tick(0.0) == [] and e.tick(5.0) == []
    assert e.on_message(heartbeat(), 5.0) == []


def test_self_release_without_clearer():
    e = EStop()
    e.press(0.0)
    out = e.request_release(1.0, False)
    assert [o.state for o in out] == [OK]
    assert e.state == "tail"


def test_waits_for_clear_attempt_with_clearer():
    e = EStop()
    e.press(0.0)
    e.on_message(heartbeat(), 0.5)
    assert e.request_release(1.0, False) == []
    assert e.state == "releasing"
    assert [o.state for o in e.tick(1.1)] == [ENG]
    assert e.state == "releasing"


def test_accepts_clear_attempt():
    e = EStop()
    out = e.press(0.0)
    eng = out[0].pub_seq
    e.on_message(heartbeat(), 0.5)
    e.request_release(0.6, False)
    sent = e.tick(0.7)[0].pub_seq
    out = e.on_message(attempt(sent), 0.75)
    assert [o.state for o in out] == [OK]
    assert out[0].pub_seq > sent >= eng
    assert e.state == "tail"


def test_refuses_stale_clear_pub_seq():
    e = EStop()
    e.press(0.0)
    e.tick(0.1)
    e.on_message(heartbeat(), 0.15)
    e.request_release(0.2, False)
    assert e.on_message(attempt(0), 0.25) == []
    assert e.state == "releasing"


def test_refuses_attempt_for_other_target_or_from_non_clearer():
    e = EStop()
    e.press(0.0)
    e.on_message(heartbeat(), 0.1)
    e.request_release(0.2, False)
    assert e.on_message(attempt(1, target="other"), 0.25) == []
    assert e.on_message(attempt(1, source="evil"), 0.25) == []
    assert e.on_message(attempt(1, target=""), 0.25) == []
    assert e.on_message(attempt(1, state=ENG), 0.25) == []
    assert e.state == "releasing"


def test_refuses_attempt_before_release_requested():
    e = EStop()
    e.press(0.0)
    e.on_message(heartbeat(), 0.1)
    assert e.on_message(attempt(1), 0.2) == []
    assert e.state == "engaged"
    assert [o.state for o in e.tick(0.3)] == [ENG]


def test_repress_during_releasing_resets_engaged_seq():
    e = EStop()
    e.press(0.0)
    e.on_message(heartbeat(), 0.1)
    e.request_release(0.2, False)
    e.tick(0.3)
    e.tick(0.4)  # seqs 2, 3
    assert e.press(0.5)[0].pub_seq == 4
    assert e.state == "engaged"
    e.request_release(0.55, False)
    assert e.on_message(attempt(3), 0.6) == []  # older than the new press
    assert [o.state for o in e.on_message(attempt(4), 0.65)] == [OK]


def test_clearer_goes_silent_while_releasing_self_releases():
    e = EStop()
    e.press(0.0)
    e.on_message(heartbeat(), 0.5)
    e.request_release(0.6, False)
    assert [o.state for o in e.tick(1.5)] == [ENG]  # heard 1.0 s ago: still present
    out = e.tick(1.6)
    assert [o.state for o in out] == [OK]
    assert e.state == "tail"


def test_tail_then_silent():
    e = EStop()
    e.press(0.0)
    e.request_release(1.0, False)
    assert [o.state for o in e.tick(1.5)] == [OK]
    assert [o.state for o in e.tick(1.9)] == [OK]
    assert e.tick(2.0) == []
    assert e.state == "idle"
    assert e.tick(2.1) == []


def test_pub_seq_wraps():
    e = EStop()
    e._seq = 2**32 - 1
    assert e.press(0.0)[0].pub_seq == 2**32 - 1
    assert e.tick(0.1)[0].pub_seq == 0
    assert e.tick(0.2)[0].pub_seq == 1


def test_serial_ge_wraps():
    assert serial_ge(5, 5) and serial_ge(6, 5) and not serial_ge(4, 5)
    assert serial_ge(1, 2**32 - 1) and not serial_ge(2**32 - 1, 1)


def test_clear_attempt_across_wrap():
    e = EStop()
    e._seq = 2**32 - 1
    e.press(0.0)  # engaged_pub_seq = 2**32 - 1
    e.on_message(heartbeat(), 0.1)
    e.request_release(0.2, False)
    assert [o.state for o in e.on_message(attempt(0), 0.25)] == [OK]


def test_release_from_idle_when_arm_estopped():
    e = EStop()
    assert e.request_release(0.0, False) == []
    assert e.state == "idle"
    out = e.request_release(0.0, True)
    assert [o.state for o in out] == [OK]
    assert e.state == "tail"


def test_ignores_own_echo():
    e = EStop()
    e.press(0.0)
    e.request_release(0.1, False)  # self-released, tail
    e.press(0.2)
    e.on_message(Seen(OK, "arm_panel", 9, "", 0), 0.3)
    assert not e.clearer_present(0.3)
    e.request_release(0.4, False)
    assert e.state == "tail"  # own echo did not count as the clearer


def test_press_during_tail_engages_at_once():
    e = EStop()
    e.press(0.0)
    e.request_release(0.1, False)
    assert e.state == "tail"
    out = e.press(0.2)
    assert [o.state for o in out] == [ENG]
    assert e.state == "engaged"
    assert [o.state for o in e.tick(0.3)] == [ENG]
    assert [o.state for o in e.tick(0.4)] == [ENG]


def test_wrap_refuses_older_attempt():
    e = EStop()
    e._seq = 2**32 - 1
    e.press(0.0)
    e.on_message(heartbeat(), 0.1)
    e.request_release(0.2, False)
    assert e.on_message(attempt(2**32 - 2), 0.25) == []
    assert e.state == "releasing"


def test_serial_ge_half_range_is_false_both_ways():
    assert not serial_ge(2**31, 0) and not serial_ge(0, 2**31)


def test_releasing_reason_awaits_clear():
    e = EStop()
    e.press(0.0)
    assert e.tick(0.1)[0].reason == "panel e-stop"
    e.on_message(heartbeat(), 0.15)
    e.request_release(0.2, False)
    assert e.tick(0.3)[0].reason == "panel e-stop (awaiting clear)"
