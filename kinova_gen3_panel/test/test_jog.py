import math

import pytest

from kinova_gen3_panel.jog import CAPS, JogStream, jog_command, rotate

D = 0.18
V = (0.1, 0.0, 0.0, 0.0, 0.0, 0.0)
ZEROS6 = (0.0,) * 6


def make():
    return JogStream(D, 1.0)


def run(js, t0, t1, dt=0.02):
    """Tick from t0 to t1 inclusive; return [(t, step)]."""
    out = []
    n = round((t1 - t0) / dt)
    for i in range(n + 1):
        t = t0 + i * dt
        out.append((t, js.tick(t)))
    return out


def open_stream(js, ctrl="ee_twist", values=V, t=0.0):
    js.held(ctrl, values, t)
    assert js.tick(t).kind == "open"
    js.opened(True)


def test_open_then_send():
    js = make()
    js.held("ee_twist", V, 0.0)
    s = js.tick(0.0)
    assert (s.kind, s.controller) == ("open", "ee_twist")
    assert js.tick(0.01).kind == "idle"  # OPENING
    js.opened(True)
    s = js.tick(0.02)
    assert (s.kind, s.controller, s.values) == ("send", "ee_twist", V)
    assert js.active and js.controller == "ee_twist"


def test_deadman_zeroes_within_200ms():
    js = make()
    open_stream(js)
    steps = run(js, 0.02, 0.5)
    zero_ts = [t for t, s in steps if s.kind == "send" and not any(s.values)]
    assert zero_ts and zero_ts[0] <= 0.20
    assert not [t for t, s in steps if s.kind == "send" and any(s.values) and t > 0.18]


def test_stop_zeroes_on_next_tick():
    js = make()
    open_stream(js)
    assert js.tick(0.04).values == V
    js.stop(0.05)
    s = js.tick(0.05)
    assert (s.kind, s.values) == ("send", ZEROS6)


def test_stop_while_closed_does_not_open():
    js = make()
    js.held("ee_twist", V, 0.0)
    js.stop(0.01)
    assert js.tick(0.02).kind == "idle"


def test_zeros_length_matches_controller():
    js = make()
    open_stream(js, "joint_velocity", (0.1,) + (0.0,) * 6)
    js.stop(0.01)
    assert js.tick(0.01).values == (0.0,) * 7


def test_idle_close_after_zeros():
    js = make()
    open_stream(js)
    steps = run(js, 0.02, D + 1.2)
    closes = [t for t, s in steps if s.kind == "close"]
    assert closes and closes[0] > D + 1.0 - 1e-9
    assert all(
        s.kind == "send" and not any(s.values) for t, s in steps if D < t < closes[0]
    )
    js.closed()
    assert not js.active
    assert js.tick(D + 1.3).kind == "idle"
    js.held("ee_twist", V, 2.0)  # normal close: can reopen without stop()
    assert js.tick(2.0).kind == "open"


def test_controller_switch_closes_then_reopens():
    js = make()
    open_stream(js, "ee_twist")
    js.held("joint_velocity", (0.1,) + (0.0,) * 6, 0.02)
    s = js.tick(0.02)
    assert s.kind == "close"
    assert js.tick(0.04).kind == "idle"  # waiting for closed()
    js.closed()
    js.held("joint_velocity", (0.1,) + (0.0,) * 6, 0.06)
    s = js.tick(0.06)
    assert (s.kind, s.controller) == ("open", "joint_velocity")


def test_latest_held_axis_wins():
    js = make()
    open_stream(js)
    other = (0.0, 0.1, 0.0, 0.0, 0.0, 0.0)
    js.held("ee_twist", other, 0.02)
    assert js.tick(0.02).values == other


def test_stop_after_axis_switch_zeroes():
    js = make()
    open_stream(js)
    js.held("ee_twist", (0.0, 0.1, 0.0, 0.0, 0.0, 0.0), 0.02)
    js.stop(0.03)
    assert js.tick(0.03).values == ZEROS6


def test_held_during_opening_expires():
    js = make()
    js.held("ee_twist", V, 0.0)
    assert js.tick(0.0).kind == "open"
    js.opened(True)
    s = js.tick(0.30)
    assert (s.kind, s.values) == ("send", ZEROS6)


def test_failed_open_needs_fresh_press():
    js = make()
    js.held("ee_twist", V, 0.0)
    assert js.tick(0.0).kind == "open"
    js.opened(False)
    for i in range(1, 20):
        t = i * 0.05
        js.held("ee_twist", V, t)
        assert js.tick(t).kind == "idle"
    js.stop(1.0)
    js.held("ee_twist", V, 1.05)
    assert js.tick(1.05).kind == "open"


def test_driver_close_needs_fresh_press():
    js = make()
    open_stream(js)
    js.closed()  # we did not ask for it
    assert not js.active
    for i in range(1, 20):
        t = i * 0.05
        js.held("ee_twist", V, t)
        assert js.tick(t).kind == "idle"
    js.stop(1.0)
    js.held("ee_twist", V, 1.05)
    assert js.tick(1.05).kind == "open"


def test_driver_close_while_opening_latches():
    js = make()
    js.held("ee_twist", V, 0.0)
    assert js.tick(0.0).kind == "open"
    js.closed()
    js.held("ee_twist", V, 0.02)
    assert js.tick(0.02).kind == "idle"


def test_slow_held_stream_stutters_to_zero():
    js = make()
    open_stream(js)
    last_held = 0.0
    for i in range(1, 400):
        t = i * 0.02
        if i % 50 == 0:
            js.held("ee_twist", V, t)
            last_held = t
        s = js.tick(t)
        assert s.kind == "send"
        if any(s.values):
            assert t - last_held <= D + 1e-9


def test_clamp_rejects_nonfinite_and_caps():
    v = jog_command("ee", "x", 1, 5, "mount", None)
    assert v[0] == pytest.approx(CAPS["lin"]) and len(v) == 6
    v = jog_command("ee", "yaw", -1, 5, "mount", None)
    assert v[5] == pytest.approx(-CAPS["ang"])
    v = jog_command("joint", 6, 1, 5, "mount", None)
    assert len(v) == 7 and v[6] == pytest.approx(CAPS["joint"])
    assert not any(jog_command("ee", "x", 1, -1, "mount", None))
    for bad in (float("nan"), float("inf")):
        assert jog_command("ee", "x", 1, bad, "mount", None) is None
    assert jog_command("joint", 7, 1, 1, "mount", None) is None
    assert jog_command("joint", -1, 1, 1, "mount", None) is None
    assert jog_command("ee", "w", 1, 1, "mount", None) is None
    assert jog_command("ee", "x", 0, 1, "mount", None) is None
    assert jog_command("ee", "x", 2, 1, "mount", None) is None
    assert jog_command("arm", "x", 1, 1, "mount", None) is None
    assert jog_command("ee", "x", 1, 1, "tool", None) is None


def test_tool_frame_rotation():
    s = math.sqrt(0.5)
    q = (0.0, 0.0, s, s)  # 90 deg about z, xyzw
    assert rotate(q, (1.0, 0.0, 0.0)) == pytest.approx((0.0, 1.0, 0.0))
    lin = jog_command("ee", "x", 1, 1, "tool", q)
    assert lin == pytest.approx((0.0, CAPS["lin"], 0.0, 0.0, 0.0, 0.0))
    ang = jog_command("ee", "roll", 1, 1, "tool", q)
    assert ang == pytest.approx((0.0, 0.0, 0.0, 0.0, CAPS["ang"], 0.0))
    assert jog_command("ee", "x", 1, 1, "tool", (0.0, 0.0, 0.0, 0.0)) is None
    assert jog_command("ee", "x", 1, 1, "tool", (math.nan, 0, 0, 1)) is None


def test_held_stamped_in_the_future_zeroes():
    js = make()
    open_stream(js)
    js.held("ee_twist", V, 1.0)  # clock ahead of tick()
    s = js.tick(0.5)
    assert (s.kind, s.values) == ("send", ZEROS6)


def test_unhashable_axis_returns_none():
    assert jog_command("ee", ["x"], 1, 1, "mount", None) is None
    assert jog_command("ee", {"a": 1}, 1, 1, "mount", None) is None


def test_near_zero_quaternion_returns_none():
    assert jog_command("ee", "x", 1, 1, "tool", (1e-200, 0.0, 0.0, 0.0)) is None
    assert jog_command("ee", "x", 1, 1, "tool", (1e-7, 0.0, 0.0, 0.0)) is None


def test_caller_close_is_asked_and_does_not_latch():
    js = make()
    open_stream(js)
    js.stop(0.01)
    assert js.closing()  # the caller closes the open stream itself (release)
    assert js.tick(0.02).kind == "idle"  # no second close, no sends
    js.closed()
    assert not js.active
    js.held("ee_twist", V, 0.5)  # a fresh press after the close works at once
    assert js.tick(0.5).kind == "open"


def test_caller_close_only_when_open():
    js = make()
    assert not js.closing()
    js.held("ee_twist", V, 0.0)
    assert js.tick(0.0).kind == "open"  # opening
    assert not js.closing()
