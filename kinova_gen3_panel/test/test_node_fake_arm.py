"""The arm_panel node against a fake arm, in-process, on a random ROS domain.

Stop latencies are printed as "LATENCY <case> <seconds>" (run with -s to see them).
"""

import asyncio
import json
import os
import random
import threading
import time
from contextlib import asynccontextmanager
from pathlib import Path

import pytest

pytest.importorskip("rclpy")
pytestmark = pytest.mark.ros

if "PANEL_TEST_DOMAIN_ID" in os.environ:
    os.environ["ROS_DOMAIN_ID"] = os.environ["PANEL_TEST_DOMAIN_ID"]
else:
    os.environ["ROS_DOMAIN_ID"] = str(random.randint(100, 199))

import rclpy  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402

from fake_arm import FakeArm  # noqa: E402
from kinova_gen3_panel.jog import CAPS  # noqa: E402
from kinova_gen3_panel.node import ArmPanel  # noqa: E402
from ws_client import connect  # noqa: E402

WEB = Path(__file__).resolve().parent.parent / "web"
JOG = {"t": "jog", "target": "joint", "axis": 0, "dir": 1, "frame": "mount"}
BOUND = 0.20
OPTIONAL_SERVICES = {"/recover_joint_limits"}  # the fake serves it on request


@pytest.fixture(scope="module", autouse=True)
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


def run(coro, timeout=60):
    async def guarded():
        return await asyncio.wait_for(coro, timeout)

    return asyncio.run(guarded())


class Page:
    """A browser: collects every message the node sends, with arrival times."""

    def __init__(self, c):
        self.c = c
        self.msgs = []
        self.last_jog = 0.0
        self._task = asyncio.ensure_future(self._read())

    async def _read(self):
        try:
            while True:
                m = await self.c.recv_json(timeout=3600)
                self.msgs.append((time.monotonic(), m))
        except (asyncio.IncompleteReadError, ConnectionError, OSError):
            pass

    def of(self, t):
        return [m for _, m in self.msgs if m.get("t") == t]

    async def wait(self, pred, timeout=3.0, what="message", since=0.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            for t, m in list(self.msgs):
                if t >= since and pred(m):
                    return m
            await asyncio.sleep(0.01)
        raise AssertionError(f"no {what} within {timeout} s; got {self.summary()}")

    def summary(self):
        return [m for _, m in self.msgs if m.get("t") not in ("state",)][-10:]

    async def send(self, obj):
        await self.c.send_json(obj)

    async def jog(self, secs, msg=JOG):
        """Hold a jog key: 'held' at 20 Hz for secs."""
        end = time.monotonic() + secs
        while time.monotonic() < end:
            await self.send(msg)
            self.last_jog = time.monotonic()
            await asyncio.sleep(0.05)

    async def close(self):
        await self.c.close()
        self._task.cancel()

    def go_silent(self):
        self._task.cancel()
        self.c.go_silent()


async def wait_until(pred, timeout=3.0, what="condition"):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if pred():
            return
        await asyncio.sleep(0.01)
    raise AssertionError(f"{what} not met within {timeout} s")


@asynccontextmanager
async def rig(share_of=None, static_root=WEB, **params):
    params = {
        "host": "127.0.0.1",
        "port": 0,
        "idle_release_s": 1.0,
        "discovery_period_s": 1.0,
        **params,
    }
    fake = FakeArm()
    fexec = MultiThreadedExecutor(num_threads=4)
    fexec.add_node(fake)
    th = threading.Thread(target=fexec.spin, daemon=True)
    th.start()
    panel = ArmPanel(
        static_root=static_root,
        share_of=share_of,
        parameter_overrides=[Parameter(k, value=v) for k, v in params.items()],
    )
    port = await panel.start()
    pages = []

    async def page():
        p = Page(await connect(port))
        pages.append(p)
        await p.wait(lambda m: m["t"] == "hello", what="hello")
        return p

    try:
        await wait_until(
            lambda: all(
                c.service_is_ready()
                for c in panel.clients
                if c.srv_name not in OPTIONAL_SERVICES
            )
            and fake.count_publishers("/setpoint/joint_velocity") > 0
            and fake.count_publishers("/estop") > 0
            and panel.count_publishers("/control_status") > 0,
            what="discovery",
        )
        yield fake, panel, page
    finally:
        for p in pages:
            p._task.cancel()
        await panel.stop()
        fexec.shutdown()
        th.join(2.0)
        panel.destroy_node()
        fake.destroy_node()


def nonzero(s):
    return any(abs(v) > 1e-12 for v in s.values)


def stop_latency(fake, t0, case, bound=BOUND):
    """First all-zero setpoint after t0, and nothing moving after it."""
    sps = [s for s in fake.snapshot() if s.topic != "/setpoint/gripper"]
    assert any(nonzero(s) for s in sps if s.t < t0), "the jog never moved"
    after = [s for s in sps if s.t >= t0]
    zi = next((i for i, s in enumerate(after) if not nonzero(s)), None)
    assert zi is not None, "no zero setpoint after the stop"
    assert not any(nonzero(s) for s in after[zi:]), "moved after the zero"
    lat = after[zi].t - t0
    print(f"LATENCY {case} {lat:.4f}")
    assert lat <= bound, f"{case}: zero {lat:.3f} s after the stop"
    return lat


def loss_stop(fake, t0, case, bound=BOUND):
    """After a control loss at t0: motion ends within bound, by a zero (the arm's
    stream close seen first) or by silence (the loss seen first: the panel drops
    the stream, the arm halts it). Nothing moves after either."""
    sps = [s for s in fake.snapshot() if s.topic != "/setpoint/gripper"]
    assert any(nonzero(s) for s in sps if s.t < t0), "the jog never moved"
    after = [s for s in sps if s.t >= t0]
    zi = next((i for i, s in enumerate(after) if not nonzero(s)), len(after))
    assert not any(nonzero(s) for s in after[zi:]), "moved after the zero"
    moving = [s.t for s in after[:zi]]
    lat = (after[zi].t if zi < len(after) else max(moving, default=t0)) - t0
    print(f"LATENCY {case} {lat:.4f}")
    assert lat <= bound, f"{case}: still moving {lat:.3f} s after the loss"
    return lat


def test_key_release_stops():
    async def main():
        async with rig() as (fake, panel, page):
            p = await page()
            await p.jog(1.0)
            t0 = time.monotonic()
            await p.send({"t": "jog_stop"})
            await asyncio.sleep(0.5)
            # The stop acts at once, not at the next 50 Hz tick or the deadman.
            stop_latency(fake, t0, "key_release", bound=0.05)

    run(main())


def test_tab_close_stops():
    async def main():
        async with rig() as (fake, panel, page):
            p = await page()
            await p.jog(1.0)
            t0 = time.monotonic()
            await p.close()
            await asyncio.sleep(0.5)
            stop_latency(fake, t0, "tab_close")

    run(main())


def test_network_loss_stops():
    async def main():
        async with rig() as (fake, panel, page):
            p = await page()
            await p.jog(1.0)
            p.go_silent()
            await asyncio.sleep(0.6)
            stop_latency(fake, p.last_jog, "network_loss")

    run(main())


def test_takes_control_on_first_command_only():
    async def main():
        async with rig() as (fake, panel, page):
            p = await page()
            await asyncio.sleep(0.5)
            assert fake.count("acquire") == 0
            await p.jog(0.5)
            assert fake.count("acquire") == 1
            assert any(nonzero(s) for s in fake.snapshot())
            # every setpoint carries the granted token
            assert {s.token for s in fake.snapshot()} == {fake.token}

    run(main())


def test_foreign_owner_confirm():
    async def main():
        async with rig() as (fake, panel, page):
            fake.seize("fridge_peering")
            p = await page()
            await p.wait(
                lambda m: m["t"] == "state"
                and m["control"]["owner"] == "fridge_peering",
                what="state with the foreign owner",
            )
            await p.jog(0.5)
            c = await p.wait(lambda m: m["t"] == "confirm", what="confirm")
            assert "fridge_peering" in c["text"]
            assert fake.count("acquire") == 0 and fake.snapshot() == []
            await p.send({**c["req"], "force": True})
            await p.jog(0.5)
            assert fake.count("acquire") == 1
            assert any(nonzero(s) for s in fake.snapshot())

    run(main())


def test_loss_stops_and_reports():
    async def main():
        async with rig() as (fake, panel, page):
            p = await page()
            await p.jog(1.0)
            jogging = asyncio.ensure_future(p.jog(0.8))
            await asyncio.sleep(0.2)
            t0 = time.monotonic()
            fake.seize("x")
            await jogging
            await asyncio.sleep(0.3)
            loss_stop(fake, t0, "control_loss")
            await p.wait(
                lambda m: m["t"] == "event" and m["text"] == "x took the arm",
                what="loss event",
            )
            assert fake.count("acquire") == 1
            assert fake.owner == "x"

    run(main())


def test_loss_drops_stream_without_old_token():
    """Once the panel sees the loss, the old token is not ours: no setpoint (not
    even a zero) and no close_stream with it. The arm halts on the loss."""

    async def main():
        async with rig() as (fake, panel, page):
            p = await page()
            await p.jog(0.5)
            old = fake.token
            jogging = asyncio.ensure_future(p.jog(0.8))
            await asyncio.sleep(0.2)
            t0 = time.monotonic()
            fake.seize("x", halt=False)  # the loss arrives before the stream's close
            await p.wait(event_with("x took the arm"), since=t0, what="loss event")
            t_loss = time.monotonic()
            await jogging
            await asyncio.sleep(1.5)  # past the idle close the old code ran
            fake.close_stream()
            await asyncio.sleep(0.3)
            stale = [s for s in fake.snapshot() if s.token == old and s.t > t_loss]
            assert (
                not stale
            ), f"{len(stale)} setpoints with the old token after the loss"
            assert [s for s in fake.snapshot() if s.t > t0 + BOUND] == []
            closes = [c for c in fake.snapshot("calls") if c.name == "close"]
            assert not [c for c in closes if c.t >= t0], "close_stream after the loss"
            assert fake.count("acquire") == 1

    run(main())


def test_release_on_disconnect_and_idle():
    async def main():
        async with rig() as (fake, panel, page):
            p = await page()
            await p.jog(0.5)
            await p.close()
            await wait_until(lambda: fake.count("release") == 1, 3.0, "release")
            names = fake.call_names()
            assert names.index("close") < names.index("release")
            assert fake.owner == ""
            # Releasing never sends motion.
            t_rel = next(c.t for c in fake.snapshot("calls") if c.name == "release")
            assert not any(
                nonzero(s) for s in fake.snapshot() if s.t >= p.last_jog + 0.1
            )
            assert not any(s.t > t_rel for s in fake.snapshot())

            q = await page()
            await q.jog(0.3)
            await q.send({"t": "jog_stop"})
            t_stop = time.monotonic()
            assert fake.count("acquire") == 2
            await wait_until(lambda: fake.count("release") == 2, 4.0, "idle release")
            idle = fake.snapshot("calls")[-1].t - t_stop
            assert idle >= 1.0
            await q.wait(lambda m: m["t"] == "state" and not m["control"]["ours"])

    run(main())


def test_viewer_is_view_only():
    async def main():
        async with rig() as (fake, panel, page):
            a = await page()
            b = await page()
            await a.jog(0.5)
            b_jog = {**JOG, "axis": 3}
            a_jogging = asyncio.ensure_future(a.jog(1.5))
            await b.jog(0.3, b_jog)
            c = await b.wait(lambda m: m["t"] == "confirm", what="takeover confirm")
            assert "Another browser" in c["text"]
            sps = fake.snapshot()
            assert not any(s.values[3] for s in sps)
            await b.send({**c["req"], "force": True})
            t_take = time.monotonic()
            await b.jog(0.8, b_jog)
            await a_jogging
            after = [s for s in fake.snapshot() if s.t > t_take + 0.05]
            assert any(s.values[3] > 0 for s in after)
            assert not any(s.values[0] for s in after), "the first browser still moves"
            assert await a.wait(lambda m: m["t"] == "confirm", what="confirm for a")
            assert fake.count("acquire") == 1

    run(main())


def engaged_rate(fake, t_from, t_to):
    es = [
        (t, m)
        for t, m in fake.snapshot("estops")
        if m.source == "arm_panel" and t_from <= t <= t_to
    ]
    assert all(m.state == 1 for _, m in es)
    return len(es) / (t_to - t_from)


def test_estop_engaged_every_100ms():
    async def main():
        async with rig() as (fake, panel, page):
            p = await page()
            await asyncio.sleep(0.3)
            assert fake.snapshot("estops") == []  # silent while not pressed
            t0 = time.monotonic()
            await p.send({"t": "estop"})
            await asyncio.sleep(1.5)
            rate = engaged_rate(fake, t0 + 0.05, time.monotonic())
            assert 8.0 <= rate <= 12.0, rate
            t1 = time.monotonic()
            await p.send({"t": "estop_release"})
            await asyncio.sleep(1.8)
            es = [(t, m) for t, m in fake.snapshot("estops") if t > t1]
            assert es and es[0][1].state == 0
            assert all(m.state == 0 for _, m in es)
            assert all(m.source == "arm_panel" for _, m in es)
            assert all(m.clear_target == "" and m.clear_pub_seq == 0 for _, m in es)
            assert 0.8 <= es[-1][0] - t1 <= 1.3  # the 1 s tail, then silence
            seqs = [m.pub_seq for _, m in fake.snapshot("estops")]
            assert seqs == list(range(seqs[0], seqs[0] + len(seqs)))

    run(main())


def test_estop_works_without_control():
    async def main():
        async with rig() as (fake, panel, page):
            a = await page()
            b = await page()
            await a.jog(0.8)
            jogging = asyncio.ensure_future(a.jog(0.6))
            await asyncio.sleep(0.1)
            t0 = time.monotonic()
            await b.send({"t": "estop"})
            await jogging
            await asyncio.sleep(0.3)
            stop_latency(fake, t0, "estop")
            assert engaged_rate(fake, t0 + 0.05, time.monotonic()) >= 8.0
            assert b.of("confirm") == [] and fake.count("acquire") == 1

    run(main())


def test_garbage_messages_do_not_move():
    async def main():
        async with rig() as (fake, panel, page):
            p = await page()
            bad = [
                "not json",
                json.dumps({**JOG, "dir": 1e9}),
                '{"t":"jog","target":"joint","axis":0,"dir":NaN,"frame":"mount"}',
                json.dumps({**JOG, "frame": "world"}),
                json.dumps({"t": "jog_speed", "frac": 50}),
                json.dumps({"t": "bogus"}),
            ]
            for text in bad:
                await p.c.send_raw(text.encode())
            await wait_until(
                lambda: len(
                    [e for e in p.of("event") if e["text"].startswith("ignored")]
                )
                == len(bad),
                what="an event per bad message",
            )
            assert fake.snapshot() == [] and fake.count("acquire") == 0
            await p.send({"t": "jog_speed", "frac": 1.0})
            await p.jog(0.5)
            await p.jog(
                0.5,
                {"t": "jog", "target": "ee", "axis": "x", "dir": -1, "frame": "mount"},
            )
            sps = fake.snapshot()
            assert any(nonzero(s) for s in sps)
            for s in sps:
                if s.topic == "/setpoint/joint_velocity":
                    assert len(s.values) == 7
                    assert all(abs(v) <= CAPS["joint"] + 1e-9 for v in s.values)
                else:
                    assert all(abs(v) <= CAPS["lin"] + 1e-9 for v in s.values[:3])
                    assert all(abs(v) <= CAPS["ang"] + 1e-9 for v in s.values[3:])

    run(main())


def test_features_light_up():
    async def main():
        async with rig() as (fake, panel, page):
            p = await page()
            hello = p.of("hello")[0]
            assert hello["gripper_closed"] == 0.9
            assert hello["features"]["arm"]["ok"]
            assert not hello["features"]["recover_joint_limits"]["ok"]
            t0 = time.monotonic()
            fake.add_trigger("/recover_joint_limits")
            await p.wait(
                lambda m: m["t"] == "features"
                and m["features"]["recover_joint_limits"]["ok"],
                timeout=1.0 + 1.0,
                what="features update",
            )
            assert time.monotonic() - t0 <= 2.0

    run(main())


def moves_after(fake, t):
    return any(
        nonzero(s)
        for s in fake.snapshot()
        if s.t > t and s.topic != "/setpoint/gripper"
    )


def test_estop_release_needs_key_up():
    """A key held through an e-stop and its release never moves the arm again."""

    async def main():
        async with rig() as (fake, panel, page):
            p = await page()
            await p.jog(1.0)
            holding = asyncio.ensure_future(p.jog(3.5))
            await asyncio.sleep(0.2)
            t0 = time.monotonic()
            await p.send({"t": "estop"})
            await wait_until(lambda: fake.estopped, what="arm e-stopped")
            await asyncio.sleep(1.5)  # past the panel's own idle close
            await p.send({"t": "estop_release"})
            await wait_until(lambda: not fake.estopped, what="e-stop cleared")
            await holding  # the key stays down ~1.7 s after the release
            stop_latency(fake, t0, "estop_key_held")
            assert fake.count("acquire") == 1
            await p.wait(
                lambda m: m["t"] == "event"
                and m["text"] == "Release the key to jog again",
                what="key-up event",
            )
            await p.send({"t": "jog_stop"})
            t1 = time.monotonic()
            await p.jog(0.6)
            assert moves_after(fake, t1)

    run(main())


def test_loss_needs_key_up():
    async def main():
        async with rig() as (fake, panel, page):
            p = await page()
            await p.jog(1.0)
            holding = asyncio.ensure_future(p.jog(2.0))
            await asyncio.sleep(0.2)
            t0 = time.monotonic()
            fake.seize("x")
            await asyncio.sleep(0.5)
            fake.free()  # x lets go: the arm is unowned while the key is still down
            await holding
            loss_stop(fake, t0, "loss_key_held")
            assert fake.count("acquire") == 1  # no re-acquire on a held key
            await p.send({"t": "jog_stop"})
            t1 = time.monotonic()
            await p.jog(0.6)
            assert fake.count("acquire") == 2
            assert moves_after(fake, t1)

    run(main())


def test_failed_acquire_clears_controller():
    async def main():
        async with rig() as (fake, panel, page):
            fake.accept_acquire = False
            a = await page()
            b = await page()
            await a.jog(0.3)
            await a.wait(
                lambda m: m["t"] == "event"
                and m["text"].startswith("Could not take control"),
                what="acquire failure",
            )
            await a.send({"t": "jog_stop"})
            await asyncio.sleep(0.2)
            st = [m for m in a.of("state")][-1]
            assert st["role"] == "viewer"
            await b.jog(0.3)  # inside a's 1 s back-off
            await b.send({"t": "jog_stop"})
            await asyncio.sleep(1.2)
            await b.jog(0.3)  # after it: b tries for itself
            assert b.of("confirm") == []
            assert fake.count("acquire") == 2
            assert [m for m in a.of("state")][-1]["role"] == "viewer"

    run(main())


def test_late_grant_is_released():
    async def main():
        async with rig() as (fake, panel, page):
            fake.acquire_delay_s = 2.6  # past the panel's 2 s call timeout
            p = await page()
            await p.jog(0.3)
            await p.send({"t": "jog_stop"})
            await p.wait(
                lambda m: m["t"] == "event" and "timed out" in m["text"],
                timeout=3.0,
                what="acquire timeout",
            )
            await wait_until(lambda: fake.count("release") == 1, 3.0, "late release")
            assert fake.owner == ""
            assert fake.snapshot() == []
            assert [m for m in p.of("state")][-1]["role"] == "viewer"

    run(main())


def test_release_then_jog_moves_on_first_press():
    async def main():
        async with rig() as (fake, panel, page):
            p = await page()
            await p.jog(0.3)
            await p.send({"t": "jog_stop"})
            await asyncio.sleep(0.1)  # the stream is still open (idle close is 1 s)
            await p.send({"t": "release"})
            await wait_until(lambda: fake.count("release") == 1, 3.0, "release")
            assert "close" in fake.call_names()
            await p.send({"t": "take_control"})
            await wait_until(lambda: fake.count("acquire") == 2, 3.0, "take control")
            await p.wait(lambda m: m["t"] == "state" and m["control"]["ours"])
            t1 = time.monotonic()
            await p.jog(0.5)
            assert moves_after(fake, t1)

    run(main())


def test_disconnect_release_needs_viewer_key_up():
    """A viewer holding a key while the controller leaves must press afresh."""

    async def main():
        async with rig() as (fake, panel, page):
            a = await page()
            b = await page()
            await a.jog(0.8)
            b_jog = {**JOG, "axis": 3}
            b_holding = asyncio.ensure_future(b.jog(2.0, b_jog))
            await b.wait(lambda m: m["t"] == "confirm", what="viewer confirm")
            t0 = time.monotonic()
            await a.close()
            await wait_until(lambda: fake.count("release") == 1, 3.0, "release")
            await b_holding  # b's key stays down well past the release
            stop_latency(fake, t0, "disconnect_viewer_held")
            assert fake.count("acquire") == 1
            await b.send({"t": "jog_stop"})
            t1 = time.monotonic()
            await b.jog(0.6, b_jog)
            assert fake.count("acquire") == 2
            assert moves_after(fake, t1)

    run(main())


def test_arm_close_after_key_up_next_press_moves():
    """The arm closes the stream (a contact stop) after the key came up: the next
    press is a fresh one and moves. The page sends no jog_stop before a press."""

    async def main():
        async with rig() as (fake, panel, page):
            p = await page()
            await p.jog(0.3)
            await p.send({"t": "jog_stop"})
            await asyncio.sleep(0.1)  # the stream is still open, sending zeros
            t0 = time.monotonic()
            fake.close_stream()
            await p.wait(event_with("The arm closed the jog stream"), since=t0)
            await asyncio.sleep(0.1)
            t1 = time.monotonic()
            await p.jog(0.5)
            assert moves_after(fake, t1)
            assert fake.count("open") == 2

    run(main())


def test_arm_close_with_key_held_needs_key_up():
    async def main():
        async with rig() as (fake, panel, page):
            p = await page()
            await p.jog(0.3)
            holding = asyncio.ensure_future(p.jog(1.0))
            await asyncio.sleep(0.2)
            t0 = time.monotonic()
            fake.close_stream()
            await holding  # the key stays down through the close
            stop_latency(fake, t0, "arm_close_key_held")
            assert fake.count("open") == 1
            await p.send({"t": "jog_stop"})
            t1 = time.monotonic()
            await p.jog(0.5)
            assert moves_after(fake, t1)

    run(main())


# ---------------------------------------------------------------- 6b features


def event_with(text):
    return lambda m: m["t"] == "event" and text in m["text"]


def state_where(pred):
    return lambda m: m["t"] == "state" and pred(m)


async def planned(fake, p):
    """Start cuRobo's server and wait until the page sees planned moves."""
    fake.add_curobo()
    await p.wait(
        lambda m: (
            m["t"] in ("features", "hello") and m["features"]["planned_moves"]["ok"]
        ),
        timeout=4.0,
        what="planned_moves feature",
    )


GOAL = {"t": "goal", "kind": "preset", "name": "home", "speed": 0.3}


def goal_phase(phase):
    return state_where(lambda m: m["goal"] is not None and m["goal"]["phase"] == phase)


def test_speed_scale_lower_free_raise_needs_control():
    async def main():
        async with rig() as (fake, panel, page):
            p = await page()
            await p.wait(state_where(lambda m: m["speed_scale"] == 1.0))
            await p.send({"t": "speed_scale", "value": 0.5})
            await wait_until(lambda: fake.speed_scale == 0.5, what="lowered")
            assert fake.count("acquire") == 0
            await p.wait(state_where(lambda m: m["speed_scale"] == 0.5))
            t0 = time.monotonic()
            await p.send({"t": "speed_scale", "value": 0.8})
            await wait_until(lambda: fake.speed_scale == 0.8, what="raised")
            assert fake.count("acquire") == 1
            sets = [c.req for c in fake.snapshot("calls") if c.name == "set_parameters"]
            assert sets == [{"global_speed_scale": 0.5}, {"global_speed_scale": 0.8}]
            # The arm's refusal text reaches the page.
            await p.send({"t": "speed_scale", "value": 0.005})
            await p.wait(event_with("[0.01, 1.0]"), since=t0, what="refusal")
            assert fake.speed_scale == 0.8

    run(main())


def test_gripper_needs_control():
    async def main():
        async with rig() as (fake, panel, page):
            p = await page()
            v = await page()
            await p.send({"t": "gripper", "position": 0.7})
            await wait_until(
                lambda: any(s.topic == "/setpoint/gripper" for s in fake.snapshot()),
                what="gripper setpoint",
            )
            assert fake.count("acquire") == 1
            (g,) = [s for s in fake.snapshot() if s.topic == "/setpoint/gripper"]
            assert g.values == pytest.approx((0.7, 1.0, 0.5))
            assert g.token == fake.token and fake.owner == "arm_panel"
            # A viewer is asked first and commands nothing.
            await v.send({"t": "gripper", "position": 0.1})
            c = await v.wait(lambda m: m["t"] == "confirm", what="viewer confirm")
            assert "Another browser" in c["text"]
            await asyncio.sleep(0.2)
            assert (
                len([s for s in fake.snapshot() if s.topic == "/setpoint/gripper"]) == 1
            )

    run(main())


def test_goal_progress_and_result():
    async def main():
        async with rig() as (fake, panel, page):
            p = await page()
            await p.send(GOAL)
            await p.wait(event_with("cuRobo isn't running"), what="no planner")
            assert fake.count("acquire") == 0
            await planned(fake, p)
            await p.send({"t": "mode", "mode": "soft"})
            t0 = time.monotonic()
            await p.send(GOAL)
            await p.wait(goal_phase("executing"), since=t0, what="executing")
            run_ = await p.wait(
                state_where(
                    lambda m: m["goal"] and 0.2 < (m["goal"]["fraction"] or 0) < 0.9
                ),
                since=t0,
                what="progress",
            )
            assert run_["goal"]["kind"] == "preset"
            done = await p.wait(goal_phase("done"), since=t0, what="done")
            assert done["goal"]["status"] == "succeeded"
            (g,) = fake.goals()
            assert g.name == "goal:/go_to_preset"
            r = g.req
            assert r.preset_name == "home" and r.sender_id == "arm_panel"
            assert bytes(r.token) == fake.token
            assert r.speed_scale == pytest.approx(0.3)
            assert (r.control_mode, r.gains.profile) == (1, 1)  # soft
            # A failed goal shows the planner's error.
            fake.goal_error = (-7, "no collision-free path")
            t1 = time.monotonic()
            await p.send(GOAL)
            done = await p.wait(goal_phase("done"), since=t1, what="failed goal")
            assert done["goal"]["status"] == "failed"
            assert "no collision-free path" in done["goal"]["text"]
            assert "-7" in done["goal"]["text"]

    run(main())


def test_joint_and_pose_goal_fields():
    async def main():
        async with rig() as (fake, panel, page):
            p = await page()
            await planned(fake, p)
            fake.goal_duration_s = 0.2
            joints = [0.1, 0.2, 0.3, -1.0, 0.0, 0.5, 1.5]
            t0 = time.monotonic()
            await p.send({"t": "goal", "kind": "joints", "joints": joints, "speed": 1})
            await p.wait(goal_phase("done"), since=t0, what="joint goal")
            t1 = time.monotonic()
            pose = {"xyz": [0.4, -0.1, 0.3], "quat_xyzw": [0.0, 0.0, 0.0, 1.0]}
            await p.send(
                {
                    "t": "goal",
                    "kind": "pose",
                    "pose": pose,
                    "hold": "level",
                    "speed": 0.5,
                }
            )
            await p.wait(goal_phase("done"), since=t1, what="pose goal")
            gj, gp = fake.goals()
            assert gj.name == "goal:/go_to_joint_config"
            assert list(gj.req.target_joints) == pytest.approx(joints)
            assert (gj.req.control_mode, gj.req.gains.profile) == (0, 0)  # position
            assert gp.name == "goal:/go_to_ee_pose"
            t = gp.req.target
            assert t.header.frame_id == "arm_mount"
            assert (t.pose.position.x, t.pose.position.y, t.pose.position.z) == (
                pytest.approx(0.4),
                pytest.approx(-0.1),
                pytest.approx(0.3),
            )
            assert t.pose.orientation.w == pytest.approx(1.0)
            assert gp.req.orientation_hold == 1  # HOLD_LEVEL

    run(main())


def test_goal_cancel_on_disconnect():
    async def main():
        async with rig() as (fake, panel, page):
            p = await page()
            await planned(fake, p)
            fake.goal_duration_s = 5.0
            await p.send(GOAL)
            await p.wait(goal_phase("executing"), what="executing")
            await p.close()
            await wait_until(lambda: fake.count("cancel") == 1, what="cancel")
            await wait_until(lambda: fake.count("release") == 1, what="release")
            q = await page()
            st = await q.wait(state_where(lambda m: True))
            assert st["goal"]["phase"] == "done"
            assert st["goal"]["status"] == "canceled"

    run(main())


def test_cancel_goal_and_takeover_cancel():
    async def main():
        async with rig() as (fake, panel, page):
            a = await page()
            b = await page()
            await planned(fake, a)
            fake.goal_duration_s = 5.0
            await a.send(GOAL)
            await a.wait(goal_phase("executing"), what="executing")
            await b.send({"t": "cancel_goal"})  # a stop works from any browser
            done = await a.wait(goal_phase("done"), what="canceled")
            assert done["goal"]["status"] == "canceled"
            assert fake.count("cancel") == 1
            t1 = time.monotonic()
            await a.send(GOAL)
            await a.wait(goal_phase("executing"), since=t1, what="second goal")
            await b.send({"t": "take_control", "force": True})
            await wait_until(lambda: fake.count("cancel") == 2, what="takeover cancel")
            await a.wait(event_with("Another browser took control"), since=t1)
            done = await b.wait(goal_phase("done"), since=t1, what="canceled again")
            assert done["goal"]["status"] == "canceled"

    run(main())


def test_goal_refused_while_jogging_and_jog_refused_during_goal():
    async def main():
        async with rig() as (fake, panel, page):
            p = await page()
            await planned(fake, p)
            await p.jog(0.5)
            await p.send(GOAL)
            await p.wait(event_with("Stop jogging first"), what="goal refused")
            await p.send({"t": "jog_stop"})
            await wait_until(lambda: fake.stream == "", 3.0, "stream closed")
            await asyncio.sleep(0.1)
            assert fake.goals() == []
            fake.goal_duration_s = 1.0
            opens = fake.count("open")
            t0 = time.monotonic()
            await p.send(GOAL)
            await p.wait(goal_phase("executing"), since=t0, what="executing")
            await p.jog(1.5)  # held through the goal's end
            await p.wait(event_with("planned move is running"), since=t0)
            assert fake.count("open") == opens
            assert not moves_after(fake, t0)
            await p.wait(goal_phase("done"), since=t0, what="done")
            # The key held through the goal must come up before it jogs.
            await p.wait(event_with("Release the key to jog again"), since=t0)
            assert not moves_after(fake, t0)
            await p.send({"t": "jog_stop"})
            t1 = time.monotonic()
            await p.jog(0.5)
            assert moves_after(fake, t1)

    run(main())


def test_goal_busy_blocks_idle_release():
    async def main():
        async with rig() as (fake, panel, page):  # idle_release_s 1.0
            p = await page()
            await planned(fake, p)
            fake.goal_duration_s = 2.0
            t0 = time.monotonic()
            await p.send(GOAL)
            await p.wait(goal_phase("done"), timeout=4.0, since=t0, what="done")
            assert fake.count("release") == 0
            await asyncio.sleep(0.7)  # the idle clock restarts when the goal ends
            assert fake.count("release") == 0
            await wait_until(lambda: fake.count("release") == 1, 3.0, "idle release")

    run(main())


def test_contact_profile_refusal_text_shown():
    async def main():
        async with rig() as (fake, panel, page):
            p = await page()
            fake.contact_refusal = "loose needs a calibrated payload"
            await p.send({"t": "contact_profile", "profile": "loose"})
            await p.wait(event_with("loose needs a calibrated payload"), what="refusal")
            (c,) = [
                c for c in fake.snapshot("calls") if c.name == "set_contact_thresholds"
            ]
            assert c.req.profile == 2 and bytes(c.req.token) == fake.token
            assert fake.count("acquire") == 1
            fake.contact_refusal = ""
            await p.send({"t": "contact_profile", "profile": "sensitive"})
            await p.wait(
                state_where(
                    lambda m: m["contact"] and m["contact"]["profile"] == "sensitive"
                ),
                what="sensitive in state",
            )

    run(main())


def test_clear_faults_no_token():
    async def main():
        async with rig() as (fake, panel, page):
            p = await page()
            await p.send({"t": "clear_faults"})
            await wait_until(lambda: fake.count("clear_faults") == 1, what="clear")
            await p.wait(event_with("Faults cleared"), what="clear event")
            assert fake.count("acquire") == 0
            # Recover joint limits: only when the service exists.
            await p.send({"t": "recover_joint_limits"})
            await p.wait(event_with("isn't available"), what="unavailable")
            fake.add_trigger("/recover_joint_limits")
            await p.wait(
                lambda m: (
                    m["t"] == "features" and m["features"]["recover_joint_limits"]["ok"]
                ),
                timeout=3.0,
            )
            await p.send({"t": "recover_joint_limits"})
            await wait_until(
                lambda: fake.count("/recover_joint_limits") == 1, what="recover"
            )

    run(main())


COLLISION = {
    "version": 1,
    "frame": "arm_mount",
    "world_name": "bench",
    "sphere_buffer": 0.005,
    "spheres": [{"link": "arm_base_link", "center": [0, 0, 0.1], "radius": 0.06}],
    "world": [
        {
            "name": "table",
            "layer": "static",
            "type": "cuboid",
            "dims": [1.0, 0.6, 0.02],
            "pose": [0.5, 0.0, -0.01, 1.0, 0.0, 0.0, 0.0],
        }
    ],
}
CM_TOPIC = "/rammp_curobo/collision_model"


def test_collision_model_forwarded():
    async def main():
        async with rig() as (fake, panel, page):
            p = await page()
            assert p.of("hello")[0]["collision_model"] is None
            fake.publish_latched(CM_TOPIC, json.dumps(COLLISION))
            m = await p.wait(lambda m: m["t"] == "collision_model", what="model")
            assert m["model"] == COLLISION
            q = await page()
            assert q.of("hello")[0]["collision_model"] == COLLISION
            t0 = time.monotonic()
            fake.publish_latched(CM_TOPIC, "{not json")
            await p.wait(event_with("collision model"), since=t0, what="bad model")
            fake.publish_latched(CM_TOPIC, json.dumps({**COLLISION, "spheres": "x"}))
            await asyncio.sleep(0.3)
            assert [m for m in p.of("collision_model")] == [m]  # nothing forwarded
            moved = {**COLLISION, "world": []}
            fake.publish_latched(CM_TOPIC, json.dumps(moved))
            m2 = await p.wait(
                lambda m: m["t"] == "collision_model" and m["model"]["world"] == [],
                what="second model",
            )
            assert m2["model"]["world_name"] == "bench"
            await p.jog(0.3)  # the node is alive and still jogs
            assert any(nonzero(s) for s in fake.snapshot())

    run(main())


def urdf_with(share):
    return (
        '<robot name="r"><link name="arm_mount"/>'
        '<link name="a"><visual><geometry>'
        '<mesh filename="package://kinova_gen3_description/meshes/base.stl"/>'
        "</geometry></visual><collision><geometry>"
        f'<mesh filename="file://{share}/kinova_gen3_description/meshes/base.stl"/>'
        "</geometry></collision></link></robot>"
    )


def fake_shares(tmp_path):
    share = tmp_path / "share"
    meshes_dir = share / "kinova_gen3_description" / "meshes"
    meshes_dir.mkdir(parents=True)
    (meshes_dir / "base.stl").write_bytes(b"solid base")
    (share / "other_pkg").mkdir()
    (share / "other_pkg" / "secret.txt").write_text("secret")
    (tmp_path / "outside.txt").write_text("outside")

    def share_of(name):
        d = share / name
        return str(d) if d.is_dir() else None

    return share, share_of


def test_urdf_in_hello_rewritten(tmp_path):
    share, share_of = fake_shares(tmp_path)

    async def main():
        async with rig(share_of=share_of) as (fake, panel, page):
            p = await page()
            assert p.of("hello")[0]["urdf"] == ""
            fake.publish_latched("/arm/robot_description", urdf_with(share))
            h = await p.wait(
                lambda m: m["t"] == "hello" and m["urdf"], what="hello with urdf"
            )
            assert h["client"] == p.of("hello")[0]["client"]
            assert "package://" not in h["urdf"] and "file://" not in h["urdf"]
            assert h["urdf"].count("/pkg/kinova_gen3_description/meshes/base.stl") == 2
            q = await page()
            assert q.of("hello")[0]["urdf"] == h["urdf"]

    run(main())


async def http_get(port, target):
    r, w = await asyncio.open_connection("127.0.0.1", port)
    w.write(f"GET {target} HTTP/1.1\r\nHost: x\r\n\r\n".encode())
    data = await r.read()
    w.close()
    head, _, body = data.partition(b"\r\n\r\n")
    return int(head.split()[1]), body


def test_arm_data_subscribed_only_with_a_page():
    """The arm's 50 Hz data topics are read only while a page is connected:
    with nobody to show them to they were nearly all of the panel's idle CPU."""
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import JointState

    async def main():
        async with rig() as (fake, panel, page):
            pub = fake.create_publisher(
                JointState, "/joint_states", qos_profile_sensor_data
            )
            msg = JointState(
                name=[f"arm_joint_{i}" for i in range(1, 8)],
                position=[0.1] * 7,
                velocity=[0.0] * 7,
                effort=[0.0] * 7,
            )
            topics = ("/joint_states", "/ee_state", "/gripper_state", "/diagnostics")

            def subs():
                return [panel.count_subscribers(t) for t in topics]

            await wait_until(lambda: subs() == [0, 0, 0, 0], 2.0, "no subs idle")
            for _ in range(2):  # and again after the last page left
                p = await page()
                await wait_until(lambda: subs() == [1, 1, 1, 1], 2.0, "subs")
                t0 = time.monotonic()
                while True:
                    pub.publish(msg)
                    if any(m["q"] for t, m in p.msgs if t > t0 and m["t"] == "state"):
                        break
                    assert time.monotonic() - t0 < 3.0, "no joint data on the page"
                    await asyncio.sleep(0.02)
                await p.close()
                await wait_until(lambda: subs() == [0, 0, 0, 0], 2.0, "subs gone")
                assert panel._q is None  # no stale data for the next page
            fake.destroy_publisher(pub)

    run(main())


def test_installed_page_served():
    """The page from the installed share dir (the default static_root), as the
    image runs it: built with colcon --symlink-install, every file a symlink."""

    async def main():
        async with rig(static_root=None) as (fake, panel, page):
            p = await page()
            port = p.c.writer.get_extra_info("peername")[1]
            for path in ("/", "/app.js", "/vendor/three/build/three.module.js"):
                status, body = await http_get(port, path)
                assert status == 200 and body, path

    run(main())


def test_mesh_route_serves_file_and_404s_traversal(tmp_path):
    share, share_of = fake_shares(tmp_path)

    async def main():
        async with rig(share_of=share_of) as (fake, panel, page):
            fake.publish_latched("/arm/robot_description", urdf_with(share))
            p = await page()
            await p.wait(lambda m: m["t"] == "hello" and m["urdf"], what="urdf")
            port = p.c.writer.get_extra_info("peername")[1]
            url = "/pkg/kinova_gen3_description/meshes/base.stl"
            assert await http_get(port, url) == (200, b"solid base")
            for bad in (
                "/pkg/kinova_gen3_description/../other_pkg/secret.txt",
                "/pkg/kinova_gen3_description/%2e%2e/%2e%2e/outside.txt",
                "/pkg/kinova_gen3_description/meshes/nope.stl",
                "/pkg/other_pkg/secret.txt",  # a package the URDF doesn't name
            ):
                assert (await http_get(port, bad))[0] == 404, bad

    run(main())


def test_presets_listed():
    async def main():
        async with rig() as (fake, panel, page):
            p = await page()
            assert p.of("hello")[0]["presets"] == ["home", "rest"]
            fake.add_curobo()
            h = await p.wait(
                lambda m: m["t"] == "hello" and "pour" in m["presets"],
                timeout=4.0,
                what="hello with presets",
            )
            assert h["presets"] == ["home", "rest", "pour"]

    run(main())


def test_diag_table_at_1hz():
    async def main():
        async with rig() as (fake, panel, page):
            p = await page()
            await asyncio.sleep(3.2)
            diags = p.of("diag")
            assert 2 <= len(diags) <= 4, len(diags)
            names = {d["name"] for d in diags[-1]["items"]}
            assert "kinova_gen3_node: Arm link" in names
            item = next(d for d in diags[-1]["items"] if d["name"].endswith("Arm link"))
            assert item == {
                "name": "kinova_gen3_node: Arm link",
                "level": 0,
                "message": "cyclic at 1 kHz",
            }
            st = p.of("state")[-1]
            assert st["link"] == {"level": 0, "message": "cyclic at 1 kHz"}
            assert st["contact"]["profile"] == "default"

    run(main())


# ---------------------------------------------------------------- 6b review fixes


def test_planned_moves_needs_curobo_server():
    """The arm node's own cuRobo client must not light planned moves up."""

    async def main():
        async with rig() as (fake, panel, page):
            p = await page()
            await asyncio.sleep(1.5)  # past a discovery period
            names = {n for n, _ in panel.get_service_names_and_types()}
            assert "/rammp_curobo/plan_to_joints/_action/send_goal" in names
            assert not panel._features["planned_moves"]["ok"]
            await p.send(GOAL)
            await p.wait(event_with("cuRobo isn't running."), what="refusal")
            assert fake.goals() == [] and fake.count("acquire") == 0
            fake.add_curobo()
            await p.wait(
                lambda m: m["t"] == "features" and m["features"]["planned_moves"]["ok"],
                timeout=3.0,
                what="planned moves on",
            )

    run(main())


async def wait_arm_back(p, since):
    await p.wait(
        lambda m: m["t"] == "features" and m["features"]["arm"]["ok"],
        timeout=4.0,
        since=since,
        what="arm back",
    )


def test_arm_restart_while_jogging():
    async def main():
        async with rig() as (fake, panel, page):
            p = await page()
            await p.jog(1.0)
            holding = asyncio.ensure_future(p.jog(4.0))
            await asyncio.sleep(0.2)
            t0 = time.monotonic()
            fake.vanish()
            await p.wait(
                event_with("The arm node restarted"), timeout=4.0, since=t0, what="R11"
            )
            t_ev = time.monotonic()
            fake.restart()
            await wait_arm_back(p, t_ev)
            await holding  # the key stays down through the restart
            # The old token died with the arm node: after the restart is seen,
            # nothing more with it (no zeros, no close_stream).
            old = [s for s in fake.snapshot() if s.t >= t0 and s.token != fake.token]
            assert old and nonzero(old[0]), "the jog wasn't moving at the restart"
            assert not [s for s in old if s.t > t_ev], "old-token setpoint after"
            assert not [c for c in fake.snapshot("calls") if c.name == "close"]
            assert fake.count("acquire") == 1
            await p.send({"t": "jog_stop"})
            opens = fake.count("open")
            t1 = time.monotonic()
            await p.jog(0.6)
            assert fake.count("acquire") == 2 and fake.generation == 1
            assert fake.count("open") == opens + 1
            moved = [s for s in fake.snapshot() if s.t > t1 and nonzero(s)]
            assert moved and {s.token for s in moved} == {fake.token}

    run(main())


def test_arm_restart_mid_goal():
    async def main():
        async with rig() as (fake, panel, page):
            p = await page()
            await planned(fake, p)
            fake.goal_duration_s = 10.0
            await p.send(GOAL)
            await p.wait(goal_phase("executing"), what="executing")
            t0 = time.monotonic()
            fake.vanish()
            await p.wait(event_with("The arm node restarted"), timeout=4.0, since=t0)
            done = await p.wait(goal_phase("done"), timeout=5.0, since=t0)
            assert done["goal"]["status"] in ("canceled", "failed")
            assert fake.count("cancel") == 1
            t1 = time.monotonic()
            fake.restart()
            await wait_arm_back(p, t1)
            fake.goal_duration_s = 0.3
            t2 = time.monotonic()
            await p.send(GOAL)
            ok = await p.wait(
                state_where(
                    lambda m: m["goal"]
                    and m["goal"]["status"] == "succeeded"
                    and m["goal"]["phase"] == "done"
                ),
                timeout=4.0,
                since=t2,
                what="goal after the restart",
            )
            assert ok and fake.count("acquire") == 2 and fake.generation == 1

    run(main())


def test_shutdown_mid_goal_cancels_then_releases():
    seen = {}

    async def main():
        async with rig() as (fake, panel, page):
            seen["fake"] = fake
            p = await page()
            await planned(fake, p)
            fake.goal_duration_s = 20.0
            fake.cancel_delay_s = 3.0  # slower than the plain release wait
            await p.send(GOAL)
            await p.wait(goal_phase("executing"), what="executing")
        # leaving the rig stops the panel while the goal runs

    run(main())
    fake = seen["fake"]
    assert fake.count("cancel") == 1
    names = fake.call_names()
    assert "release" in names and names.index("cancel") < names.index("release")


def test_cancel_timeout_releases_control():
    async def main():
        async with rig(idle_release_s=30.0) as (fake, panel, page):
            p = await page()
            await planned(fake, p)
            fake.goal_duration_s = 20.0
            fake.cancel_delay_s = 30.0  # the arm never confirms the cancel
            await p.send(GOAL)
            await p.wait(goal_phase("executing"), what="executing")
            t0 = time.monotonic()
            await p.send({"t": "cancel_goal"})
            done = await p.wait(goal_phase("done"), timeout=6.0, since=t0)
            assert done["goal"]["status"] == "failed"
            assert "no result after the cancel" in done["goal"]["text"]
            # Releasing halts whatever the arm may still be running (not idle).
            await wait_until(lambda: fake.count("release") == 1, 1.0, "release")

    run(main())


def test_curobo_drop_mid_goal_cancels():
    async def main():
        async with rig() as (fake, panel, page):
            p = await page()
            await planned(fake, p)
            fake.goal_duration_s = 10.0
            fake.cancel_delay_s = 30.0  # only the cancel request is checked here
            await p.send(GOAL)
            await p.wait(goal_phase("executing"), what="executing")
            t0 = time.monotonic()
            fake.remove_curobo()
            await wait_until(lambda: fake.count("cancel") == 1, 4.0, "cancel")
            # Until the arm answers the cancel the goal is still running: jogs
            # stay blocked, and it ends only on the bounded cancel timeout.
            await asyncio.sleep(0.2)
            assert p.of("state")[-1]["goal"]["phase"] != "done"
            await p.send(JOG)
            await p.wait(event_with("A planned move is running"), since=t0)
            await p.send({"t": "jog_stop"})
            done = await p.wait(goal_phase("done"), timeout=7.0, since=t0)
            assert done["goal"]["status"] == "failed"
            assert "no result after the cancel" in done["goal"]["text"]
            assert fake.count("cancel") == 1

    run(main())


def test_curobo_drop_mid_goal_cancel_confirmed():
    async def main():
        async with rig() as (fake, panel, page):
            p = await page()
            await planned(fake, p)
            fake.goal_duration_s = 10.0
            fake.cancel_delay_s = 0.5
            await p.send(GOAL)
            await p.wait(goal_phase("executing"), what="executing")
            t0 = time.monotonic()
            fake.remove_curobo()
            done = await p.wait(goal_phase("done"), timeout=4.0, since=t0)
            assert done["goal"]["status"] == "canceled"
            assert "went away" in done["goal"]["text"]
            assert fake.count("cancel") == 1

    run(main())


def test_rejected_goal_text():
    async def main():
        async with rig() as (fake, panel, page):
            p = await page()
            await planned(fake, p)
            fake.reject_goals = True
            await p.send(GOAL)
            done = await p.wait(goal_phase("done"), what="rejected")
            assert done["goal"]["status"] == "rejected"
            assert done["goal"]["text"] == "the arm rejected the goal"

    run(main())


def test_recover_refused_while_moving():
    async def main():
        async with rig() as (fake, panel, page):
            p = await page()
            fake.add_trigger("/recover_joint_limits")
            fake.add_curobo()
            await p.wait(
                lambda m: m["t"] == "features"
                and m["features"]["recover_joint_limits"]["ok"]
                and m["features"]["planned_moves"]["ok"],
                timeout=4.0,
            )
            await p.jog(0.4)
            await p.send({"t": "recover_joint_limits"})
            await p.wait(event_with("Stop jogging first"), what="jog refusal")
            await p.send({"t": "jog_stop"})
            await wait_until(lambda: fake.stream == "", 3.0, "stream closed")
            await asyncio.sleep(0.1)
            fake.goal_duration_s = 5.0
            await p.send(GOAL)
            await p.wait(goal_phase("executing"), what="executing")
            await p.send({"t": "recover_joint_limits"})
            await p.wait(
                event_with("planned move is already running"), what="goal refusal"
            )
            await p.send({"t": "estop"})
            await asyncio.sleep(0.2)
            await p.send({"t": "recover_joint_limits"})
            await p.wait(event_with("e-stop is engaged"), what="e-stop refusal")
            assert fake.count("/recover_joint_limits") == 0

    run(main())


def test_urdf_too_large_ignored(tmp_path):
    share, share_of = fake_shares(tmp_path)

    async def main():
        async with rig(share_of=share_of) as (fake, panel, page):
            p = await page()
            fake.publish_latched("/arm/robot_description", urdf_with(share))
            await p.wait(lambda m: m["t"] == "hello" and m["urdf"], what="urdf")
            t0 = time.monotonic()
            fake.publish_latched("/arm/robot_description", "<robot/>" + " " * (2 << 20))
            await p.wait(event_with("too large"), timeout=4.0, since=t0)
            assert [h["urdf"] for h in p.of("hello")][-1].startswith('<robot name="r">')
            assert len(p.of("hello")) == 2

    run(main())
