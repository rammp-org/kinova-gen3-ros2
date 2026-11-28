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

    async def wait(self, pred, timeout=3.0, what="message"):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            for _, m in self.msgs:
                if pred(m):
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
async def rig(**params):
    params = {
        "host": "127.0.0.1",
        "port": 0,
        "idle_release_s": 1.0,
        "discovery_period_s": 1.0,
        **params,
    }
    fake = FakeArm()
    fexec = MultiThreadedExecutor(num_threads=2)
    fexec.add_node(fake)
    th = threading.Thread(target=fexec.spin, daemon=True)
    th.start()
    panel = ArmPanel(
        static_root=WEB,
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
            lambda: all(c.service_is_ready() for c in panel.clients)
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
            stop_latency(fake, t0, "control_loss")
            await p.wait(
                lambda m: m["t"] == "event" and m["text"] == "x took the arm",
                what="loss event",
            )
            assert fake.count("acquire") == 1
            assert fake.owner == "x"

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


def test_not_implemented_messages_answer():
    async def main():
        async with rig() as (fake, panel, page):
            p = await page()
            await p.send({"t": "gripper", "position": 0.5})
            e = await p.wait(lambda m: m["t"] == "event", what="event")
            assert e["text"] == "not implemented yet"
            assert fake.snapshot() == [] and fake.count("acquire") == 0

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
            stop_latency(fake, t0, "loss_key_held")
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
