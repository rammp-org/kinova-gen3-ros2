"""End to end against a running arm_panel and kinova_gen3_node. Manual, not collected.

    python3 e2e_sim.py --port 8090 --report out.json [--trials 10]

It drives the panel over its WebSocket like the page does and watches ROS directly
(/setpoint/*, /joint_states, /control_status, /stream_status, /estop). It checks the
Done-when items it can drive, then measures the stop latency per jog case and trigger:

- t_zero: trigger -> the first all-zero setpoint on /setpoint/* (the panel's stop)
- t_still: trigger -> the first /joint_states with max|qd| < 0.01 rad/s (the driver's
  deceleration on top). Only when the joints were seen moving: the --sim arm never
  moves (SimTransport has no dynamics), so there t_still is null and every motion
  check is made on what reached the driver instead (setpoint values, the stream it
  opened, and that it did not close it).

Triggers: key release (jog_stop), tab close (WS close), network loss (the page goes
silent; timed from the last held it sent, an upper bound). Exit 1 if any t_zero > 0.20 s,
a trial is missing, anything moves after the stop, or a check fails.

Needs a sourced ROS 2 environment with rammp_* interfaces and kinova_gen3_panel, and the
same ROS_DOMAIN_ID as the panel and the arm. Meant for the sim: it jogs every joint.
"""

import argparse
import asyncio
import json
import math
import os
import statistics
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import rclpy
from rammp_arm_interfaces.msg import JointSetpoint, StreamStatus, TwistSetpoint
from rammp_arm_interfaces.srv import ListControllers
from rammp_common_interfaces.msg import ControlStatus
from rammp_common_interfaces.msg import EStop as EStopMsg
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import JointState
from ws_client import connect

ARM_JOINTS = [f"arm_joint_{i}" for i in range(1, 8)]
BOUND = 0.20  # s, the spec's stop bound
STILL = 0.01  # rad/s
MOVING = 0.05  # rad/s: the joints are seen moving
HOLD_S = 0.05  # the page's held period
CAPS = {"lin": 0.10, "ang": 0.5, "joint": 0.3}  # the spec's jog caps
MODES = ("position", "soft", "medium", "stiff")
TARGETS = {  # case -> jog message fields
    "joint": {"target": "joint", "axis": 0, "frame": "mount"},
    "ee_mount": {"target": "ee", "axis": "x", "frame": "mount"},
    "ee_tool": {"target": "ee", "axis": "z", "frame": "tool"},
}
TRIGGERS = ("key_release", "tab_close", "network_loss")
CLOSED = "The arm closed the jog stream"
LATCHED = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


# ------------------------------------------------------------------ ROS watcher


class Watch(Node):
    """Records what the arm sees, stamped with time.monotonic() on receipt."""

    def __init__(self):
        super().__init__("arm_panel_e2e")
        self.lock = threading.Lock()
        self.sp = []  # (t, "joint" | "twist", values)
        self.js = []  # (t, q, qd)
        self.cs = []  # (t, ControlStatus)
        self.ss = []  # (t, StreamStatus)
        self.es = []  # (t, EStop)
        be = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)
        sub = self.create_subscription
        sub(JointSetpoint, "/setpoint/joint_velocity", self._joint, be)
        sub(TwistSetpoint, "/setpoint/twist", self._twist, be)
        sub(JointState, "/joint_states", self._js, qos_profile_sensor_data)
        sub(ControlStatus, "/control_status", self._cs, LATCHED)
        stream_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        sub(StreamStatus, "/stream_status", self._ss, stream_qos)
        sub(EStopMsg, "/estop", self._es, be)
        self.list_cli = self.create_client(ListControllers, "/list_controllers")

    def _add(self, lst, item):
        with self.lock:
            lst.append(item)

    def _joint(self, m):
        self._add(
            self.sp, (time.monotonic(), "joint", tuple(float(v) for v in m.values))
        )

    def _twist(self, m):
        t, a = m.twist.linear, m.twist.angular
        self._add(self.sp, (time.monotonic(), "twist", (t.x, t.y, t.z, a.x, a.y, a.z)))

    def _js(self, m):
        idx = {n: i for i, n in enumerate(m.name)}
        if not all(n in idx for n in ARM_JOINTS) or len(m.velocity) != len(m.name):
            return
        q = [m.position[idx[n]] for n in ARM_JOINTS]
        qd = [m.velocity[idx[n]] for n in ARM_JOINTS]
        self._add(self.js, (time.monotonic(), q, qd))

    def _cs(self, m):
        self._add(self.cs, (time.monotonic(), m))

    def _ss(self, m):
        self._add(self.ss, (time.monotonic(), m))

    def _es(self, m):
        self._add(self.es, (time.monotonic(), m))

    def since(self, lst, t0):
        with self.lock:
            return [x for x in lst if x[0] >= t0]

    def last(self, lst):
        with self.lock:
            return lst[-1] if lst else None

    def speed(self):
        j = self.last(self.js)
        return max(abs(v) for v in j[2]) if j else math.inf

    def q(self):
        j = self.last(self.js)
        return list(j[1]) if j else None

    def owned(self):
        c = self.last(self.cs)
        return bool(c and c[1].owned)

    def estopped(self):
        c = self.last(self.cs)
        return bool(c and c[1].estopped)


def list_controllers(w: Watch):
    if not w.list_cli.wait_for_service(timeout_sec=2.0):
        return "no /list_controllers"
    fut = w.list_cli.call_async(ListControllers.Request())
    end = time.monotonic() + 2.0
    while not fut.done() and time.monotonic() < end:
        time.sleep(0.01)
    if not fut.done():
        return "/list_controllers timed out"
    return [
        {"name": c.name, "channels": list(c.channels), "available": c.available}
        for c in fut.result().controllers
    ]


# ------------------------------------------------------------------ the page


class Page:
    """One browser tab: reads everything, answers pings, sends held at 20 Hz."""

    def __init__(self, client):
        self.c = client
        self.msgs = []  # (t, dict)
        self.last_held = 0.0
        self._holder = None
        self._reader = asyncio.ensure_future(self._read())

    @classmethod
    async def open(cls, port):
        p = cls(await connect(port))
        await p.wait(lambda m: m["t"] == "hello", 3.0)
        await p.wait(lambda m: m["t"] == "state" and m["ee"], 3.0)
        return p

    async def _read(self):
        try:
            while True:
                m = await self.c.recv_json(timeout=3600)
                self.msgs.append((time.monotonic(), m))
        except (asyncio.IncompleteReadError, ConnectionError, OSError):
            pass

    async def send(self, obj):
        await self.c.send_json(obj)

    async def wait(self, pred, timeout, since=0.0):
        end = time.monotonic() + timeout
        seen = 0
        while time.monotonic() < end:
            for t, m in self.msgs[seen:]:
                if t >= since and pred(m):
                    return m
            seen = len(self.msgs)
            await asyncio.sleep(0.01)
        return None

    def events(self, since=0.0):
        return [m["text"] for t, m in self.msgs if t >= since and m["t"] == "event"]

    def state(self):
        for _t, m in reversed(self.msgs):
            if m["t"] == "state":
                return m
        return None

    def hold(self, jog):
        async def loop():
            try:
                while True:
                    await self.send({"t": "jog", **jog})
                    self.last_held = time.monotonic()
                    await asyncio.sleep(HOLD_S)
            except (ConnectionError, OSError):
                pass

        self._holder = asyncio.ensure_future(loop())

    async def unhold(self):
        if self._holder:
            self._holder.cancel()
            try:
                await self._holder
            except asyncio.CancelledError:
                pass
            self._holder = None

    async def clear_contact(self):
        """Clear faults; True if a contact stop was latched (the --sim arm trips one
        under stiff EE jogs). Asks the arm: the page's contact field is 1 Hz."""
        t0 = time.monotonic()
        await self.send({"t": "clear_faults"})
        m = await self.wait(
            lambda m: (
                m["t"] == "event"
                and ("Faults cleared" in m["text"] or "clear_faults" in m["text"])
            ),
            2.0,
            t0,
        )
        return bool(m and "contact stop cleared" in m["text"])

    async def key_up(self):
        await self.unhold()
        await self.send({"t": "jog_stop"})

    async def close(self):
        await self.unhold()
        self._reader.cancel()
        try:
            await self.c.close()
        except (ConnectionError, OSError):
            pass

    async def go_silent(self):
        """Pull the network: no more sends and no reads (no pongs either)."""
        await self.unhold()
        self._reader.cancel()

    async def drop(self):
        await self.unhold()
        self._reader.cancel()
        self.c.drop()


# ------------------------------------------------------------------ helpers


async def until(pred, timeout, step=0.01):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        v = pred()
        if v:
            return v
        await asyncio.sleep(step)
    return None


async def settle(w: Watch, timeout=5.0):
    """Wait until the arm is still and nobody holds it."""
    await until(lambda: w.speed() < STILL, timeout)
    await until(lambda: not w.owned(), timeout)


def stats(xs):
    xs = [x for x in xs if x is not None]
    if not xs:
        return {"n": 0, "p50": None, "max": None}
    return {"n": len(xs), "p50": statistics.median(xs), "max": max(xs)}


def _ms(x):
    return "   -  " if x is None else f"{x * 1000:6.1f}"


def _rot(q, v):
    """Rotate v by the quaternion q (xyzw): an independent copy of the page's math."""
    n = math.sqrt(sum(c * c for c in q))
    x, y, z, w = (c / n for c in q)
    tx, ty, tz = (
        2 * (y * v[2] - z * v[1]),
        2 * (z * v[0] - x * v[2]),
        2 * (x * v[1] - y * v[0]),
    )
    return (
        v[0] + w * tx + (y * tz - z * ty),
        v[1] + w * ty + (z * tx - x * tz),
        v[2] + w * tz + (x * ty - y * tx),
    )


def expected(jog, frac, quat):
    """The setpoint the spec asks for: 7 joint rates or a 6 arm_mount twist."""
    if jog["target"] == "joint":
        out = [0.0] * 7
        out[jog["axis"]] = jog["dir"] * frac * CAPS["joint"]
        return out
    i = ("x", "y", "z", "roll", "pitch", "yaw").index(jog["axis"])
    v = [0.0, 0.0, 0.0]
    v[i % 3] = jog["dir"] * frac * CAPS["lin" if i < 3 else "ang"]
    if jog["frame"] == "tool":
        v = list(_rot(quat, v))
    return v + [0.0] * 3 if i < 3 else [0.0] * 3 + v


class Checks:
    def __init__(self):
        self.items = []

    def add(self, name, ok, detail=""):
        status = "skipped" if ok is None else "pass" if ok else "fail"
        self.items.append({"name": name, "status": status, "detail": detail})
        print(f"[{status:7}] {name}: {detail}", flush=True)
        return ok


class Jogged:
    """What one held jog did, at the driver (setpoints, stream) and at the joints."""

    def __init__(self, w, page, jog, t0, t_up, q0, want):
        topic = "joint" if jog["target"] == "joint" else "twist"
        self.sp = [v for _t, k, v in w.since(w.sp, t0) if k == topic and any(v)]
        # The stream open at key-up: opened now, or still open from the last jog.
        last = [m for t, m in w.since(w.ss, 0.0) if t <= t_up][-1:]
        self.stream = last[0].controller if last and last[0].open else ""
        during = [
            m["text"] for t, m in page.msgs if t0 <= t <= t_up and m["t"] == "event"
        ]
        self.events = during
        # After the key-up: the --sim arm can't follow an impedance reference, so a
        # stiff one may trip the contact stop once the person let go.
        self.after = page.events(t_up)[:10]
        q1 = w.q()
        self.dq = [b - a for a, b in zip(q0, q1)]
        self.moved = max(abs(v) for v in self.dq)
        self.want = want
        err = [max(abs(a - b) for a, b in zip(v, want)) for v in self.sp]
        self.sp_ok = bool(self.sp) and max(err) < 1e-4
        self.closed_by_arm = CLOSED in self.events or any(
            "refused" in e for e in self.events
        )

    def accepted(self):
        """The driver took the jog: the right values, a stream, not closed on us."""
        return self.sp_ok and bool(self.stream) and not self.closed_by_arm

    def brief(self):
        return {
            "setpoints": len(self.sp),
            "values_ok": self.sp_ok,
            "stream": self.stream,
            "events": self.events,
            "events_after_key_up": self.after,
            "joints_moved_rad": round(self.moved, 4),
        }


async def jog_for(page, w, jog, seconds):
    """Hold a jog until it reaches the driver and seconds more, key up, wait still."""
    s = page.state()
    want = expected(jog, s["jog"]["frac"], s["ee"]["pose"][3:])
    topic = "joint" if jog["target"] == "joint" else "twist"
    t0, q0 = time.monotonic(), w.q()
    page.hold(jog)
    await until(
        lambda: any(k == topic and any(v) for _t, k, v in w.since(w.sp, t0)), 2.0
    )
    await asyncio.sleep(seconds)
    await page.key_up()
    t_up = time.monotonic()
    await until(lambda: w.speed() < STILL, 3.0)
    await asyncio.sleep(0.4)
    return Jogged(w, page, jog, t0, t_up, q0, want)


# ------------------------------------------------------------------ Done-when checks


class Run:
    def __init__(self, port, w):
        self.port, self.w = port, w
        self.ck = Checks()
        self.arm_moves = False  # set once /joint_states is seen moving under a jog

    def motion(self, name, jogs, extra_ok=True):
        """A jog check: at the driver always; at the joints only if the arm moves."""
        ok = all(j.accepted() for j in jogs) and extra_ok
        bad = [j.brief() for j in jogs if not j.accepted()]
        self.ck.add(
            f"{name} (at the driver)",
            ok,
            json.dumps(bad) if bad else f"{len(jogs)} jogs",
        )
        if any(j.moved > 0.01 for j in jogs):
            self.arm_moves = True
        return ok

    async def live_data(self):
        page = await Page.open(self.port)
        hello = next(m for _t, m in page.msgs if m["t"] == "hello")
        self.ck.add(
            "hello: URDF and the arm feature",
            bool(hello["urdf"]) and hello["features"].get("arm", {}).get("ok"),
            f"urdf {len(hello['urdf'])} chars, arm {hello['features'].get('arm')}",
        )
        t0 = time.monotonic()
        await asyncio.sleep(3.0)
        states = [m for t, m in page.msgs if t >= t0 and m["t"] == "state"]
        rate = len(states) / 3.0
        s = states[-1] if states else {}
        ok = 15.0 <= rate <= 25.0 and bool(s.get("q")) and bool(s.get("ee"))
        self.ck.add(
            "live data: state at ~20 Hz with q and ee",
            ok,
            f"{rate:.1f} Hz, q {s.get('q')}, link {s.get('link')}",
        )
        pm = hello["features"].get("planned_moves", {})
        t1 = time.monotonic()
        await page.send({"t": "goal", "kind": "preset", "name": "home", "speed": 0.2})
        await asyncio.sleep(0.5)
        ev = page.events(t1)
        acquired = [m for _t, m in self.w.since(self.w.cs, t1) if m.owned]
        self.ck.add(
            'no cuRobo: planned moves off, a goal answers "cuRobo isn\'t running."',
            not pm.get("ok") and "cuRobo isn't running." in ev and not acquired,
            f"feature {pm}, events {ev}, acquired {bool(acquired)}",
        )
        await page.close()
        await settle(self.w)

    async def joint_jog(self):
        page = await Page.open(self.port)
        await page.send({"t": "mode", "mode": "position"})
        jogs = []
        for axis in range(7):
            for d in (1, -1):
                jog = {"target": "joint", "axis": axis, "dir": d, "frame": "mount"}
                jogs.append(await jog_for(page, self.w, jog, 0.6))
        self.motion("joint jog: every joint, both ways", jogs)
        if self.arm_moves:
            bad = []
            for j, (axis, d) in zip(jogs, [(a, d) for a in range(7) for d in (1, -1)]):
                others = max(abs(v) for i, v in enumerate(j.dq) if i != axis)
                if not (d * j.dq[axis] > 0.03 and others < 0.01):
                    bad.append((axis, d, [round(v, 3) for v in j.dq]))
            self.ck.add(
                "joint jog: every joint, both ways (at the joints)",
                not bad,
                f"bad {bad}",
            )
        await page.close()
        await settle(self.w)

    async def ee_jog(self):
        page = await Page.open(self.port)
        await page.send({"t": "mode", "mode": "position"})
        await asyncio.sleep(0.2)
        for frame in ("mount", "tool"):
            jogs = []
            for axis in ("x", "y", "z", "roll", "pitch", "yaw"):
                for d in (1, -1):
                    jog = {"target": "ee", "axis": axis, "dir": d, "frame": frame}
                    jogs.append(await jog_for(page, self.w, jog, 0.5))
            quat = page.state()["ee"]["pose"][3:]
            self.motion(f"EE jog in the {frame} frame: 6 axes, both ways", jogs)
            self.ck.items[-1]["detail"] += (
                f"; tool quat xyzw {[round(c, 3) for c in quat]}"
            )
        await page.close()
        await settle(self.w)

    async def modes(self, report):
        report["list_controllers"] = list_controllers(self.w)
        page = await Page.open(self.port)
        for mode in MODES:
            await page.send({"t": "clear_faults"})
            await asyncio.sleep(0.3)
            await page.send({"t": "mode", "mode": mode})
            imp = "" if mode == "position" else "_impedance"
            res, ok = {}, True
            for name, jog in (("joint", TARGETS["joint"]), ("ee", TARGETS["ee_mount"])):
                hold = 0.5 if mode == "position" else 0.1
                await page.clear_contact()
                a = await jog_for(page, self.w, {**jog, "dir": 1}, hold)
                await page.clear_contact()
                b = await jog_for(page, self.w, {**jog, "dir": -1}, hold)
                want = ("joint_velocity" if name == "joint" else "ee_twist") + imp
                res[name] = {"+": a.brief(), "-": b.brief(), "controller": want}
                trips = sum(CLOSED in j.after for j in (a, b))
                if trips:
                    res[name]["contact_trips_after_key_up"] = trips
                ok = (
                    ok
                    and a.accepted()
                    and b.accepted()
                    and a.stream == b.stream == want
                )
            self.ck.add(f"jog in mode {mode} (at the driver)", ok, json.dumps(res))
            report.setdefault("modes", {})[mode] = res
        await page.close()
        await settle(self.w)

    async def faults_estop_handback(self):
        w = self.w
        page = await Page.open(self.port)
        t0 = time.monotonic()
        await page.send({"t": "clear_faults"})
        m = await page.wait(
            lambda m: (
                m["t"] == "event"
                and ("Faults cleared" in m["text"] or "clear_faults" in m["text"])
            ),
            3.0,
            t0,
        )
        self.ck.add(
            "clear faults", bool(m and "Faults cleared" in m["text"]), m and m["text"]
        )

        # E-stop while jogging, then release (dojo self-release: no mib on the bus).
        await page.send({"t": "mode", "mode": "position"})
        jog = {**TARGETS["joint"], "dir": 1}
        page.hold(jog)
        await until(
            lambda: any(any(v) for _t, _k, v in w.since(w.sp, time.monotonic() - 0.1)),
            3.0,
        )
        await asyncio.sleep(0.2)
        t0 = time.monotonic()
        await page.send({"t": "estop"})
        await asyncio.sleep(0.6)
        sp = w.since(w.sp, t0)
        zero = next((t for t, _k, v in sp if not any(v)), None)
        moving = [v for t, _k, v in sp if zero is not None and t > zero and any(v)]
        engaged = [
            e
            for _t, e in w.since(w.es, t0)
            if e.source == "arm_panel" and e.state == EStopMsg.STATE_ENGAGED
        ]
        self.ck.add(
            "e-stop stops a held jog",
            zero is not None
            and zero - t0 <= BOUND
            and not moving
            and w.estopped()
            and len(engaged) >= 4,
            f"t_zero {_ms(zero and zero - t0)} ms, ENGAGED from arm_panel x{len(engaged)} in 0.6 s, "
            f"/control_status.estopped {w.estopped()}, moving setpoints after {len(moving)}",
        )
        await asyncio.sleep(0.5)  # the key stays held through the e-stop
        t1 = time.monotonic()
        await page.send({"t": "estop_release"})
        cleared = await until(lambda: not w.estopped(), 3.0)
        t_clear = time.monotonic() - t1
        s = await page.wait(
            lambda m: (
                m["t"] == "state"
                and m["estop"]["state"] not in ("engaged", "releasing")
            ),
            3.0,
            t1,
        )
        await asyncio.sleep(1.0)  # still held: nothing may move until the key comes up
        held_sp = [v for _t, _k, v in w.since(w.sp, t1) if any(v)]
        ev = page.events(t1)
        self.ck.add(
            "e-stop release with no mib (dojo self-release), held key stays stopped",
            bool(cleared)
            and s is not None
            and not held_sp
            and "Release the key to jog again" in ev,
            f"/control_status.estopped cleared after {t_clear:.2f} s, panel e-stop {s and s['estop']}, "
            f"moving setpoints while held {len(held_sp)}, events {ev}",
        )
        await page.key_up()
        a = await jog_for(page, w, jog, 0.5)
        self.motion("jogs again after key up", [a])
        await jog_for(page, w, {**jog, "dir": -1}, 0.5)

        t2 = time.monotonic()
        await page.send({"t": "release"})
        freed = await until(lambda: not w.owned(), 3.0)
        s = await page.wait(
            lambda m: m["t"] == "state" and not m["control"]["ours"], 3.0, t2
        )
        ev = page.events(t2)
        c = w.last(w.cs)[1]
        self.ck.add(
            "hand back (release_control)",
            bool(freed) and s is not None and "Released control" in ev,
            f"/control_status owned {c.owned} owner {c.owner_id!r}, events {ev}",
        )
        await page.close()
        await settle(w)


# ------------------------------------------------------------------ stop latency


async def trial(port, w, mode, case, trigger, d, at_speed_s):
    jog = {**TARGETS[case], "dir": d}
    topic = "joint" if TARGETS[case]["target"] == "joint" else "twist"
    page = await Page.open(port)
    cleared = await page.clear_contact()
    await page.send({"t": "mode", "mode": mode})
    t_start = time.monotonic()
    page.hold(jog)
    first = await until(
        lambda: next(
            (t for t, k, v in w.since(w.sp, t_start) if k == topic and any(v)), None
        ),
        3.0,
    )
    if not first:
        ev = page.events(t_start)
        await page.drop()
        await settle(w)
        return {"error": f"no setpoint; events {ev}"}
    await asyncio.sleep(at_speed_s)
    js_moved = any(max(map(abs, qd)) > MOVING for _t, _q, qd in w.since(w.js, first))
    if CLOSED in page.events(t_start):
        await page.drop()
        await settle(w)
        return {
            "error": "the arm closed the stream before the trigger",
            "events": page.events(t_start),
        }
    if trigger == "key_release":
        await page.unhold()
        t0 = time.monotonic()
        await page.send({"t": "jog_stop"})
    elif trigger == "tab_close":
        await page.unhold()
        t0 = time.monotonic()
        await page.close()
    else:
        await page.go_silent()
        t0 = page.last_held  # the network went between this held and the next
    await asyncio.sleep(1.5)
    sp = [(t, v) for t, k, v in w.since(w.sp, t0) if k == topic]
    zero = next((t for t, v in sp if not any(v)), None)
    after = [v for t, v in sp if zero is not None and t > zero and any(v)]
    still = next(
        (t for t, _q, qd in w.since(w.js, t0) if max(map(abs, qd)) < STILL), None
    )
    if trigger == "key_release":
        await page.close()
    elif trigger == "network_loss":
        await page.drop()
    await settle(w)
    probe = await Page.open(port)  # did the contact stop trip after the stop?
    tripped = await probe.clear_contact()
    await probe.close()
    await settle(w)
    return {
        "t_zero": None if zero is None else zero - t0,
        "t_still": None if (still is None or not js_moved) else still - t0,
        "joints_moved": js_moved,
        "moved_after": len(after),
        "cleared_contact_first": cleared,
        "contact_trip_after": tripped,
        # Over the bound: every setpoint around the stop, ms after the trigger.
        "trace": None
        if zero is None or zero - t0 <= BOUND
        else [
            (round((t - t0) * 1000, 2), any(v))
            for t, k, v in w.since(w.sp, t0 - 0.1)
            if t < t0 + 0.3
        ],
    }


async def latency(port, w, trials, modes, cases, at_speed_s, triggers=TRIGGERS):
    out = {}
    for mode in modes:
        for case in cases:
            for trig in triggers:
                rows = []
                for i in range(trials):
                    r = await trial(
                        port, w, mode, case, trig, 1 if i % 2 == 0 else -1, at_speed_s
                    )
                    if "error" in r and "closed the stream" in r["error"]:
                        rows.append(r)  # a contact stop: clear it and retry once
                        await clear_faults(port)
                        r = await trial(
                            port,
                            w,
                            mode,
                            case,
                            trig,
                            1 if i % 2 == 0 else -1,
                            at_speed_s,
                        )
                    rows.append(r)
                ok = [r for r in rows if "error" not in r]
                key = f"{mode}/{case}/{trig}"
                out[key] = {
                    "t_zero": stats([r["t_zero"] for r in ok]),
                    "t_still": stats([r["t_still"] for r in ok]),
                    "joints_moved": any(r["joints_moved"] for r in ok),
                    "moved_after": sum(r["moved_after"] for r in ok),
                    "contact_trips_after": sum(r["contact_trip_after"] for r in ok),
                    "errors": [r["error"] for r in rows if "error" in r],
                    "trials": rows,
                }
                z, s = out[key]["t_zero"], out[key]["t_still"]
                print(
                    f"  {key:34} t_zero p50 {_ms(z['p50'])} max {_ms(z['max'])} ms  "
                    f"t_still p50 {_ms(s['p50'])} max {_ms(s['max'])} ms  "
                    f"n {z['n']}/{trials} moved_after {out[key]['moved_after']} "
                    f"errors {len(out[key]['errors'])}",
                    flush=True,
                )
    return out


async def clear_faults(port):
    page = await Page.open(port)
    await page.send({"t": "clear_faults"})
    await page.wait(lambda m: m["t"] == "event", 2.0)
    await page.close()


# ------------------------------------------------------------------ main


def write_report(path, report):
    with open(path, "w") as f:
        json.dump(report, f, indent=1, default=str)


async def amain(args, w):
    report = {"port": args.port, "trials": args.trials, "started": time.time()}
    await until(lambda: w.last(w.js) and w.last(w.cs), 10.0)
    report["arbitration_enabled"] = bool(w.last(w.cs)[1].arbitration_enabled)
    print(f"arbitration_enabled={report['arbitration_enabled']}", flush=True)
    run = Run(args.port, w)
    await clear_faults(args.port)  # a contact stop left latched by an earlier run
    if not args.latency_only:
        await run.live_data()
        await run.joint_jog()
        await run.ee_jog()
        await run.modes(report)
        await run.faults_estop_handback()
        run.ck.add(
            "joints move during a jog (/joint_states)",
            True if run.arm_moves else None,
            ""
            if run.arm_moves
            else "the --sim arm never moves: SimTransport has no dynamics",
        )
    modes = args.modes.split(",")
    lat = (
        {}
        if args.trials == 0
        else await latency(
            args.port,
            w,
            args.trials,
            modes,
            args.cases.split(","),
            args.at_speed_s,
            args.triggers.split(","),
        )
    )
    report["checks"] = run.ck.items
    report["latency"] = lat
    t_zero = [
        r["t_zero"]["max"] for r in lat.values() if r["t_zero"]["max"] is not None
    ]
    t_still = [
        r["t_still"]["max"] for r in lat.values() if r["t_still"]["max"] is not None
    ]
    report["max_t_zero"] = max(t_zero, default=None)
    report["max_t_still"] = max(t_still, default=None)
    report["failures"] = {
        "checks": [c["name"] for c in run.ck.items if c["status"] == "fail"],
        "t_zero_over_bound": [
            k for k, r in lat.items() if (r["t_zero"]["max"] or 0) > BOUND
        ],
        "missing_trials": [k for k, r in lat.items() if r["t_zero"]["n"] < args.trials],
        "moved_after_stop": [k for k, r in lat.items() if r["moved_after"]],
    }
    if args.report:
        write_report(args.report, report)
    print(json.dumps(report["failures"]), flush=True)
    print(
        f"max t_zero {_ms(report['max_t_zero'])} ms, max t_still {_ms(report['max_t_still'])} ms",
        flush=True,
    )
    return 1 if any(report["failures"].values()) else 0


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--port", type=int, default=8090)
    ap.add_argument("--report", default="")
    ap.add_argument("--trials", type=int, default=10)
    ap.add_argument("--modes", default=",".join(MODES), help="latency: modes to run")
    ap.add_argument("--cases", default=",".join(TARGETS), help="latency: jog cases")
    ap.add_argument("--triggers", default=",".join(TRIGGERS), help="latency: triggers")
    ap.add_argument(
        "--at-speed-s",
        type=float,
        default=0.4,
        help="latency: hold this long after the first moving setpoint before the trigger",
    )
    ap.add_argument("--latency-only", action="store_true")
    args = ap.parse_args()
    rclpy.init()
    w = Watch()
    ex = SingleThreadedExecutor()
    ex.add_node(w)
    threading.Thread(target=ex.spin, daemon=True).start()
    try:
        code = asyncio.run(amain(args, w))
    finally:
        ex.shutdown()
        w.destroy_node()
        rclpy.try_shutdown()
    sys.exit(code)


if __name__ == "__main__":
    main()
