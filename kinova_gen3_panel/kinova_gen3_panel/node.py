"""The arm_panel node: serves the page and one WebSocket, and does all ROS work.

Threading:
- asyncio runs in the main thread: the HTTP/WebSocket server, every page
  message handler, and the 20 Hz state broadcast.
- A MultiThreadedExecutor spins this node in a daemon thread: subscriptions,
  service responses, the 50 Hz jog tick, the 10 Hz e-stop tick and the 10 Hz
  housekeeping tick (each tick in its own MutuallyExclusive group).
- self._lock guards every state machine (JogStream, Control, EStop) and the
  stream/acquire/release bookkeeping. Each callback takes time.monotonic()
  inside the lock, so held() and tick() share one clock and never go backwards.
- Service calls use call_async with a bounded timeout; their handlers run once,
  under the lock. Anything for the page goes through _emit, which hands it to
  the asyncio loop with call_soon_threadsafe.
"""

import asyncio
import json
import math
import signal
import threading
import time
from pathlib import Path

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist, Vector3
from rammp_arm_interfaces.msg import (
    EeState,
    GripperState,
    JointSetpoint,
    StreamStatus,
    TwistSetpoint,
)
from rammp_arm_interfaces.srv import CloseStream, OpenStream
from rammp_common_interfaces.msg import ControlStatus
from rammp_common_interfaces.msg import EStop as EStopMsg
from rammp_common_interfaces.srv import AcquireControl, ReleaseControl
from rclpy.callback_groups import (
    MutuallyExclusiveCallbackGroup,
    ReentrantCallbackGroup,
)
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import JointState

from . import features, meshes, modes, protocol
from .control import Control, Decision, Status
from .estop import EStop, Seen
from .jog import CAPS, JogStream, jog_command
from .wsserver import PanelServer

OWNER = "arm_panel"
ARM_JOINTS = [f"arm_joint_{i}" for i in range(1, 8)]
PRESETS = ["home", "rest"]
CALL_TIMEOUT_S = 2.0
LATCHED = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)
SETPOINT = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
ESTOP = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
STREAM_STATUS = QoSProfile(
    depth=10,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)

PARAMS = {
    "host": "0.0.0.0",
    "port": 8090,
    "jog_deadman_s": 0.18,
    "jog_idle_close_s": 1.0,
    "stream_timeout_s": 0.2,
    "idle_release_s": 60.0,
    "discovery_period_s": 3.0,
    "arm_node": "/kinova_gen3_node",
}


def _f(x):
    x = float(x)
    return x if math.isfinite(x) else None


def _loss_text(who):
    return {
        "e-stop": "The arm is e-stopped; the panel lost control",
        "nobody": "The arm dropped the panel's control",
        "arm node restarted": "The arm node restarted; the panel lost control",
    }.get(who, f"{who} took the arm")


class ArmPanel(Node):
    def __init__(self, static_root=None, **kwargs):
        super().__init__("arm_panel", **kwargs)
        self.p = {k: self.declare_parameter(k, v).value for k, v in PARAMS.items()}
        if static_root is None:
            from ament_index_python.packages import get_package_share_directory

            static_root = Path(get_package_share_directory("kinova_gen3_panel")) / "web"
        self._static_root = Path(static_root)

        self._lock = threading.Lock()
        self._jog = JogStream(self.p["jog_deadman_s"], self.p["jog_idle_close_s"])
        self._control = Control(OWNER, self.p["idle_release_s"])
        self._estop = EStop(source=OWNER, clearer="mib")
        self._mode = "position"
        self._frac = 0.5
        # The stream as the arm sees it: closed / opening / open / closing.
        self._stream = "closed"
        self._stream_ctrl = ""
        self._stream_token = bytes(16)
        self._stream_seen_open = False  # last /stream_status.open
        self._stream_seen_ctrl = ""  # its controller, while open
        self._acquiring = False
        self._acquire_retry = 0.0
        self._releasing = None  # why, while a release is under way
        self._release_sent = False
        # Latest arm data, for the state broadcast.
        self._status = None
        self._q = self._qd = self._tau = None
        self._ee = None
        self._ee_quat = None
        self._gripper = None
        self._diag = {}  # status name -> (level, message, {key: value})
        self._features = {}
        self._shares = {}  # package -> share dir, for /pkg/ mesh URLs (6b fills it)

        self._loop = None
        self._server = None
        self._executor = None
        self._spin = None
        self._bcast = None
        self._deadman_h = None
        self._pages = {}  # id -> WsClient; touched only on the asyncio thread
        self._said = {}  # (client id, text) -> time, to throttle repeats
        self._said_lock = threading.Lock()  # _said is touched from both threads
        # Pages whose last jog message was a held (key down), and pages that must
        # send jog_stop (key up) before their jogs count again: set by an e-stop,
        # a control loss, the arm closing our stream, or a release.
        self._key_down = set()
        self._need_key_up = set()

        self._handlers = {
            "jog": self._on_jog,
            "jog_stop": self._on_jog_stop,
            "jog_speed": self._on_jog_speed,
            "mode": self._on_mode,
            "estop": self._on_estop_press,
            "estop_release": self._on_estop_release,
            "take_control": self._on_take,
            "takeover": self._on_take,
            "release": self._on_release,
        }
        for t in protocol.TYPES:  # 6b: goals, gripper, speed, contact, faults
            self._handlers.setdefault(t, self._not_yet)

        cb = ReentrantCallbackGroup()
        self._pub_joint = self.create_publisher(
            JointSetpoint, "/setpoint/joint_velocity", SETPOINT
        )
        self._pub_twist = self.create_publisher(
            TwistSetpoint, "/setpoint/twist", SETPOINT
        )
        self._pub_estop = self.create_publisher(EStopMsg, "/estop", ESTOP)
        self._acquire_cli = self.create_client(
            AcquireControl, "/acquire_control", callback_group=cb
        )
        self._release_cli = self.create_client(
            ReleaseControl, "/release_control", callback_group=cb
        )
        self._open_cli = self.create_client(
            OpenStream, "/open_stream", callback_group=cb
        )
        self._close_cli = self.create_client(
            CloseStream, "/close_stream", callback_group=cb
        )
        sub = self.create_subscription
        sub(
            ControlStatus,
            "/control_status",
            self._on_control_status,
            LATCHED,
            callback_group=cb,
        )
        sub(
            StreamStatus,
            "/stream_status",
            self._on_stream_status,
            STREAM_STATUS,
            callback_group=cb,
        )
        sub(EStopMsg, "/estop", self._on_estop_msg, ESTOP, callback_group=cb)
        sensor = qos_profile_sensor_data
        sub(
            JointState,
            "/joint_states",
            self._on_joint_states,
            sensor,
            callback_group=cb,
        )
        sub(EeState, "/ee_state", self._on_ee_state, sensor, callback_group=cb)
        sub(
            GripperState,
            "/gripper_state",
            self._on_gripper_state,
            sensor,
            callback_group=cb,
        )
        sub(
            DiagnosticArray,
            "/diagnostics",
            self._on_diagnostics,
            sensor,
            callback_group=cb,
        )
        self.create_timer(0.02, self._jog_tick, MutuallyExclusiveCallbackGroup())
        self.create_timer(0.1, self._estop_tick, MutuallyExclusiveCallbackGroup())
        self.create_timer(0.1, self._housekeeping, MutuallyExclusiveCallbackGroup())
        self.create_timer(self.p["discovery_period_s"], self._discover, cb)

    # ------------------------------------------------------------ lifecycle

    async def start(self) -> int:
        self._loop = asyncio.get_running_loop()
        self._server = PanelServer(
            self._static_root,
            lambda path: meshes.resolve(path, self._shares.get),
            self._on_connect,
            self._on_message,
            self._on_disconnect,
        )
        port = await self._server.start(self.p["host"], self.p["port"])
        self._executor = MultiThreadedExecutor(num_threads=4)
        self._executor.add_node(self)
        self._spin = threading.Thread(target=self._executor.spin, daemon=True)
        self._spin.start()
        self._discover()
        self._bcast = asyncio.ensure_future(self._broadcast())
        self.get_logger().info(f"panel on http://{self.p['host']}:{port}/")
        return port

    async def stop(self) -> None:
        if self._bcast:
            self._bcast.cancel()
        await self._server.stop()  # disconnects every page: the controller's releases
        with self._lock:
            self._begin_release("shutdown")
        end = time.monotonic() + CALL_TIMEOUT_S + 0.5
        while time.monotonic() < end:
            with self._lock:
                if self._releasing is None:
                    break
            await asyncio.sleep(0.02)
        if self._deadman_h:
            self._deadman_h.cancel()
        self._executor.shutdown()
        self._spin.join(2.0)

    async def run(self) -> None:
        await self.start()
        done = asyncio.Event()
        for s in (signal.SIGINT, signal.SIGTERM):
            self._loop.add_signal_handler(s, done.set)
        try:
            await done.wait()
        finally:
            await self.stop()

    # ------------------------------------------------------------ page side

    def _emit(self, to, obj) -> None:
        """Send obj to one client id, or to every page if to is None. Any thread."""
        if self._loop is None:
            return
        self._loop.call_soon_threadsafe(self._send_now, to, json.dumps(obj))

    def _send_now(self, to, text) -> None:
        if to is None:
            targets = list(self._pages.values())
        else:
            targets = [self._pages[to]] if to in self._pages else []
        for c in targets:
            asyncio.ensure_future(c.send_text(text))

    def _say(self, to, level, text, throttle=True) -> None:
        """An event; the same text to the same page at most once a second."""
        if throttle and to is not None and not self._fresh_say((to, text)):
            return
        self._emit(to, {"t": "event", "level": level, "text": text})

    def _fresh_say(self, key) -> bool:
        """True (and remembered) unless key was said in the last second."""
        now = time.monotonic()
        with self._said_lock:
            if now - self._said.get(key, -1e9) < 1.0:
                return False
            if len(self._said) > 256:
                self._said = {k: t for k, t in self._said.items() if now - t < 1.0}
            self._said[key] = now
            return True

    def _confirm(self, c, m, text) -> None:
        if not self._fresh_say((c.id, "confirm:" + text)):
            return
        self._emit(c.id, {"t": "confirm", "req": {**m, "force": False}, "text": text})

    def _role(self, cid) -> str:
        return "controller" if self._control.controller_client == cid else "viewer"

    async def _on_connect(self, c) -> None:
        self._pages[c.id] = c
        self._discover()
        with self._lock:
            hello = {
                "t": "hello",
                "client": c.id,
                "role": self._role(c.id),
                "features": self._features,
                "caps": CAPS,
                "modes": list(modes.MODES),
                "presets": list(PRESETS),
                "urdf": "",
            }
        await c.send_text(json.dumps(hello))

    def _on_message(self, c, text) -> None:
        m, why = protocol.check(text)
        if m is None:
            self._say(c.id, "warn", f"ignored: {why}")
            return
        self._handlers[m["t"]](c, m)

    def _on_disconnect(self, c, reason) -> None:
        self._pages.pop(c.id, None)
        with self._lock:
            self._key_down.discard(c.id)
            self._need_key_up.discard(c.id)
            if self._control.client_gone(c.id):
                self._begin_release("disconnect")

    async def _broadcast(self) -> None:
        while True:
            await asyncio.sleep(0.05)
            with self._lock:
                state = self._state()
                controller = self._control.controller_client
            for cid, c in list(self._pages.items()):
                state["role"] = "controller" if cid == controller else "viewer"
                try:
                    await c.send_text(json.dumps(state))
                except Exception:
                    self.get_logger().error(
                        "state send failed", throttle_duration_sec=5.0
                    )

    def _state(self) -> dict:
        s = self._status
        now = time.monotonic()
        return {
            "t": "state",
            "q": self._q,
            "qd": self._qd,
            "tau": self._tau,
            "ee": self._ee,
            "gripper": self._gripper,
            "control": {
                "owned": bool(s and s.owned),
                "owner": s.owner_id if s else "",
                "generation": s.generation if s else 0,
                "ours": self._control.holding,
                "estopped": bool(s and s.estopped),
                "arbitration": bool(s and s.arbitration_enabled),
            },
            "role": "viewer",
            "estop": {
                "state": self._estop.state,
                "clearer": self._estop.clearer_present(now),
            },
            "jog": {
                "active": self._jog.active,
                "controller": self._stream_ctrl if self._jog.active else "",
                "mode": self._mode,
                "frac": self._frac,
            },
            "speed_scale": self._speed_scale(),
            "contact": self._contact(),
            "link": self._link(),
            "goal": None,
        }

    # ------------------------------------------------------------ page messages

    def _not_yet(self, c, m) -> None:
        self._say(c.id, "info", "not implemented yet")

    def _view_only(self, c) -> bool:
        if self._control.controller_client not in (None, c.id):
            self._say(c.id, "warn", "View only: another browser has control")
            return True
        return False

    def _on_jog(self, c, m) -> None:
        with self._lock:
            now = time.monotonic()
            self._key_down.add(c.id)
            if self._estop.state in ("engaged", "releasing") or self._arm_estopped():
                # A key pressed during a stop must come up before it counts.
                self._need_key_up.add(c.id)
                self._say(c.id, "warn", "The e-stop is engaged")
                return
            if c.id in self._need_key_up:
                self._say(c.id, "warn", "Release the key to jog again")
                return
            if not self._gate(c, m, now):
                return
            values = jog_command(
                m["target"], m["axis"], m["dir"], self._frac, m["frame"], self._ee_quat
            )
            if values is None:
                self._say(c.id, "warn", "ignored: no tool pose from /ee_state yet")
                return
            self._jog.held(self._stream_key(m["target"]), values, now)
        # One tick exactly when the deadman expires, so a lost page stops on time
        # whatever the 50 Hz timer's phase. The timer still backs this up.
        if self._deadman_h:
            self._deadman_h.cancel()
        self._deadman_h = self._loop.call_later(
            self.p["jog_deadman_s"] + 0.002, self._tick_now
        )

    def _on_jog_stop(self, c, m) -> None:
        with self._lock:
            self._key_down.discard(c.id)
            self._need_key_up.discard(c.id)  # only this page's own key-up clears it
            self._stop_jog(time.monotonic())

    def _arm_estopped(self) -> bool:
        return bool(self._status and self._status.estopped)

    def _hold_keys_up(self) -> None:
        """Every key down now must come up before it moves the arm again."""
        self._need_key_up |= self._key_down

    def _on_jog_speed(self, c, m) -> None:
        with self._lock:
            if not self._view_only(c):
                self._frac = m["frac"]

    def _on_mode(self, c, m) -> None:
        with self._lock:
            if not self._view_only(c):
                self._mode = m["mode"]

    def _on_estop_press(self, c, m) -> None:
        with self._lock:
            now = time.monotonic()
            self._publish_estop(self._estop.press(now))
            self._hold_keys_up()
            self._stop_jog(now)

    def _on_estop_release(self, c, m) -> None:
        with self._lock:
            now = time.monotonic()
            self._publish_estop(self._estop.request_release(now, self._arm_estopped()))

    def _on_take(self, c, m) -> None:
        with self._lock:
            self._gate(c, m, time.monotonic())

    def _on_release(self, c, m) -> None:
        with self._lock:
            if self._view_only(c):
                return
            if not self._control.holding:
                self._say(c.id, "info", "The panel doesn't hold control")
                return
            self._begin_release("release")

    # ------------------------------------------------------------ control

    def _gate(self, c, m, now) -> bool:
        """For a message that commands the arm: True when it may act right now.

        Otherwise this asks the page to confirm, or starts the acquire (the page's
        next held message then proceeds). Lock held.
        """
        if self._releasing is not None:
            self._say(c.id, "warn", "Releasing control; try again")
            return False
        if self._acquiring:
            return False  # the pending acquire answers this one
        d, text, previous = self._control.request(c.id, m["force"], now)
        if d in (Decision.CONFIRM, Decision.VIEW_ONLY):
            self._confirm(c, m, text)
            return False
        if previous is not None:
            self._stop_jog(now)  # 6b: and cancel its goal
            self._say(previous, "warn", "Another browser took control", throttle=False)
        if d is Decision.ACQUIRE:
            if now < self._acquire_retry:  # back-off after a failed acquire
                self._control.client_gone(c.id)
                self._say(c.id, "warn", "Taking control failed; try again in a moment")
                return False
            self._acquiring = True
            self._call(
                self._acquire_cli,
                AcquireControl.Request(owner_id=OWNER),
                self._on_acquired,
                "acquire_control",
                late=self._on_late_grant,
            )
            return False
        return True

    def _on_acquired(self, resp, err) -> None:
        self._acquiring = False
        cid = self._control.controller_client
        if resp is None or not resp.accepted:
            self._acquire_retry = time.monotonic() + 1.0
            why = err or resp.message or "refused"
            self._say(cid, "error", f"Could not take control: {why}", throttle=False)
            if cid is not None and not self._control.holding:
                self._control.client_gone(
                    cid
                )  # nobody controls: no false "another browser"
            return
        self._control.acquired(bytes(int(b) for b in resp.token), int(resp.generation))
        if cid is None:  # the browser left while we were acquiring
            self._begin_release("disconnect")

    def _on_late_grant(self, resp) -> None:
        """An acquire answered after its timeout: give that grant straight back."""
        if not resp.accepted:
            return
        req = ReleaseControl.Request(token=[int(b) for b in resp.token])
        self._call(self._release_cli, req, lambda r, e: None, "release_control")
        self._say(None, "info", "Gave back a late grant of control")

    def _lost(self, who) -> None:
        """Another owner (or a restart) took the arm. Stop first, then say so."""
        self._hold_keys_up()
        self._stop_jog(time.monotonic())  # 6b: and cancel the goal
        self._say(None, "warn", _loss_text(who))

    def _begin_release(self, why) -> None:
        """Order: stop jog, zeros, close_stream, release_control. Never moves."""
        if self._releasing is not None or not self._control.holding:
            return
        self._releasing = why
        self._release_sent = False
        # Any reason (release, disconnect, idle): a key held anywhere, e.g. a
        # viewer's, must come up before it can take the freed arm and move it.
        self._hold_keys_up()
        self._stop_jog(time.monotonic())
        self._advance_release()

    def _advance_release(self) -> None:
        if self._releasing is None or self._release_sent:
            return
        if self._stream in ("opening", "closing"):
            return  # wait for the stream to settle
        if self._stream == "open":
            self._close_stream()
            return
        if not self._control.holding:  # lost meanwhile: nothing to give back
            self._releasing = None
            return
        self._release_sent = True
        req = ReleaseControl.Request(token=list(self._control.token))
        self._call(self._release_cli, req, self._on_released, "release_control")

    def _on_released(self, resp, err) -> None:
        why = self._releasing
        self._releasing = None
        self._release_sent = False
        self._control.released()
        text = {
            "idle": f"Released control after {self.p['idle_release_s']:g} s idle",
            "disconnect": "Released control: the controlling browser left",
        }.get(why, "Released control")
        self._say(None, "info", text)
        if resp is None or not resp.released:
            why = err or resp.message or "not released"
            self._say(None, "warn", f"release_control: {why}")

    def _on_control_status(self, m) -> None:
        with self._lock:
            if m.estopped and not self._arm_estopped():  # any source, e.g. the MIB
                self._hold_keys_up()
                self._stop_jog(time.monotonic())
            self._status = m
            who = self._control.on_status(
                Status(
                    m.owned, m.owner_id, m.generation, m.estopped, m.arbitration_enabled
                )
            )
            if who == "nobody" and self._release_sent:
                return  # our own release_control, seen before its reply
            if who:
                self._lost(who)

    # ------------------------------------------------------------ jog stream

    def _stream_key(self, target) -> str:
        """Controller and gains profile: a change of either reopens the stream."""
        return f"{modes.controller_for(target, self._mode)}#{modes.gains_for(self._mode)[1]}"

    def _tick_now(self) -> None:
        with self._lock:
            self._tick(time.monotonic())

    def _jog_tick(self) -> None:
        with self._lock:
            self._tick(time.monotonic())

    def _stop_jog(self, now) -> None:
        """The person let go: stop, and act on it now rather than at the next tick."""
        self._jog.stop(now)
        self._tick(now)

    def _tick(self, now) -> None:
        step = self._jog.tick(now)
        if step.kind == "send":
            if self._stream == "open":
                self._publish(step.values)
        elif step.kind == "open":
            self._open_stream(step.controller)
        elif step.kind == "close":
            self._close_stream()

    def _publish(self, values) -> None:
        token = list(self._stream_token)
        if self._stream_ctrl.startswith("joint"):
            if len(values) != 7:
                return
            self._pub_joint.publish(
                JointSetpoint(values=[float(v) for v in values], token=token)
            )
        else:
            if len(values) != 6:
                return
            v = [float(x) for x in values]
            tw = Twist(
                linear=Vector3(x=v[0], y=v[1], z=v[2]),
                angular=Vector3(x=v[3], y=v[4], z=v[5]),
            )
            self._pub_twist.publish(TwistSetpoint(twist=tw, token=token))

    def _publish_zero(self) -> None:
        self._publish((0.0,) * (7 if self._stream_ctrl.startswith("joint") else 6))

    def _open_stream(self, key) -> None:
        ctrl, profile = key.rsplit("#", 1)
        if (
            not self._control.holding
            or self._releasing is not None
            or self._stream != "closed"
            or self._estop.state in ("engaged", "releasing")
        ):
            self._jog.opened(False)
            return
        self._stream = "opening"
        self._stream_ctrl = ctrl
        self._stream_token = self._control.token
        req = OpenStream.Request(
            controller=ctrl,
            timeout_s=float(self.p["stream_timeout_s"]),
            token=list(self._stream_token),
        )
        req.gains.profile = int(profile)
        self._call(self._open_cli, req, self._on_opened, "open_stream")

    def _on_opened(self, resp, err) -> None:
        ok = resp is not None and resp.accepted
        self._jog.opened(ok)
        self._stream = "open" if ok else "closed"
        if not ok:
            if resp is not None and resp.error_code == -11:
                why = "contact stop latched; clear faults first"
            else:
                why = err or resp.message or "refused"
            self._say(self._control.controller_client, "error", f"Jog refused: {why}")
        self._advance_release()

    def _close_stream(self) -> None:
        if self._stream != "open":
            return
        self._jog.closing()  # our own close (e.g. release): closed() must not latch
        self._publish_zero()
        self._stream = "closing"
        req = CloseStream.Request(token=list(self._stream_token))
        self._call(self._close_cli, req, self._on_stream_closed, "close_stream")

    def _on_stream_closed(self, resp, err) -> None:
        self._jog.closed()
        self._stream = "closed"
        self._advance_release()

    def _on_stream_status(self, m) -> None:
        with self._lock:
            was = self._stream_seen_open and self._stream_seen_ctrl == self._stream_ctrl
            self._stream_seen_open = m.open
            self._stream_seen_ctrl = m.controller if m.open else ""
            # Only an open -> closed edge of our controller while our stream is open:
            # never while we are still opening, and not for our own close (its reply
            # does it).
            if was and not m.open and self._stream == "open":
                self._hold_keys_up()
                self._publish_zero()
                self._jog.closed()
                self._stream = "closed"
                self._say(
                    self._control.controller_client,
                    "warn",
                    "The arm closed the jog stream",
                )
                self._advance_release()

    # ------------------------------------------------------------ e-stop

    def _publish_estop(self, outs) -> None:
        for o in outs:
            msg = EStopMsg(
                state=o.state,
                source=OWNER,
                reason=o.reason,
                pub_seq=o.pub_seq,
                clear_target="",
                clear_pub_seq=0,
            )
            msg.header.stamp = self.get_clock().now().to_msg()
            self._pub_estop.publish(msg)

    def _estop_tick(self) -> None:
        with self._lock:
            self._publish_estop(self._estop.tick(time.monotonic()))

    def _on_estop_msg(self, m) -> None:
        seen = Seen(m.state, m.source, m.pub_seq, m.clear_target, m.clear_pub_seq)
        with self._lock:
            self._publish_estop(self._estop.on_message(seen, time.monotonic()))

    # ------------------------------------------------------------ housekeeping

    def _housekeeping(self) -> None:
        with self._lock:
            now = time.monotonic()
            busy = self._jog.active or self._acquiring or self._releasing is not None
            if self._control.should_idle_release(now, busy):
                self._begin_release("idle")

    def _discover(self) -> None:
        services = {n for n, _ in self.get_service_names_and_types()}
        topics = {
            n for n, _ in self.get_topic_names_and_types() if self.count_publishers(n)
        }
        f = features.discover(features.Graph(services, topics))
        with self._lock:
            if f == self._features:
                return
            was_arm = self._features.get("arm", {}).get("ok", False)
            self._features = f
            if was_arm and not f["arm"]["ok"]:
                # The arm node's generation counter restarts with it (R11).
                who = self._control.reset()
                if who:
                    self._lost(who)
        self._emit(None, {"t": "features", "features": f})

    # ------------------------------------------------------------ arm data

    def _on_joint_states(self, m) -> None:
        idx = {n: i for i, n in enumerate(m.name)}
        if not all(n in idx for n in ARM_JOINTS):
            return

        def pick(arr):
            if len(arr) != len(m.name):
                return None
            return [_f(arr[idx[n]]) for n in ARM_JOINTS]

        q, qd, tau = pick(m.position), pick(m.velocity), pick(m.effort)
        with self._lock:
            self._q, self._qd, self._tau = q, qd, tau

    def _on_ee_state(self, m) -> None:
        p, o, t, w = m.pose.position, m.pose.orientation, m.twist, m.wrench
        quat = (o.x, o.y, o.z, o.w)
        ee = {
            "pose": [_f(v) for v in (p.x, p.y, p.z, *quat)],
            "twist": [
                _f(v)
                for v in (
                    t.linear.x,
                    t.linear.y,
                    t.linear.z,
                    t.angular.x,
                    t.angular.y,
                    t.angular.z,
                )
            ],
            "wrench": [
                _f(v)
                for v in (
                    w.force.x,
                    w.force.y,
                    w.force.z,
                    w.torque.x,
                    w.torque.y,
                    w.torque.z,
                )
            ],
        }
        with self._lock:
            self._ee, self._ee_quat = ee, quat

    def _on_gripper_state(self, m) -> None:
        g = {
            "position": _f(m.position),
            "effort": _f(m.effort),
            "present": bool(m.present),
        }
        with self._lock:
            self._gripper = g

    def _on_diagnostics(self, m) -> None:
        with self._lock:
            for s in m.status:
                level = s.level[0] if isinstance(s.level, bytes) else int(s.level)
                self._diag[s.name] = (
                    level,
                    s.message,
                    {kv.key: kv.value for kv in s.values},
                )

    def _diag_named(self, suffix):
        for name, d in self._diag.items():
            if name.endswith(suffix):
                return d
        return None

    def _speed_scale(self):
        d = self._diag_named("Speed scale")
        try:
            return _f(d[2]["global_speed_scale"]) if d else None
        except (KeyError, ValueError):
            return None

    def _contact(self):
        d = self._diag_named("Contact detection")
        return (
            {"profile": d[2].get("profile", ""), "level": d[0], "message": d[1]}
            if d
            else None
        )

    def _link(self):
        d = self._diag_named("Arm link")
        return {"level": d[0], "message": d[1]} if d else None

    # ------------------------------------------------------------ service calls

    def _call(self, cli, req, handler, name, late=None) -> None:
        """call_async with a bounded timeout. handler(resp | None, err) runs once, locked.

        late(resp), if given, gets a response that arrives after the timeout.
        """
        done = []

        def finish(resp, err):
            with self._lock:
                try:
                    if not done:
                        done.append(True)
                        handler(resp, err)
                    elif late is not None and resp is not None and len(done) == 1:
                        done.append(True)  # the reply after a timeout, once
                        late(resp)
                except Exception:
                    self.get_logger().error(
                        f"{name} handler failed", throttle_duration_sec=1.0
                    )

        def on_done(fut):
            exc = fut.exception()
            finish(
                None if exc else fut.result(), f"{name} failed: {exc}" if exc else ""
            )

        cli.call_async(req).add_done_callback(on_done)
        self._loop.call_soon_threadsafe(
            self._loop.call_later, CALL_TIMEOUT_S, finish, None, f"{name} timed out"
        )


def main(args=None):
    from rclpy.signals import SignalHandlerOptions

    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = ArmPanel()
    try:
        asyncio.run(node.run())
    finally:
        # Ctrl-C under launch arrives twice (the group's and launch's own): the
        # second must not interrupt teardown.
        for s in (signal.SIGINT, signal.SIGTERM):
            signal.signal(s, signal.SIG_IGN)
        node.destroy_node()
        rclpy.try_shutdown()
