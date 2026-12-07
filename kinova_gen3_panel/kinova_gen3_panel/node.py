"""The arm_panel node: serves the page and one WebSocket, and does all ROS work.

Threading:
- asyncio runs in the main thread: the HTTP/WebSocket server, every page
  message handler, and the 20 Hz state broadcast.
- A SingleThreadedExecutor spins this node in a daemon thread: subscriptions,
  service responses, the 50 Hz jog tick (only while a stream is open or
  opening), the 10 Hz e-stop tick and the 10 Hz housekeeping tick (only while
  the panel holds control). Every callback takes self._lock and none blocks, so
  more executor threads only queued on that lock and cost CPU at every wake.
  Stops never wait for the executor: jog_stop, a disconnect and the deadman
  tick run on the asyncio thread, and the stream's timeout_s backs a stall.
- self._lock guards every state machine (JogStream, Control, EStop) and the
  stream/acquire/release bookkeeping. Each callback takes time.monotonic()
  inside the lock, so held() and tick() share one clock and never go backwards.
- Service calls use call_async with a bounded timeout; their handlers run once,
  under the lock. Anything for the page goes through _emit, which hands it to
  the asyncio loop with call_soon_threadsafe.
- Planned moves (one goal at a time) use the ActionClient futures the same way:
  every callback takes the lock and checks the goal's sequence number, and the
  send and the cancel each have a bounded wait.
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
from geometry_msgs.msg import PoseStamped, Twist, Vector3
from rammp_arm_interfaces.action import GoToEEPose, GoToJointConfig, GoToPreset
from rammp_arm_interfaces.msg import (
    EeState,
    GripperSetpoint,
    GripperState,
    JointSetpoint,
    StreamStatus,
    TwistSetpoint,
)
from rammp_arm_interfaces.srv import CloseStream, OpenStream, SetContactThresholds
from rcl_interfaces.msg import Parameter as ParameterMsg
from rcl_interfaces.msg import ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from rammp_common_interfaces.msg import ControlStatus
from rammp_common_interfaces.msg import EStop as EStopMsg
from rammp_common_interfaces.srv import AcquireControl, ReleaseControl
from rclpy.action import ActionClient
from rclpy.callback_groups import (
    MutuallyExclusiveCallbackGroup,
    ReentrantCallbackGroup,
)
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger

from . import features, meshes, modes, protocol
from .control import Control, Decision, Status
from .estop import EStop, Seen
from .jog import CAPS, JogStream, jog_command
from .wsserver import PanelServer

OWNER = "arm_panel"
ARM_JOINTS = [f"arm_joint_{i}" for i in range(1, 8)]
PRESETS = ["home", "rest"]
CALL_TIMEOUT_S = 2.0
CUROBO_PLAN = "/rammp_curobo/plan_to_joints"
MAX_URDF = 2 << 20  # bytes
LATCHED = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)
SETPOINT = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
ESTOP = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
# action_msgs/GoalStatus
GOAL_SUCCEEDED, GOAL_CANCELED = 4, 5
CONTACT = {
    "default": SetContactThresholds.Request.PROFILE_DEFAULT,
    "sensitive": SetContactThresholds.Request.PROFILE_SENSITIVE,
    "loose": SetContactThresholds.Request.PROFILE_LOOSE,
}
HOLD = {
    "none": GoToEEPose.Goal.HOLD_NONE,
    "level": GoToEEPose.Goal.HOLD_LEVEL,
    "fixed": GoToEEPose.Goal.HOLD_FIXED,
}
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
    # What the page's Close button sends: 0.9 is where the foam pads meet on Snorlax;
    # 1.0 squeezes them into the fingers.
    "gripper_closed_position": 0.9,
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
    def __init__(self, static_root=None, share_of=None, **kwargs):
        super().__init__("arm_panel", **kwargs)
        self._share_of = share_of or meshes.share_of_ament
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
        self._shares = {}  # package -> share dir, for the URDF's /pkg/ mesh URLs
        self._urdf = ""  # /arm/robot_description, mesh URLs rewritten
        self._collision = None  # cuRobo's collision model, checked
        self._presets = list(PRESETS)
        self._presets_fetch = ""  # "" / "fetching" / "done"
        self._then = None  # (client id, fn): a one-shot command waiting on an acquire
        # One planned move at a time. _goal is what the page shows (kept after it
        # ends, until the next one); callbacks of an older goal check _goal_seq.
        self._goal = None
        self._goal_seq = 0
        self._goal_active = False
        self._goal_handle = None
        self._goal_cancel = None  # why, once a cancel is asked
        self._goal_cancel_sent = False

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
            "speed_scale": self._on_speed_scale,
            "contact_profile": self._on_contact_profile,
            "gripper": self._on_gripper,
            "clear_faults": self._on_clear_faults,
            "recover_joint_limits": self._on_recover,
            "goal": self._on_goal,
            "cancel_goal": self._on_cancel_goal,
        }

        cb = ReentrantCallbackGroup()
        self._pub_joint = self.create_publisher(
            JointSetpoint, "/setpoint/joint_velocity", SETPOINT
        )
        self._pub_twist = self.create_publisher(
            TwistSetpoint, "/setpoint/twist", SETPOINT
        )
        self._pub_gripper = self.create_publisher(
            GripperSetpoint, "/setpoint/gripper", SETPOINT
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
        arm = self.p["arm_node"]
        self._set_params_cli = self.create_client(
            SetParameters, f"{arm}/set_parameters", callback_group=cb
        )
        self._get_params_cli = self.create_client(
            GetParameters, f"{arm}/get_parameters", callback_group=cb
        )
        self._contact_cli = self.create_client(
            SetContactThresholds, "/set_contact_thresholds", callback_group=cb
        )
        self._clear_cli = self.create_client(
            Trigger, "/clear_faults", callback_group=cb
        )
        self._recover_cli = self.create_client(
            Trigger, "/recover_joint_limits", callback_group=cb
        )
        self._goal_clis = {  # kind -> (action name, client)
            kind: (name, ActionClient(self, t, name, callback_group=cb))
            for kind, t, name in (
                ("preset", GoToPreset, "/go_to_preset"),
                ("joints", GoToJointConfig, "/go_to_joint_config"),
                ("pose", GoToEEPose, "/go_to_ee_pose"),
            )
        }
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
        self._cb = cb
        self._sensor_subs = []  # the arm's data topics: see _sensors
        sub(String, "/arm/robot_description", self._on_urdf, LATCHED, callback_group=cb)
        sub(
            String,
            "/rammp_curobo/collision_model",
            self._on_collision_model,
            LATCHED,
            callback_group=cb,
        )
        # Runs only while a stream is open or opening (see _tick): idle, nothing
        # to send, and its 50 wakes a second were most of the idle CPU.
        self._jog_timer = self.create_timer(
            0.02, self._jog_tick, MutuallyExclusiveCallbackGroup()
        )
        self.create_timer(0.1, self._estop_tick, MutuallyExclusiveCallbackGroup())
        self._hk_timer = self.create_timer(
            0.1, self._housekeeping, MutuallyExclusiveCallbackGroup()
        )  # runs while the panel holds control (it only idle-releases)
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
        self._executor = SingleThreadedExecutor()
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
            # A running goal is cancelled first, and the release waits for it:
            # allow the send and cancel bounds too.
            wait = (
                CALL_TIMEOUT_S + 0.5 + (3 * CALL_TIMEOUT_S if self._goal_active else 0)
            )
            self._begin_release("shutdown")
        end = time.monotonic() + wait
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

    def _hello(self, cid) -> dict:
        return {
            "t": "hello",
            "client": cid,
            "role": self._role(cid),
            "features": self._features,
            "caps": CAPS,
            "modes": list(modes.MODES),
            "presets": list(self._presets),
            "gripper_closed": min(
                1.0, max(0.0, float(self.p["gripper_closed_position"]))
            ),
            "urdf": self._urdf,
            "collision_model": self._collision,
        }

    async def _on_connect(self, c) -> None:
        self._pages[c.id] = c
        self._executor.create_task(self._sensors, True)
        self._discover()
        with self._lock:
            hello = self._hello(c.id)
            model = self._collision
        await c.send_text(json.dumps(hello))
        if model is not None:
            await c.send_text(json.dumps({"t": "collision_model", "model": model}))

    def _send_hellos(self) -> None:
        """A fresh hello to every page (the URDF or the presets changed). Loop thread."""
        with self._lock:
            out = [(c, self._hello(cid)) for cid, c in self._pages.items()]
        for c, h in out:
            asyncio.ensure_future(c.send_text(json.dumps(h)))

    def _on_message(self, c, text) -> None:
        m, why = protocol.check(text)
        if m is None:
            self._say(c.id, "warn", f"ignored: {why}")
            return
        self._handlers[m["t"]](c, m)

    def _on_disconnect(self, c, reason) -> None:
        self._pages.pop(c.id, None)
        if not self._pages:
            self._executor.create_task(self._sensors, False)
        with self._lock:
            self._key_down.discard(c.id)
            self._need_key_up.discard(c.id)
            if self._control.client_gone(c.id):
                self._begin_release("disconnect")

    async def _broadcast(self) -> None:
        last_diag = time.monotonic()
        while True:
            await asyncio.sleep(0.05)
            if not self._pages:
                continue  # nobody to send it to
            now = time.monotonic()
            with self._lock:
                state = self._state()
                controller = self._control.controller_client
                diag = None
                if now - last_diag >= 1.0:
                    last_diag = now
                    diag = json.dumps({"t": "diag", "items": self._diag_items()})
            for cid, c in list(self._pages.items()):
                state["role"] = "controller" if cid == controller else "viewer"
                try:
                    await c.send_text(json.dumps(state))
                    if diag is not None:
                        await c.send_text(diag)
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
            "goal": dict(self._goal) if self._goal else None,
        }

    # ------------------------------------------------------------ page messages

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
            if self._goal_active:
                # A key held through the goal must come up before it jogs.
                self._need_key_up.add(c.id)
                self._say(c.id, "warn", "A planned move is running; cancel it to jog")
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
            if not self._jog.active:
                self._tick(now)  # opens the stream now; the timer is stopped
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

    def _unlatch_if_no_key(self) -> None:
        """A stream that ended on us latches JogStream until a key-up. With no key
        down, the next press is already a fresh one: unlatch, or it is ignored."""
        if not self._key_down:
            self._jog.stop(time.monotonic())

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
            self._cancel_goal("e-stop pressed")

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

    def _gate(self, c, m, now, then=None) -> bool:
        """For a message that commands the arm: True when it may act right now.

        Otherwise this asks the page to confirm, or starts the acquire: the page's
        next held message then proceeds, or then() runs once the grant lands.
        Lock held.
        """
        if self._releasing is not None:
            self._say(c.id, "warn", "Releasing control; try again")
            return False
        if self._acquiring:
            if then is not None:
                self._say(c.id, "warn", "Taking control; try again in a moment")
            return False  # the pending acquire answers this one
        d, text, previous = self._control.request(c.id, m["force"], now)
        if d in (Decision.CONFIRM, Decision.VIEW_ONLY):
            self._confirm(c, m, text)
            return False
        if previous is not None:
            self._stop_jog(now)
            self._cancel_goal("another browser took control")
            self._say(previous, "warn", "Another browser took control", throttle=False)
        if d is Decision.ACQUIRE:
            if now < self._acquire_retry:  # back-off after a failed acquire
                self._control.client_gone(c.id)
                self._say(c.id, "warn", "Taking control failed; try again in a moment")
                return False
            self._acquiring = True
            self._then = (c.id, then) if then is not None else None
            self._call(
                self._acquire_cli,
                AcquireControl.Request(owner_id=OWNER),
                self._on_acquired,
                "acquire_control",
                late=self._on_late_grant,
            )
            return False
        return True

    def _command(self, c, m, do) -> None:
        """A one-shot command: do() (lock held) now, or once our acquire lands."""
        if self._gate(c, m, time.monotonic(), then=do):
            do()

    def _on_acquired(self, resp, err) -> None:
        self._acquiring = False
        then, self._then = self._then, None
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
        self._hk_timer.reset()
        if cid is None:  # the browser left while we were acquiring
            self._begin_release("disconnect")
        elif then is not None and then[0] == cid:
            then[1]()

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
        self._drop_stream()
        self._stop_jog(time.monotonic())
        self._cancel_goal(_loss_text(who))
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
        self._cancel_goal(
            {
                "disconnect": "the controlling browser left",
                "idle": "idle release",
                "shutdown": "the panel is shutting down",
                "cancel timeout": "the arm didn't confirm a cancel",
            }.get(why, "control released")
        )
        self._advance_release()

    def _advance_release(self) -> None:
        if self._releasing is None or self._release_sent:
            return
        if self._goal_active:
            return  # wait for the cancel to land (bounded: _goal_cancel_timeout)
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
            "cancel timeout": "Released control: the arm didn't confirm a cancel",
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
                self._cancel_goal("the arm is e-stopped")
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
        # The 50 Hz timer runs while JogStream or the arm's stream is not closed.
        # With both closed a tick can only open, and only a held (which ticks
        # at once in _on_jog) can make it do that.
        run = self._jog.active or self._stream != "closed"
        if run and self._jog_timer.is_canceled():
            self._jog_timer.reset()
        elif not run and not self._jog_timer.is_canceled():
            self._jog_timer.cancel()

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

    def _drop_stream(self) -> None:
        """Control was lost: forget our open stream, with no zero and no
        close_stream. Its token is no longer ours (with arbitration off, a close
        with it could close the new owner's stream). The arm halts the stream on
        the loss, and the stream's own timeout_s backs that."""
        if self._stream != "open":
            return
        self._jog.closing()  # as our own close: no latch; the key-up rule holds
        self._jog.closed()
        self._stream = "closed"

    def _publish_zero(self) -> None:
        self._publish((0.0,) * (7 if self._stream_ctrl.startswith("joint") else 6))

    def _open_stream(self, key) -> None:
        ctrl, profile = key.rsplit("#", 1)
        if (
            not self._control.holding
            or self._releasing is not None
            or self._stream != "closed"
            or self._estop.state in ("engaged", "releasing")
            or self._goal_active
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
        if ok and self._control.token != self._stream_token:
            self._drop_stream()  # control was lost while it was opening
        if not ok:
            self._unlatch_if_no_key()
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
                self._unlatch_if_no_key()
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
            if not self._control.holding:
                self._hk_timer.cancel()  # _on_acquired starts it again
                return
            now = time.monotonic()
            busy = (
                self._jog.active
                or self._acquiring
                or self._releasing is not None
                or self._goal_active
            )
            if self._control.should_idle_release(now, busy):
                self._begin_release("idle")

    def _discover(self) -> None:
        # The graph-wide list names clients too, and this node is a client of most
        # of what a feature needs: for those, only a server matched to our own
        # client counts.
        services = {n for n, _ in self.get_service_names_and_types()}
        ours = [(c.srv_name, c.service_is_ready()) for c in self.clients]
        ours += [
            (f"{name}/_action/send_goal", ac.server_is_ready())
            for name, ac in self._goal_clis.values()
        ]
        for name, ready in ours:
            services.discard(name)
            if ready:
                services.add(name)
        # The arm node is always a client of cuRobo's plan_to_joints, so its names
        # exist with cuRobo down. Only an action server publishes the status topic.
        if not self.count_publishers(CUROBO_PLAN + "/_action/status"):
            services.discard(CUROBO_PLAN + "/_action/send_goal")
        topics = {
            n for n, _ in self.get_topic_names_and_types() if self.count_publishers(n)
        }
        f = features.discover(features.Graph(services, topics))
        with self._lock:
            planned = f["planned_moves"]["ok"]
            if planned and self._presets_fetch == "":
                self._fetch_presets()  # retried each period until it answers
            if f == self._features:
                return
            was_arm = self._features.get("arm", {}).get("ok", False)
            was_planned = self._features.get("planned_moves", {}).get("ok", False)
            self._features = f
            if was_arm and not f["arm"]["ok"]:
                # The arm node's generation counter restarts with it (R11).
                who = self._control.reset()
                if who:
                    self._lost(who)
            if was_planned and not planned:
                self._presets_fetch = ""
                # The goal stays running (jogs blocked) until the arm answers the
                # cancel; the cancel timeout bounds that, then releases control.
                self._cancel_goal("the planned-move server went away")
        self._emit(None, {"t": "features", "features": f})

    # ------------------------------------------------------------ one-shot commands

    def _stopped(self, c) -> bool:
        if self._estop.state in ("engaged", "releasing") or self._arm_estopped():
            self._say(c.id, "warn", "The e-stop is engaged")
            return True
        return False

    def _on_speed_scale(self, c, m) -> None:
        with self._lock:
            cur = self._speed_scale()
            if cur is not None and m["value"] <= cur:  # lowering: no control needed
                self._set_speed_scale(c.id, m["value"])
            else:
                self._command(c, m, lambda: self._set_speed_scale(c.id, m["value"]))

    def _set_speed_scale(self, cid, value) -> None:
        v = ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=value)
        req = SetParameters.Request(
            parameters=[ParameterMsg(name="global_speed_scale", value=v)]
        )

        def done(resp, err):
            r = resp.results[0] if resp is not None and resp.results else None
            if r is not None and r.successful:
                self._say(cid, "info", f"Speed scale set to {value:g}", throttle=False)
                return
            why = err if resp is None else (r.reason if r else "") or "refused"
            self._say(cid, "error", f"Speed scale refused: {why}", throttle=False)

        self._call(self._set_params_cli, req, done, "set_parameters")

    def _on_contact_profile(self, c, m) -> None:
        with self._lock:
            self._command(c, m, lambda: self._set_contact(c.id, m["profile"]))

    def _set_contact(self, cid, name) -> None:
        req = SetContactThresholds.Request(
            profile=CONTACT[name], token=list(self._control.token)
        )

        def done(resp, err):
            if resp is not None and resp.accepted:
                self._say(cid, "info", f"Contact profile: {name}", throttle=False)
                return
            why = err if resp is None else resp.message or "refused"
            self._say(
                cid, "error", f"Contact profile {name} refused: {why}", throttle=False
            )

        self._call(self._contact_cli, req, done, "set_contact_thresholds")

    def _on_gripper(self, c, m) -> None:
        with self._lock:
            if not self._stopped(c):
                self._command(c, m, lambda: self._grip(c, m["position"]))

    def _grip(self, c, position) -> None:
        if self._stopped(c):
            return
        self._pub_gripper.publish(
            GripperSetpoint(
                position=float(position),
                speed=1.0,
                force=0.5,
                token=list(self._control.token),
            )
        )

    def _on_clear_faults(self, c, m) -> None:
        with self._lock:
            if not self._view_only(c):  # no token: the arm takes it from anyone
                self._trigger(self._clear_cli, "clear_faults", c.id, "Faults cleared")

    def _on_recover(self, c, m) -> None:
        with self._lock:
            f = self._features.get("recover_joint_limits", {})
            if not f.get("ok"):
                self._say(c.id, "warn", f.get("why") or "Not available")
                return
            if self._stopped(c):
                return
            why = self._motion_refusal()
            if why:
                self._say(c.id, "warn", why)
                return
            # It moves the arm, so it takes control first like any motion.
            self._command(
                c,
                m,
                lambda: self._trigger(
                    self._recover_cli,
                    "recover_joint_limits",
                    c.id,
                    "Joint limits recovered",
                ),
            )

    def _trigger(self, cli, name, cid, ok_text) -> None:
        def done(resp, err):
            if resp is not None and resp.success:
                text = f"{ok_text}: {resp.message}" if resp.message else ok_text
                self._say(cid, "info", text, throttle=False)
                return
            why = err if resp is None else resp.message or "failed"
            self._say(cid, "error", f"{name}: {why}", throttle=False)

        self._call(cli, Trigger.Request(), done, name)

    def _fetch_presets(self) -> None:
        self._presets_fetch = "fetching"

        def done(resp, err):
            if resp is None:
                self._presets_fetch = ""  # the next discovery asks again
                return
            self._presets_fetch = "done"  # no values: home and rest only
            v = resp.values[0] if resp.values else None
            names = (
                list(v.string_array_value)
                if v is not None and v.type == ParameterType.PARAMETER_STRING_ARRAY
                else []
            )
            presets = list(dict.fromkeys(PRESETS + names))  # home, rest always
            if presets != self._presets:
                self._presets = presets
                self._loop.call_soon_threadsafe(self._send_hellos)

        req = GetParameters.Request(names=["preset_names"])
        self._call(self._get_params_cli, req, done, "get_parameters")

    # ------------------------------------------------------------ planned moves

    def _goal_refusal(self) -> str:
        f = self._features.get("planned_moves", {})
        if not f.get("ok"):
            return f.get("why") or "Planned moves aren't available"
        return self._motion_refusal()

    def _motion_refusal(self) -> str:
        """Why a command that moves the arm can't start now, or ""."""
        if self._goal_active:
            return "A planned move is already running; cancel it first"
        if self._jog.active or self._stream != "closed":
            return (
                "Stop jogging first: the jog stream closes "
                f"{self.p['jog_idle_close_s']:g} s after the last key"
            )
        return ""

    def _on_goal(self, c, m) -> None:
        with self._lock:
            if self._stopped(c):
                return
            why = self._goal_refusal()
            if why:
                self._say(c.id, "warn", why)
                return
            self._command(c, m, lambda: self._start_goal(c, m))

    def _goal_msg(self, m):
        kind = m["kind"]
        if kind == "preset":
            g = GoToPreset.Goal(preset_name=m["name"])
        elif kind == "joints":
            g = GoToJointConfig.Goal(target_joints=[float(v) for v in m["joints"]])
        else:
            xyz, q = m["pose"]["xyz"], m["pose"]["quat_xyzw"]
            n = math.sqrt(sum(v * v for v in q))
            t = PoseStamped()
            t.header.frame_id = "arm_mount"
            t.pose.position.x, t.pose.position.y, t.pose.position.z = xyz
            o = t.pose.orientation
            o.x, o.y, o.z, o.w = (v / n for v in q)
            g = GoToEEPose.Goal(target=t, orientation_hold=HOLD[m["hold"]])
        control_mode, profile = modes.gains_for(self._mode)
        g.sender_id = OWNER
        g.token = list(self._control.token)
        g.speed_scale = float(m["speed"])
        g.control_mode = control_mode
        g.gains.profile = profile
        return g

    def _start_goal(self, c, m) -> None:
        """Lock held; also runs after an acquire, so the checks are repeated."""
        if self._stopped(c):
            return
        why = self._goal_refusal() or (
            "" if self._control.holding else "The panel doesn't hold control"
        )
        cli = self._goal_clis[m["kind"]][1]
        if not why and not cli.server_is_ready():
            why = "The planned-move server isn't ready yet; try again"
        if why:
            self._say(c.id, "warn", why)
            return
        self._goal_seq += 1
        seq = self._goal_seq
        self._goal_active = True
        self._goal_handle = None
        self._goal_cancel = None
        self._goal_cancel_sent = False
        target = {"preset": m.get("name"), "joints": "joint target"}.get(
            m["kind"], "pose target"
        )
        self._goal = {
            "kind": m["kind"],
            "phase": "sending",
            "fraction": 0.0,
            "status": "active",
            "text": f"Going to {target}",
        }
        fut = cli.send_goal_async(
            self._goal_msg(m),
            feedback_callback=lambda f: self._on_goal_feedback(seq, f),
        )
        fut.add_done_callback(lambda f: self._on_goal_sent(seq, f))
        self._later(CALL_TIMEOUT_S, self._goal_send_timeout, seq)

    def _live(self, seq) -> bool:
        return seq == self._goal_seq and self._goal_active

    def _on_goal_sent(self, seq, fut) -> None:
        with self._lock:
            exc = fut.exception()
            h = None if exc else fut.result()
            if not self._live(seq):
                if h is not None and h.accepted:
                    h.cancel_goal_async()  # accepted after we gave up on it
                return
            if h is None or not h.accepted:
                self._finish_goal(
                    "rejected",
                    f"send_goal failed: {exc}" if exc else "the arm rejected the goal",
                )
                return
            self._goal_handle = h
            if self._goal["phase"] == "sending":
                self._goal["phase"] = "planning"
            h.get_result_async().add_done_callback(
                lambda f: self._on_goal_result(seq, f)
            )
            if self._goal_cancel is not None:
                self._send_cancel()

    def _goal_send_timeout(self, seq) -> None:
        if self._live(seq) and self._goal_handle is None:
            self._finish_goal("failed", "send_goal timed out")

    def _on_goal_feedback(self, seq, msg) -> None:
        fb = msg.feedback
        with self._lock:
            if not self._live(seq):
                return
            g = self._goal
            if fb.phase in ("planning", "executing"):
                g["phase"] = fb.phase
            g["fraction"] = min(max(_f(fb.fraction_complete) or 0.0, 0.0), 1.0)
            if fb.planner_state and self._goal_cancel is None:
                g["text"] = fb.planner_state

    def _on_goal_result(self, seq, fut) -> None:
        with self._lock:
            if not self._live(seq):
                return
            exc = fut.exception()
            if exc:
                self._finish_goal("failed", f"get_result failed: {exc}")
                return
            r = fut.result()
            code, text = r.result.error_code, r.result.error_string
            if r.status == GOAL_SUCCEEDED and code == 0:
                self._goal["fraction"] = 1.0
                self._finish_goal("succeeded", text)
            elif r.status == GOAL_CANCELED:
                self._finish_goal("canceled", self._goal_cancel or text)
            else:
                self._finish_goal("failed", f"{text or 'aborted'} (error {code})")

    def _finish_goal(self, status, text) -> None:
        """The goal ended: the page sees phase "done" and the status. Lock held."""
        self._goal_active = False
        self._goal_handle = None
        self._goal.update(phase="done", status=status, text=text)
        self._control.touch(time.monotonic())  # idle counts from the goal's end
        level = {"succeeded": "info", "canceled": "warn"}.get(status, "error")
        self._say(None, level, f"Planned move {status}" + (f": {text}" if text else ""))
        self._advance_release()

    def _on_cancel_goal(self, c, m) -> None:
        with self._lock:  # a stop: any browser, no control needed
            if not self._goal_active:
                self._say(c.id, "info", "No planned move is running")
                return
            self._cancel_goal("Cancel pressed")

    def _cancel_goal(self, why) -> None:
        """Ask the arm to cancel the running goal, if any. Lock held."""
        if not self._goal_active or self._goal_cancel is not None:
            return
        self._goal_cancel = why
        self._goal["text"] = f"Canceling: {why}"
        if self._goal_handle is not None:
            self._send_cancel()  # else _on_goal_sent sends it on acceptance

    def _send_cancel(self) -> None:
        if self._goal_cancel_sent:
            return
        self._goal_cancel_sent = True
        seq = self._goal_seq
        fut = self._goal_handle.cancel_goal_async()
        fut.add_done_callback(lambda f: self._on_cancel_reply(seq, f))
        self._later(2 * CALL_TIMEOUT_S, self._goal_cancel_timeout, seq)

    def _on_cancel_reply(self, seq, fut) -> None:
        with self._lock:
            exc = fut.exception()
            if self._live(seq) and (exc or not fut.result().goals_canceling):
                self._say(
                    None,
                    "warn",
                    f"The arm refused the cancel{f': {exc}' if exc else ''}",
                )

    def _goal_cancel_timeout(self, seq) -> None:
        if self._live(seq):
            self._finish_goal("failed", "no result after the cancel")
            # It may still be running: releasing control makes the arm halt it.
            self._begin_release("cancel timeout")

    def _later(self, delay, fn, *args) -> None:
        """fn(*args) under the lock after delay, on the asyncio loop. Any thread."""

        def run():
            with self._lock:
                fn(*args)

        self._loop.call_soon_threadsafe(self._loop.call_later, delay, run)

    # ------------------------------------------------------------ URDF, collision model

    def _on_urdf(self, m) -> None:
        if len(m.data) > MAX_URDF:
            self._say(None, "warn", f"URDF ignored: too large ({len(m.data)} bytes)")
            return
        shares = meshes.known_shares(m.data, self._share_of)
        urdf = meshes.rewrite_urls(m.data, self._share_of)
        with self._lock:
            if urdf == self._urdf:
                return
            self._urdf, self._shares = urdf, shares
        self._loop.call_soon_threadsafe(self._send_hellos)

    def _on_collision_model(self, m) -> None:
        model, why = protocol.collision_model(m.data)
        if model is None:
            self._say(None, "warn", f"cuRobo's collision model ignored: {why}")
            return
        with self._lock:
            if model == self._collision:
                return
            self._collision = model
        self._emit(None, {"t": "collision_model", "model": model})

    # ------------------------------------------------------------ arm data

    def _sensors(self, on) -> None:
        """Subscribe to the arm's data topics while a page is connected (on the
        executor thread, in order). Only pages read them, and at ~150 messages a
        second they were nearly all of the panel's CPU with nobody watching."""
        if on == bool(self._sensor_subs):
            return
        if not on:
            for s in self._sensor_subs:
                self.destroy_subscription(s)
            self._sensor_subs = []
            with self._lock:  # the next page must not see this page's last data
                self._q = self._qd = self._tau = None
                self._ee = self._ee_quat = self._gripper = None
                self._diag = {}
            return
        self._sensor_subs = [
            self.create_subscription(
                t, name, fn, qos_profile_sensor_data, callback_group=self._cb
            )
            for t, name, fn in (
                (JointState, "/joint_states", self._on_joint_states),
                (EeState, "/ee_state", self._on_ee_state),
                (GripperState, "/gripper_state", self._on_gripper_state),
                (DiagnosticArray, "/diagnostics", self._on_diagnostics),
            )
        ]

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

    def _diag_items(self):
        return [
            {"name": n, "level": d[0], "message": d[1]}
            for n, d in sorted(self._diag.items())
        ]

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
