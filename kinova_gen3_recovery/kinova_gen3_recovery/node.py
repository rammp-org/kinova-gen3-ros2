"""The `arm_recovery` system engine node: rclpy wiring around RecoveryEngine.

Modelled on rammp-orchestrator's reference `ros/system_engine_node.py`:
registers with the orchestrator as the engine that recovers the "arm" domain,
re-registers every 5 s, serves `~/execute_action` and `~/hibernate`, and talks
to the UI bridge directly for its panel. Arm health comes from /diagnostics;
manual commands use the execute goal token.
"""

from __future__ import annotations

import json
import threading
import time
from functools import partial

import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile

from action_msgs.msg import GoalStatus
from rammp_arm_interfaces.action import GoToPreset
from rammp_arm_interfaces.msg import GripperSetpoint
from diagnostic_msgs.msg import DiagnosticArray
from rammp_common_interfaces.msg import ControlStatus
from rammp_common_interfaces.srv import AcquireControl
from std_srvs.srv import Trigger
from rammp_orchestrator_interfaces.action import ExecuteAction
from rammp_orchestrator_interfaces.msg import Result, SystemCapabilityManifest
from rammp_orchestrator_interfaces.srv import (
    GetWorldState,
    Hibernate,
    RegisterSystemEngine,
    WriteWorldState,
)
from rammp_ui_bridge_interfaces.action import RequestUserInput

from .engine import Outcome, RecoveryEngine
from .health import health_from_diagnostics

ENGINE_ID = "arm_recovery"
DIAG_STALE_S = 5.0  # a task not heard from for this long counts as missing
CALL_TIMEOUT_S = 10.0  # orchestrator / UI bridge round trips
PANEL_RETRY_S = 2.0  # re-open a panel the bridge rejected or aborted


def _wait(future, timeout_s, cancelled=lambda: False):
    start = time.monotonic()
    while (
        not future.done() and time.monotonic() - start < timeout_s and not cancelled()
    ):
        time.sleep(0.01)
    return future.result() if future.done() else None


class _Done:
    """A step that could not be sent; it 'replies' at once."""

    def __init__(self, reply):
        self._reply = reply

    def done(self):
        return True

    def result(self):
        return self._reply


class _TriggerCall:
    def __init__(self, future):
        self._future = future

    def done(self):
        return self._future.done()

    def result(self):
        r = self._future.result()
        return (False, "no reply") if r is None else (r.success, r.message)


def _outcome(future):
    """A finished future's result, None if the call failed instead."""
    try:
        return future.result()
    except Exception:
        return None


class _HomeCall:
    """Track acceptance and execution, including cancellation before acceptance.

    Nothing here waits: if the server goes away, the goal or its result never
    arrives and done() stays false. The engine bounds each stage, and a cancel
    asked for by then still reaches a goal that is accepted late."""

    def __init__(self, future):
        self._goal = future
        self._result = None
        self._cancelled = False

    def _handle(self):
        return _outcome(self._goal) if self._goal.done() else None

    def accepted(self):
        handle = self._handle()
        return handle is not None and handle.accepted

    def done(self):
        if not self._goal.done():
            return False
        if not self.accepted():
            return True
        if self._result is None:
            self._result = self._handle().get_result_async()
        return self._result.done()

    def result(self):
        if self._result is None:
            return False, "Home move was rejected."
        response = _outcome(self._result)
        if response is None:
            return False, "Home move did not report its result."
        if (
            response.status == GoalStatus.STATUS_SUCCEEDED
            and response.result.error_code == 0
        ):
            return True, "Home move complete."
        if response.status == GoalStatus.STATUS_CANCELED:
            return False, response.result.error_string or "Home move stopped."
        return False, response.result.error_string or "Home move did not finish."

    def cancel(self):
        if self._cancelled or (self._result is not None and self._result.done()):
            return
        self._cancelled = True

        def cancel_accepted(future):
            handle = _outcome(future)
            if handle is not None and handle.accepted:
                handle.cancel_goal_async()

        # Fires for a goal already accepted, else once the server answers.
        self._goal.add_done_callback(cancel_accepted)


class _Panel:
    """The engine's one RequestUserInput goal on the UI bridge, under the execute
    goal's token. A button press ends the goal; poll_button() hands it over.

    show() and cancel() only record which panel is wanted; _sync() moves the
    bridge towards it one step at a time, from the engine's poll and from every
    reply. Nothing waits on a reply, so a late one still reaches its callback:
    a goal the bridge accepts after its panel was replaced is cancelled rather
    than left open there, and a press on it is dropped."""

    def __init__(self, node, client, token):
        self._node, self._client, self._token = node, client, token
        self._lock = threading.Lock()
        self._wanted = None  # the panel that should be up, None after a tap/cancel
        self._gen = 0  # one per show()/cancel(): a goal from an earlier one is stale
        self._handle = None  # the goal open on the bridge
        self._handle_gen = 0
        self._cancel_at = 0.0  # when to ask (again) for a stale goal to end
        self._call = None  # the send or acquire still waiting for its reply
        self._call_since = 0.0
        self._pending = None  # a press on the wanted panel, not polled yet
        self._retry_at = 0.0
        self._restarts = node.bridge_restarts()
        self._regrant = False  # the bridge restarted: ui_control is gone
        self._idle = threading.Event()  # nothing open or being sent
        self._idle.set()

    def show(self, panel):
        with self._lock:
            self._wanted, self._pending = panel, None
            self._gen += 1
            self._retry_at = 0.0
        self._sync()

    def poll_button(self):
        self._sync()
        with self._lock:
            button, self._pending = self._pending, None
        return button

    def cancel(self):
        with self._lock:
            self._wanted = self._pending = None
            self._gen += 1
        # The bridge takes no other goal until this one has really ended.
        deadline = time.monotonic() + CALL_TIMEOUT_S
        while True:
            self._sync()
            if self._idle.wait(0.05) or time.monotonic() >= deadline:
                return

    def _sync(self):
        """One step towards the wanted panel. Never blocks."""
        step = None
        with self._lock:
            now = time.monotonic()
            self._note_restart()
            if self._call is not None and now - self._call_since >= CALL_TIMEOUT_S:
                self._call = None  # given up on; its reply still gets handled
            if self._handle is not None:
                if self._handle_gen != self._gen and now >= self._cancel_at:
                    self._cancel_at = now + CALL_TIMEOUT_S
                    step = self._handle.cancel_goal_async
            elif (
                self._call is None
                and self._wanted is not None
                and now >= self._retry_at
            ):
                call = self._call = object()
                self._call_since = now
                if self._regrant:
                    step = partial(self._acquire, call)
                else:
                    step = partial(
                        self._send,
                        call,
                        self._wanted,
                        self._gen,
                        self._token,
                        self._restarts,
                    )
            self._settle()
        if step is not None:
            step()

    def _note_restart(self):
        """Lock held. A new bridge process has neither our goal nor the
        ui_control grant the orchestrator pushed (rammp-UI-bridge
        NODE_INTERFACE.md); there is nothing left to cancel on the old one."""
        restarts = self._node.bridge_restarts()
        if restarts == self._restarts:
            return
        self._node.get_logger().warning("UI bridge restarted; re-opening the panel")
        self._restarts = restarts
        self._handle = self._call = None
        self._regrant = True
        self._retry_at = 0.0

    def _settle(self):
        if self._handle is None and self._call is None:
            self._idle.set()
        else:
            self._idle.clear()

    def _failed(self, call, why):
        with self._lock:
            if self._call is call:
                self._call = None
                self._retry_at = time.monotonic() + PANEL_RETRY_S
            self._settle()
        self._node.get_logger().warning(f"{why}; retrying", throttle_duration_sec=10.0)

    def _acquire(self, call):
        """Engines get ui_control from the orchestrator, never from the bridge
        (AcquireControl.srv). It replies with the token the bridge now holds."""
        client = self._node.ui_acquire_client
        if not client.service_is_ready():
            return self._failed(
                call, "orchestrator acquire_ui_control is not available"
            )
        client.call_async(AcquireControl.Request(owner_id=ENGINE_ID)).add_done_callback(
            lambda f: self._on_grant(call, f)
        )

    def _on_grant(self, call, future):
        try:
            reply = future.result()
        except Exception:
            reply = None
        if reply is None or not reply.accepted:
            return self._failed(call, "ui_control was not granted")
        with self._lock:
            if self._call is not call:
                return  # given up on: the acquire sent since decides the token
            self._call = None
            self._token, self._regrant = bytes(reply.token), False
            self._settle()
        self._sync()

    def _send(self, call, panel, gen, token, restarts):
        if not self._client.server_is_ready():
            return self._failed(call, "UI bridge request_user_input is not available")
        request = {
            "panel_json": json.dumps(panel),
            "objects": [],
            "selected_instance_id": "",
        }
        goal = RequestUserInput.Goal(
            engine_id=ENGINE_ID,
            token=list(token),
            request_json=json.dumps(request),
        )
        self._client.send_goal_async(goal).add_done_callback(
            lambda f: self._on_sent(call, gen, restarts, f)
        )

    def _on_sent(self, call, gen, restarts, future):
        try:
            handle = future.result()
        except Exception:
            handle = None
        if handle is None or not handle.accepted:
            return self._failed(call, "UI bridge did not accept the panel")
        with self._lock:
            self._note_restart()
            if self._call is call:
                self._call = None
            # Not ours to keep: a retry already got through, or the bridge
            # restarted since. Cancelled so it cannot stay open unwatched.
            stray = self._handle is not None or restarts != self._restarts
            if not stray:
                # Kept even if its panel was replaced meanwhile: _sync() then
                # cancels it and opens the wanted one once it has ended.
                self._handle, self._handle_gen, self._cancel_at = handle, gen, 0.0
            self._settle()
        if stray:
            handle.cancel_goal_async()
            return
        handle.get_result_async().add_done_callback(
            lambda f: self._on_result(handle, gen, f)
        )
        self._sync()

    def _on_result(self, handle, gen, future):
        try:
            result = json.loads(future.result().result.result_json or "{}")
        except Exception:  # a dead goal reads as no answer
            result = {}
        with self._lock:
            if self._handle is not handle:
                return  # the bridge restarted under it
            self._handle = None
            # A press on a panel replaced or cancelled since is not handed over.
            if gen == self._gen:
                if result.get("status") == "button":
                    self._pending = result.get("button_id", "")
                    self._wanted = None
                else:  # the bridge ended it: put it back up
                    self._retry_at = time.monotonic() + PANEL_RETRY_S
                    self._node.get_logger().warning(
                        f"UI bridge ended the panel: {result.get('reason', '')}"
                    )
            self._settle()
        self._sync()


class _Ports:
    """RecoveryEngine's ports for one execute goal."""

    def __init__(self, node, panel, goal_handle):
        self._node, self._panel, self._goal_handle = node, panel, goal_handle
        self._token = list(bytes(goal_handle.request.token))

    def health(self):
        return health_from_diagnostics(self._node.latest_statuses())

    def show(self, panel):
        self._panel.show(panel)

    def cancel_panel(self):
        self._panel.cancel()

    def poll_button(self):
        return self._panel.poll_button()

    def clear_faults(self):
        return self._node.trigger(self._node.clear_client, "clear_faults")

    def recover_joint_limits(self):
        return self._node.trigger(self._node.recover_client, "recover_joint_limits")

    def set_gripper(self, closed):
        pub = self._node.gripper
        if not pub.get_subscription_count():
            return "Gripper command unavailable."
        pub.publish(
            GripperSetpoint(
                position=float(closed),
                speed=0.5,
                force=0.5,
                token=self._token,
            )
        )
        return "Close command sent." if closed else "Open command sent."

    def go_home(self, *, hold_level: bool):
        client = self._node.home_client
        if not client.server_is_ready():
            return _Done((False, "Home move is unavailable."))
        goal = GoToPreset.Goal(
            preset_name="home",
            orientation_hold=GoToPreset.Goal.HOLD_LEVEL
            if hold_level
            else GoToPreset.Goal.HOLD_NONE,
            sender_id=ENGINE_ID,
            token=self._token,
        )
        # Kept on the node: the move can outlive this session.
        self._node.home_call = _HomeCall(client.send_goal_async(goal))
        return self._node.home_call

    def cancel_home(self):
        if self._node.home_call is not None:
            self._node.home_call.cancel()

    def unsettled_home(self):
        call = self._node.home_call
        return None if call is None or call.done() else call

    def forget_home(self):
        # A cancel already asked for still reaches a goal accepted late.
        self._node.home_call = None

    def progress(self, phase, pct, message):
        feedback = ExecuteAction.Feedback()
        feedback.progress.phase = phase
        feedback.progress.pct = pct
        feedback.progress.message = message
        feedback.progress.pausable = False
        self._goal_handle.publish_feedback(feedback)
        self._node.get_logger().info(f"[arm] {phase}: {message}")

    def write_arm_normal(self, cancelled):
        return self._node.write_arm_normal(cancelled)

    def now(self):
        return time.monotonic()

    def sleep(self, s):
        time.sleep(s)


class ArmRecoveryNode(Node):
    def __init__(self):
        super().__init__(ENGINE_ID)
        cbg = ReentrantCallbackGroup()
        self._lock = threading.Lock()
        self._statuses = {}  # task name -> (receive time, status dict)
        self._executing = False  # the one session slot: _on_goal to _on_execute's end
        # The last home move sent. It outlives its session: until it reports
        # its end, or the operator says the arm is still, no session commands.
        self.home_call = None
        self._ui_generation = None
        self._ui_restarts = 0
        self._hibernate = threading.Event()
        self._last_registration_ok = None

        self.create_subscription(
            DiagnosticArray,
            "/diagnostics",
            self._on_diagnostics,
            10,
            callback_group=cbg,
        )
        self.clear_client = self.create_client(
            Trigger, "/clear_faults", callback_group=cbg
        )
        self.recover_client = self.create_client(
            Trigger, "/recover_joint_limits", callback_group=cbg
        )
        self.gripper = self.create_publisher(GripperSetpoint, "/setpoint/gripper", 1)
        self.home_client = ActionClient(
            self, GoToPreset, "/go_to_preset", callback_group=cbg
        )
        self._ui_client = ActionClient(
            self,
            RequestUserInput,
            "/ui_bridge_node/request_user_input",
            callback_group=cbg,
        )
        self.ui_acquire_client = self.create_client(
            AcquireControl,
            "/rammp_orchestrator/acquire_ui_control",
            callback_group=cbg,
        )
        self.create_subscription(
            ControlStatus,
            "/ui_bridge_node/ui_control/status",
            self._on_ui_control_status,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
            callback_group=cbg,
        )
        self._get_ws = self.create_client(
            GetWorldState, "/rammp_orchestrator/get_world_state", callback_group=cbg
        )
        self._write_ws = self.create_client(
            WriteWorldState, "/rammp_orchestrator/write_world_state", callback_group=cbg
        )
        self._register = self.create_client(
            RegisterSystemEngine,
            "/rammp_orchestrator/register_system_engine",
            callback_group=cbg,
        )

        self.create_service(
            Hibernate, "~/hibernate", self._on_hibernate, callback_group=cbg
        )
        self._action_server = ActionServer(
            self,
            ExecuteAction,
            "~/execute_action",
            execute_callback=self._on_execute,
            goal_callback=self._on_goal,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=cbg,
        )
        # Registration itself waits until the executor spins (main()).
        self.create_timer(
            5.0, self._heartbeat, callback_group=MutuallyExclusiveCallbackGroup()
        )

    # -- arm ------------------------------------------------------------------

    def _on_diagnostics(self, msg):
        now = time.monotonic()
        with self._lock:
            for s in msg.status:
                self._statuses[s.name] = (
                    now,
                    {
                        "name": s.name,
                        "level": s.level,
                        "message": s.message,
                        "values": {kv.key: kv.value for kv in s.values},
                    },
                )

    def latest_statuses(self):
        now = time.monotonic()
        with self._lock:
            return [s for t, s in self._statuses.values() if now - t < DIAG_STALE_S]

    def trigger(self, client, name):
        if not client.service_is_ready():
            return _Done((False, f"/{name} is not available"))
        return _TriggerCall(client.call_async(Trigger.Request()))

    def write_arm_normal(self, cancelled=lambda: False):
        """Read-merge-write system_status.arm, like the reference's
        _RemoteSystemWorldStateProxy (needed until rammp-orchestrator#9).
        True only once the orchestrator has confirmed the write.

        Every wait ends as soon as `cancelled()` turns true, so a slow
        orchestrator cannot hold a cancelled session's slot, and no write is
        started after that. One already sent cannot be taken back: it may
        still be applied."""
        log = self.get_logger()
        start = time.monotonic()
        while not (
            self._get_ws.service_is_ready() and self._write_ws.service_is_ready()
        ):
            if cancelled() or time.monotonic() - start >= CALL_TIMEOUT_S:
                log.warning(
                    "world-state services unavailable; system_status.arm not written"
                )
                return False
            time.sleep(0.05)
        sent = False
        try:
            got = _wait(
                self._get_ws.call_async(GetWorldState.Request()),
                CALL_TIMEOUT_S,
                cancelled,
            )
            if got is None or cancelled():
                why = "cancelled" if cancelled() else "get_world_state timed out"
                log.warning(f"{why}; system_status.arm not written")
                return False
            snapshot = json.loads(got.snapshot_json or "{}")
            arm = dict((snapshot.get("system_status") or {}).get("arm", {}))
            arm.update(state="normal", error_code="", message="")
            updates = json.dumps({"system_status": {"arm": arm}})
            sent = True
            wrote = _wait(
                self._write_ws.call_async(
                    WriteWorldState.Request(updates_json=updates)
                ),
                CALL_TIMEOUT_S,
                cancelled,
            )
        except Exception as e:  # a failed call or an unreadable snapshot
            log.warning(
                f"world-state update failed ({e}); system_status.arm "
                + ("write unconfirmed" if sent else "not written")
            )
            return False
        if wrote is None:
            why = "cancelled" if cancelled() else "timed out"
            log.warning(
                f"write_world_state {why} before it was confirmed; "
                "system_status.arm may or may not be written"
            )
            return False
        if not wrote.success:
            log.warning(
                f"write_world_state failed ({wrote.message}); "
                "system_status.arm not written"
            )
            return False
        return True

    # -- orchestrator ---------------------------------------------------------

    def _on_ui_control_status(self, msg):
        # The bridge's generation only grows while it runs, so a lower one is a
        # new process (rammp-UI-bridge NODE_INTERFACE.md).
        with self._lock:
            if self._ui_generation is not None and msg.generation < self._ui_generation:
                self._ui_restarts += 1
            self._ui_generation = msg.generation

    def bridge_restarts(self):
        with self._lock:
            return self._ui_restarts

    def _on_goal(self, _goal):
        # One recovery at a time: a second would fight over the panel. The slot
        # is taken here, not in _on_execute, or two goals arriving together
        # would both find it free.
        with self._lock:
            if self._executing:
                return GoalResponse.REJECT
            self._executing = True
            # From here on a hibernate is meant for this goal, even one that
            # lands before _on_execute starts.
            self._hibernate.clear()
            return GoalResponse.ACCEPT

    def _on_hibernate(self, _request, response):
        self._hibernate.set()
        response.success = True
        return response

    def _on_execute(self, goal_handle):
        panel = None
        try:
            goal = goal_handle.request
            token = bytes(goal.token)
            if token == bytes(16):
                self.get_logger().warning(
                    "execute goal carries no token; the UI bridge may refuse the panel"
                )
            self.get_logger().info(f"[{goal.action_id}] recovering: {goal.params_json}")
            panel = _Panel(self, self._ui_client, token)
            outcome = RecoveryEngine(_Ports(self, panel, goal_handle)).run(
                lambda: self._hibernate.is_set() or goal_handle.is_cancel_requested
            )
        finally:
            # rclpy runs this for every goal _on_goal accepted, cancelled ones
            # included, so the slot is given back however the session ends.
            try:
                if panel is not None:
                    panel.cancel()
            finally:
                with self._lock:
                    self._executing = False
        self.get_logger().info(f"[{goal.action_id}] recovery finished: {outcome.name}")

        result = ExecuteAction.Result()
        if outcome is Outcome.SUCCESS:
            result.result.status = Result.STATUS_SUCCESS
            goal_handle.succeed()
        else:
            result.result.status = Result.STATUS_CANCELLED
            result.result.error_code = "cancelled"
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
            else:
                goal_handle.succeed()  # hibernated: as the reference does
        return result

    def _register_request(self):
        return RegisterSystemEngine.Request(
            manifest=SystemCapabilityManifest(
                engine_id=ENGINE_ID,
                display_name="Arm recovery",
                recovers_domains=["arm"],
                required_resources=["arm"],
            )
        )

    def _register_once(self, timeout_s):
        reply = _wait(self._register.call_async(self._register_request()), timeout_s)
        return (
            (False, "timed out") if reply is None else (reply.accepted, reply.message)
        )

    def register_with_orchestrator(self):
        """Startup registration: wait up to 30 s, then 5 tries with backoff.
        The heartbeat keeps trying after that."""
        log = self.get_logger()
        if not self._register.wait_for_service(timeout_sec=30.0):
            log.error(
                "/rammp_orchestrator/register_system_engine is not available; "
                "the heartbeat will keep trying"
            )
            return
        backoff = 1.0
        for attempt in range(1, 6):
            accepted, message = self._register_once(CALL_TIMEOUT_S)
            if accepted:
                self._last_registration_ok = True
                log.info(f"registered system engine '{ENGINE_ID}': {message}")
                return
            log.warning(f"registration attempt {attempt}/5 failed: {message}")
            if attempt < 5:
                time.sleep(backoff)
                backoff = min(backoff * 2, 10.0)
        self._last_registration_ok = False

    def _heartbeat(self):
        if self._executing:
            return
        if not self._register.service_is_ready():
            ok, message = False, "service not available"
        else:
            ok, message = self._register_once(3.0)
        if ok != self._last_registration_ok:  # log changes only
            if ok:
                self.get_logger().info(
                    f"(re-)registered system engine '{ENGINE_ID}': {message}"
                )
            else:
                self.get_logger().warning(
                    f"registration heartbeat failed ({message}); retrying every 5 s"
                )
        self._last_registration_ok = ok


def main(args=None):
    rclpy.init(args=args)
    node = ArmRecoveryNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    try:
        node.register_with_orchestrator()
        spin.join()
    except KeyboardInterrupt:
        pass
    except Exception:
        if rclpy.ok():  # not a Ctrl-C/SIGTERM landing mid-registration
            raise
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()  # the signal handler may have shut down already


if __name__ == "__main__":
    main()
