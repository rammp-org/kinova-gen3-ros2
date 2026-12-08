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

import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from action_msgs.msg import GoalStatus
from rammp_arm_interfaces.action import GoToPreset
from rammp_arm_interfaces.msg import GripperSetpoint
from diagnostic_msgs.msg import DiagnosticArray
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


def _wait(future, timeout_s):
    start = time.monotonic()
    while not future.done() and time.monotonic() - start < timeout_s:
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
    """One RequestUserInput goal at a time on the UI bridge, under the execute
    goal's token. A button press ends the goal; poll_button() hands it over."""

    def __init__(self, node, client, token):
        self._node, self._client, self._token = node, client, token
        self._lock = threading.Lock()
        self._handle = None
        self._ended = threading.Event()
        self._ended.set()
        self._pending = None
        self._wanted = None  # the panel that should be up, None after a tap/cancel
        self._last_attempt = 0.0

    def show(self, panel):
        self.cancel()
        self._wanted = panel
        self._open()

    def poll_button(self):
        with self._lock:
            button, self._pending = self._pending, None
            open_goal = self._handle is not None
        if (
            button is None
            and not open_goal
            and self._wanted is not None
            and time.monotonic() - self._last_attempt >= PANEL_RETRY_S
        ):
            self._open()
        return button

    def cancel(self):
        self._wanted = None
        with self._lock:
            handle = self._handle
        if handle is None:
            return
        handle.cancel_goal_async()
        # The bridge rejects the next goal until this one has really ended.
        self._ended.wait(CALL_TIMEOUT_S)

    def _open(self):
        self._last_attempt = time.monotonic()
        if not self._client.wait_for_server(timeout_sec=CALL_TIMEOUT_S):
            self._node.get_logger().warning(
                "UI bridge request_user_input is not available"
            )
            return
        request = {
            "panel_json": json.dumps(self._wanted),
            "objects": [],
            "selected_instance_id": "",
        }
        goal = RequestUserInput.Goal(
            engine_id=ENGINE_ID,
            token=list(self._token),
            request_json=json.dumps(request),
        )
        handle = _wait(self._client.send_goal_async(goal), CALL_TIMEOUT_S)
        if handle is None or not handle.accepted:
            self._node.get_logger().warning(
                "UI bridge did not accept the panel; retrying"
            )
            return
        with self._lock:
            self._handle = handle
            self._pending = None
            self._ended.clear()
        handle.get_result_async().add_done_callback(
            lambda f, h=handle: self._on_result(h, f)
        )

    def _on_result(self, handle, future):
        try:
            result = json.loads(future.result().result.result_json or "{}")
        except Exception:  # a dead goal reads as no answer
            result = {}
        with self._lock:
            if self._handle is not handle:
                return
            self._handle = None
            if result.get("status") == "button":
                self._pending = result.get("button_id", "")
                self._wanted = None
            elif result.get("status") == "aborted":
                self._node.get_logger().warning(
                    f"UI bridge aborted the panel: {result.get('reason', '')}"
                )
            self._ended.set()


class _Ports:
    """RecoveryEngine's ports for one execute goal."""

    def __init__(self, node, panel, goal_handle):
        self._node, self._panel, self._goal_handle = node, panel, goal_handle
        self._token = list(bytes(goal_handle.request.token))

        self._home = None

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
        self._home = _HomeCall(client.send_goal_async(goal))
        return self._home

    def cancel_home(self):
        if self._home is not None:
            self._home.cancel()

    def progress(self, phase, pct, message):
        feedback = ExecuteAction.Feedback()
        feedback.progress.phase = phase
        feedback.progress.pct = pct
        feedback.progress.message = message
        feedback.progress.pausable = False
        self._goal_handle.publish_feedback(feedback)
        self._node.get_logger().info(f"[arm] {phase}: {message}")

    def write_arm_normal(self):
        return self._node.write_arm_normal()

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
        self._executing = False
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

    def write_arm_normal(self):
        """Read-merge-write system_status.arm, like the reference's
        _RemoteSystemWorldStateProxy (needed until rammp-orchestrator#9).
        True only once the orchestrator has confirmed the write."""
        log = self.get_logger()
        if not self._get_ws.wait_for_service(
            timeout_sec=CALL_TIMEOUT_S
        ) or not self._write_ws.wait_for_service(timeout_sec=CALL_TIMEOUT_S):
            log.warning(
                "world-state services unavailable; system_status.arm not written"
            )
            return False
        try:
            got = _wait(
                self._get_ws.call_async(GetWorldState.Request()), CALL_TIMEOUT_S
            )
            if got is None:
                log.warning("get_world_state timed out; system_status.arm not written")
                return False
            snapshot = json.loads(got.snapshot_json or "{}")
            arm = dict((snapshot.get("system_status") or {}).get("arm", {}))
            arm.update(state="normal", error_code="", message="")
            updates = json.dumps({"system_status": {"arm": arm}})
            wrote = _wait(
                self._write_ws.call_async(
                    WriteWorldState.Request(updates_json=updates)
                ),
                CALL_TIMEOUT_S,
            )
        except Exception as e:  # a failed call or an unreadable snapshot
            log.warning(
                f"world-state update failed ({e}); system_status.arm not written"
            )
            return False
        if wrote is None or not wrote.success:
            reason = "timed out" if wrote is None else wrote.message
            log.warning(
                f"write_world_state failed ({reason}); system_status.arm not written"
            )
            return False
        return True

    # -- orchestrator ---------------------------------------------------------

    def _on_goal(self, _goal):
        # One recovery at a time: a second would fight over the panel.
        return GoalResponse.REJECT if self._executing else GoalResponse.ACCEPT

    def _on_hibernate(self, _request, response):
        self._hibernate.set()
        response.success = True
        return response

    def _on_execute(self, goal_handle):
        goal = goal_handle.request
        token = bytes(goal.token)
        if token == bytes(16):
            self.get_logger().warning(
                "execute goal carries no token; the UI bridge may refuse the panel"
            )
        self.get_logger().info(f"[{goal.action_id}] recovering: {goal.params_json}")
        self._hibernate.clear()
        self._executing = True
        panel = _Panel(self, self._ui_client, token)
        try:
            outcome = RecoveryEngine(_Ports(self, panel, goal_handle)).run(
                lambda: self._hibernate.is_set() or goal_handle.is_cancel_requested
            )
        finally:
            panel.cancel()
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
