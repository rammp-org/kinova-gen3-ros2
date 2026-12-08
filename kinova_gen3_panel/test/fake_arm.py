"""A fake arm node for the panel's integration tests.

Serves the arm node's control and stream services, publishes the latched
/control_status and /stream_status, and records every /setpoint/* and /estop
message with its time.monotonic() arrival time. Also: the global_speed_scale and
preset_names parameters (its own parameter services), /diagnostics, the
contact-threshold service and the planned-move actions. Like the real arm node it
is always a client of cuRobo's plan_to_joints; cuRobo's server, the URDF and the
collision model come on request. vanish()/restart() simulate an arm node restart.
"""

import os
import threading
import time
from dataclasses import dataclass

from rammp_arm_interfaces.msg import (
    ControllerCapability,
    GripperSetpoint,
    JointSetpoint,
    StreamStatus,
    TwistSetpoint,
)
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rammp_arm_interfaces.action import GoToEEPose, GoToJointConfig, GoToPreset
from rammp_arm_interfaces.srv import (
    CloseStream,
    ListControllers,
    OpenStream,
    SetContactThresholds,
)
from rammp_common_interfaces.msg import ControlStatus, EStop
from rammp_common_interfaces.srv import AcquireControl, ReleaseControl
from rcl_interfaces.msg import SetParametersResult
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger

LATCHED = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)
SETPOINT = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
ESTOP = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)

CONTROLLERS = (
    "joint_velocity",
    "joint_velocity_impedance",
    "ee_twist",
    "ee_twist_impedance",
)


@dataclass
class Setpoint:
    t: float
    topic: str
    values: tuple
    token: bytes


@dataclass
class Call:
    t: float
    name: str
    req: object


class FakeArm(Node):
    def __init__(self, name="kinova_gen3_node"):
        super().__init__(name)
        self._lock = threading.Lock()
        self.setpoints = []
        self.estops = []  # (t, EStop)
        self.calls = []
        self.accept_open = True
        self.accept_acquire = True
        self.acquire_delay_s = 0.0  # answer /acquire_control this late
        self.estopped = False
        self._engaged = set()  # sources holding the stop
        self.generation = 0
        self.owner = ""
        self.token = bytes(16)
        self.stream = ""  # open controller, "" when closed
        self._extra = []
        self._actions = []
        self.speed_scale = 1.0
        self.contact_profile = "default"
        self.contact_refusal = ""  # refuse /set_contact_thresholds with this text
        self.goal_duration_s = 1.0
        self.goal_error = (0, "")  # (error_code, error_string) of the next goals
        self.cancel_delay_s = 0.0  # honour a cancel this late
        self.reject_goals = False
        self._arm_srvs = []
        self._curobo = None
        self._latched = {}  # topic -> publisher, created on first publish
        self._cb = ReentrantCallbackGroup()

        self._status_pub = self.create_publisher(
            ControlStatus, "/control_status", LATCHED
        )
        self._stream_pub = self.create_publisher(
            StreamStatus, "/stream_status", LATCHED
        )
        self._serve()
        self.create_subscription(
            JointSetpoint, "/setpoint/joint_velocity", self._on_joint, SETPOINT
        )
        self.create_subscription(
            TwistSetpoint, "/setpoint/twist", self._on_twist, SETPOINT
        )
        self.create_subscription(
            GripperSetpoint, "/setpoint/gripper", self._on_gripper, SETPOINT
        )
        self.create_subscription(EStop, "/estop", self._on_estop, ESTOP)
        self.declare_parameter("global_speed_scale", 1.0)
        self.declare_parameter("preset_names", ["pour"])  # home, rest are implied
        self.add_on_set_parameters_callback(self._on_set_params)
        self._diag_pub = self.create_publisher(DiagnosticArray, "/diagnostics", 10)
        self.create_timer(0.1, self._publish_diag)
        for t, name in (
            (GoToPreset, "/go_to_preset"),
            (GoToJointConfig, "/go_to_joint_config"),
            (GoToEEPose, "/go_to_ee_pose"),
        ):
            self._actions.append(self._action_server(t, name))
        # The real arm node always holds this client (its cuRobo plan client), so
        # the action's service names exist even with cuRobo down.
        self._curobo_client = ActionClient(
            self, GoToJointConfig, "/rammp_curobo/plan_to_joints"
        )
        self._publish_status()
        self._publish_stream()

    def _serve(self):
        self._arm_srvs = [
            self.create_service(AcquireControl, "/acquire_control", self._acquire),
            self.create_service(ReleaseControl, "/release_control", self._release),
            self.create_service(OpenStream, "/open_stream", self._open),
            self.create_service(CloseStream, "/close_stream", self._close),
            self.create_service(
                Trigger, "/clear_faults", self._trigger("clear_faults")
            ),
            self.create_service(ListControllers, "/list_controllers", self._list),
            self.create_service(
                SetContactThresholds, "/set_contact_thresholds", self._set_contact
            ),
        ]

    def _action_server(self, t, name):
        return ActionServer(
            self,
            t,
            name,
            self._executor_for(t, name),
            goal_callback=self._on_goal,
            cancel_callback=self._on_cancel,
            callback_group=self._cb,
        )

    # ---- what the tests read

    def snapshot(self, what="setpoints"):
        with self._lock:
            return list(getattr(self, what))

    def count(self, name):
        with self._lock:
            return sum(1 for c in self.calls if c.name == name)

    def call_names(self):
        with self._lock:
            return [c.name for c in self.calls]

    # ---- what the tests do

    def seize(self, owner, halt=True):
        """Another owner takes the arm: halt (close the stream), then a new grant.

        halt=False leaves the stream open (close_stream() later), so the panel
        sees the loss before the stream's close.
        """
        with self._lock:
            if halt:
                self._halt()
            self.owner = owner
            self.token = os.urandom(16)
            self.generation += 1
        self._publish_status()

    def free(self):
        """The current owner releases the arm (no generation bump)."""
        with self._lock:
            self._halt()
            self.owner = ""
            self.token = bytes(16)
        self._publish_status()

    def close_stream(self):
        """The arm closes the stream on its own, owner unchanged (e.g. a contact stop)."""
        with self._lock:
            self._halt()

    def add_trigger(self, name):
        self._extra.append(self.create_service(Trigger, name, self._trigger(name)))

    def add_curobo(self):
        """cuRobo's plan_to_joints server (the planned-move feature needs it)."""
        self._curobo = self._action_server(
            GoToJointConfig, "/rammp_curobo/plan_to_joints"
        )

    def remove_curobo(self):
        self._curobo.destroy()
        self._curobo = None

    def vanish(self):
        """The arm node's control services go away (a crash), setpoint subs stay."""
        for srv in self._arm_srvs:
            self.destroy_service(srv)
        self._arm_srvs = []

    def restart(self):
        """The arm node is back: services again, its generation counter from 0."""
        with self._lock:
            self.generation = 0
            self.owner = ""
            self.token = bytes(16)
            self.stream = ""
            self.estopped = False
            self._engaged.clear()
        self._serve()
        self._publish_status()
        self._publish_stream()

    def destroy_node(self):
        # destroy_node leaves action servers and clients in the graph
        for a in self._actions + [self._curobo, self._curobo_client]:
            if a is not None:
                a.destroy()
        super().destroy_node()

    def publish_latched(self, topic, text):
        """A latched std_msgs/String, e.g. /arm/robot_description."""
        if topic not in self._latched:
            self._latched[topic] = self.create_publisher(String, topic, LATCHED)
        self._latched[topic].publish(String(data=text))

    def goals(self):
        with self._lock:
            return [c for c in self.calls if c.name.startswith("goal:")]

    # ---- services

    def _record(self, name, req):
        self.calls.append(Call(time.monotonic(), name, req))

    def _halt(self):
        if self.stream:
            self.stream = ""
            self._publish_stream()

    def _acquire(self, req, resp):
        with self._lock:
            self._record("acquire", req)
        time.sleep(self.acquire_delay_s)
        with self._lock:
            if not self.accept_acquire or self.estopped:
                resp.accepted = False
                resp.message = "refused by the fake"
                return resp
            self._halt()
            self.owner = req.owner_id
            self.token = os.urandom(16)
            self.generation += 1
            resp.accepted, resp.token, resp.generation = (
                True,
                list(self.token),
                self.generation,
            )
        self._publish_status()
        return resp

    def _release(self, req, resp):
        with self._lock:
            self._record("release", req)
            ok = bytes(req.token) == self.token and self.owner != ""
            if ok:
                self._halt()
                self.owner = ""
                self.token = bytes(16)
            resp.released = ok
        if ok:
            self._publish_status()
        return resp

    def _open(self, req, resp):
        with self._lock:
            self._record("open", req)
            ok = (
                self.accept_open
                and bytes(req.token) == self.token
                and req.timeout_s > 0
            )
            resp.accepted = ok
            if ok:
                self.stream = req.controller
                resp.channels = [
                    "/setpoint/joint_velocity"
                    if req.controller.startswith("joint")
                    else "/setpoint/twist"
                ]
                self._publish_stream()
            else:
                resp.error_code = -10
                resp.message = "refused by the fake"
        return resp

    def _close(self, req, resp):
        with self._lock:
            self._record("close", req)
            ok = bytes(req.token) == self.token and bool(self.stream)
            if ok:
                self._halt()
            resp.closed = ok
        return resp

    def _list(self, req, resp):
        resp.controllers = [
            ControllerCapability(name=n, channels=[], available=True)
            for n in CONTROLLERS
        ]
        return resp

    def _trigger(self, name):
        def cb(req, resp):
            with self._lock:
                self._record(name, req)
            resp.success = True
            return resp

        return cb

    def _set_contact(self, req, resp):
        with self._lock:
            self._record("set_contact_thresholds", req)
            ok = bytes(req.token) == self.token and self.owner != ""
            if not ok:
                resp.accepted, resp.message = False, "not authorized"
            elif self.contact_refusal:
                resp.accepted, resp.message = False, self.contact_refusal
            else:
                resp.accepted = True
                self.contact_profile = {0: "default", 1: "sensitive", 2: "loose"}.get(
                    req.profile, "custom"
                )
        return resp

    def _on_set_params(self, params):
        with self._lock:
            self._record("set_parameters", {p.name: p.value for p in params})
            for p in params:
                if p.name == "global_speed_scale":
                    if not 0.01 <= p.value <= 1.0:
                        return SetParametersResult(
                            successful=False, reason="must be in [0.01, 1.0]"
                        )
                    self.speed_scale = p.value
        return SetParametersResult(successful=True)

    def _on_goal(self, goal):
        return GoalResponse.REJECT if self.reject_goals else GoalResponse.ACCEPT

    def _on_cancel(self, handle):
        with self._lock:
            self._record("cancel", None)
        return CancelResponse.ACCEPT

    def _executor_for(self, action, name):
        def execute(handle):
            with self._lock:
                self._record("goal:" + name, handle.request)
                token = bytes(handle.request.token)
                authorized = token == self.token and self.owner
                duration, (code, text) = self.goal_duration_s, self.goal_error
            result = action.Result()
            if not authorized:
                handle.abort()
                result.error_code, result.error_string = -8, "not authorized"
                return result
            fb = action.Feedback(phase="planning", planner_state="searching")
            handle.publish_feedback(fb)
            end = time.monotonic() + duration
            asked = None
            while time.monotonic() < end:
                if self.token != token:  # released or taken: the arm halts the goal
                    handle.abort()
                    result.error_code, result.error_string = -9, "halted"
                    return result
                if handle.is_cancel_requested:
                    asked = asked or time.monotonic()
                    if time.monotonic() - asked >= self.cancel_delay_s:
                        handle.canceled()
                        result.error_code, result.error_string = -6, "canceled"
                        return result
                left = (end - time.monotonic()) / duration
                handle.publish_feedback(
                    action.Feedback(phase="executing", fraction_complete=1.0 - left)
                )
                time.sleep(0.05)
            result.error_code, result.error_string = code, text
            if code == 0:
                handle.succeed()
            else:
                handle.abort()
            return result

        return execute

    # ---- topics

    def _publish_diag(self):
        with self._lock:
            scale, profile = self.speed_scale, self.contact_profile

        def status(name, level, message, **kv):
            return DiagnosticStatus(
                name="kinova_gen3_node: " + name,
                level=bytes([level]),
                message=message,
                values=[KeyValue(key=k, value=str(v)) for k, v in kv.items()],
            )

        self._diag_pub.publish(
            DiagnosticArray(
                status=[
                    status("Speed scale", 0, f"{scale:g}", global_speed_scale=scale),
                    status("Contact detection", 0, "armed", profile=profile),
                    status("Arm link", 0, "cyclic at 1 kHz"),
                ]
            )
        )

    def _publish_status(self):
        with self._lock:
            m = ControlStatus(
                arbitration_enabled=True,
                estopped=self.estopped,
                owned=self.owner != "",
                owner_id=self.owner,
                generation=self.generation,
            )
        self._status_pub.publish(m)

    def _publish_stream(self):
        self._stream_pub.publish(
            StreamStatus(open=bool(self.stream), controller=self.stream, timeout_s=0.2)
        )

    def _sp(self, topic, values, token):
        t = time.monotonic()
        with self._lock:
            self.setpoints.append(Setpoint(t, topic, tuple(values), bytes(token)))

    def _on_joint(self, m):
        self._sp("/setpoint/joint_velocity", m.values, m.token)

    def _on_twist(self, m):
        tw = m.twist
        v = (
            tw.linear.x,
            tw.linear.y,
            tw.linear.z,
            tw.angular.x,
            tw.angular.y,
            tw.angular.z,
        )
        self._sp("/setpoint/twist", v, m.token)

    def _on_gripper(self, m):
        self._sp("/setpoint/gripper", (m.position, m.speed, m.force), m.token)

    def _on_estop(self, m):
        t = time.monotonic()
        with self._lock:
            self.estops.append((t, m))
            # Like the real arbiter: an engage drops the owner and latches the stop;
            # NOT_ENGAGED from every engaged source clears it.
            was = self.estopped
            if m.state == EStop.STATE_ENGAGED:
                self._engaged.add(m.source)
                self.owner = ""
                self.token = bytes(16)
            else:
                self._engaged.discard(m.source)
            self.estopped = bool(self._engaged)
        if self.estopped != was:
            self._publish_status()
