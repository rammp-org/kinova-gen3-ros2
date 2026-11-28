"""A fake arm node for the panel's integration tests.

Serves the arm node's control and stream services, publishes the latched
/control_status and /stream_status, and records every /setpoint/* and /estop
message with its time.monotonic() arrival time.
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
from rammp_arm_interfaces.srv import CloseStream, ListControllers, OpenStream
from rammp_common_interfaces.msg import ControlStatus, EStop
from rammp_common_interfaces.srv import AcquireControl, ReleaseControl
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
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

        self._status_pub = self.create_publisher(
            ControlStatus, "/control_status", LATCHED
        )
        self._stream_pub = self.create_publisher(
            StreamStatus, "/stream_status", LATCHED
        )
        self.create_service(AcquireControl, "/acquire_control", self._acquire)
        self.create_service(ReleaseControl, "/release_control", self._release)
        self.create_service(OpenStream, "/open_stream", self._open)
        self.create_service(CloseStream, "/close_stream", self._close)
        self.create_service(Trigger, "/clear_faults", self._trigger("clear_faults"))
        self.create_service(ListControllers, "/list_controllers", self._list)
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
        self._publish_status()
        self._publish_stream()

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

    def seize(self, owner):
        """Another owner takes the arm: halt (close the stream), then a new grant."""
        with self._lock:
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

    def add_trigger(self, name):
        self._extra.append(self.create_service(Trigger, name, self._trigger(name)))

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

    # ---- topics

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
