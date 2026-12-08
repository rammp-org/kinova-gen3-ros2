"""Fake arm state for looking at the panel page without an arm.

Publishes moving /joint_states (7 arm joints + the gripper knuckle), /ee_state,
/gripper_state, /diagnostics (a few tasks named like the arm node's) and the
latched /arm/robot_description read from a URDF file.

    python3 fake_state_pub.py path/to/robot.urdf
"""

import math
import sys
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rammp_arm_interfaces.msg import EeState, GripperState
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from sensor_msgs.msg import JointState
from std_msgs.msg import String

LATCHED = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)
JOINTS = [f"arm_joint_{i}" for i in range(1, 8)] + ["arm_robotiq_85_left_knuckle_joint"]
# A comfortable level-mount pose (rad) the sinusoids swing around.
CENTER = [0.0, 0.35, 3.14, -2.0, 0.0, -1.0, 1.57]
PREFIX = "kinova_gen3_node: "


class FakeStatePub(Node):
    def __init__(self, urdf_path=None):
        super().__init__("fake_state_pub")
        sensor = qos_profile_sensor_data
        self._js = self.create_publisher(JointState, "/joint_states", sensor)
        self._ee = self.create_publisher(EeState, "/ee_state", sensor)
        self._gr = self.create_publisher(GripperState, "/gripper_state", sensor)
        self._diag = self.create_publisher(DiagnosticArray, "/diagnostics", sensor)
        self._desc = self.create_publisher(String, "/arm/robot_description", LATCHED)
        if urdf_path:
            with open(urdf_path) as f:
                self._desc.publish(String(data=f.read()))
        self._t0 = time.monotonic()
        self.create_timer(0.02, self._fast)
        self.create_timer(1.0, self._slow)

    def _fast(self):
        t = time.monotonic() - self._t0
        stamp = self.get_clock().now().to_msg()
        q, qd, tau = [], [], []
        for i, c in enumerate(CENTER):
            w, a = 0.4 + 0.07 * i, 0.25 - 0.02 * i
            q.append(c + a * math.sin(w * t + i))
            qd.append(a * w * math.cos(w * t + i))
            tau.append((8.0 - i) * math.sin(0.3 * t + 0.6 * i) + 0.3 * math.sin(7 * t))
        grip = 0.5 + 0.5 * math.sin(0.25 * t)
        q.append(0.8 * grip)
        qd.append(0.0)
        tau.append(0.0)
        js = JointState(name=JOINTS, position=q, velocity=qd, effort=tau)
        js.header.stamp = stamp
        self._js.publish(js)

        ee = EeState()
        ee.header.stamp = stamp
        ee.pose.position.x = 0.45 + 0.05 * math.sin(0.4 * t)
        ee.pose.position.y = 0.05 * math.cos(0.5 * t)
        ee.pose.position.z = 0.35 + 0.03 * math.sin(0.3 * t)
        yaw = 0.3 * math.sin(0.2 * t)
        # Tool pointing down (roll pi), slow yaw.
        ee.pose.orientation.x = math.cos(yaw / 2)
        ee.pose.orientation.y = math.sin(yaw / 2)
        ee.pose.orientation.z = 0.0
        ee.pose.orientation.w = 0.0
        ee.twist.linear.x = 0.02 * math.cos(0.4 * t)
        ee.wrench.force.x = 2.0 * math.sin(0.7 * t)
        ee.wrench.force.y = 1.5 * math.cos(0.5 * t)
        ee.wrench.force.z = -9.0 + 3.0 * math.sin(0.35 * t)
        ee.wrench.torque.z = 0.4 * math.sin(0.9 * t)
        self._ee.publish(ee)

        self._gr.publish(
            GripperState(position=grip, effort=0.1 * grip, current=0.0, present=True)
        )

    def _slow(self):
        def status(name, level, message, **values):
            return DiagnosticStatus(
                level=bytes([level]),
                name=PREFIX + name,
                message=message,
                hardware_id="fake",
                values=[KeyValue(key=k, value=str(v)) for k, v in values.items()],
            )

        self._diag.publish(
            DiagnosticArray(
                status=[
                    status("Arm link", 0, "Connected, 1 kHz", cycle_hz=1000),
                    status("Speed scale", 0, "50 %", global_speed_scale=0.5),
                    status("Contact detection", 0, "Armed", profile="default"),
                    status("Joint limits", 1, "arm_joint_4 within 5 deg of a limit"),
                    status("Control arbitration", 0, "Disabled"),
                ]
            )
        )


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    rclpy.init()
    node = FakeStatePub(argv[0] if argv else None)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
