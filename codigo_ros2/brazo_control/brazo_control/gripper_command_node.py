import sys
import time
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

from sensor_msgs.msg import JointState
from std_msgs.msg import Float32MultiArray


JOINT_NAMES = [
    "Joint_1",
    "Joint_2",
    "Joint_3",
    "Joint_4",
    "Joint_5",
]

GRIPPER_NAME = "Joint_Griper"

GRIPPER_OPEN = -1.545
GRIPPER_CLOSED = 0.0


class GripperCommandNode(Node):
    def __init__(self, command="open", duration=1.2):
        super().__init__("gripper_command_node")

        self.command = command
        self.duration = duration

        self.current_q = None
        self.current_gripper = None

        self.pub = self.create_publisher(
            Float32MultiArray,
            "/brazo/q_ref",
            10
        )

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        self.sub = self.create_subscription(
            JointState,
            "/brazo/joint_states",
            self.joint_state_callback,
            qos
        )

    def joint_state_callback(self, msg):
        q = []

        for name in JOINT_NAMES:
            if name not in msg.name:
                return

            idx = msg.name.index(name)
            q.append(float(msg.position[idx]))

        if GRIPPER_NAME not in msg.name:
            return

        idx_g = msg.name.index(GRIPPER_NAME)

        self.current_q = q
        self.current_gripper = float(msg.position[idx_g])

    def wait_for_state(self, timeout=5.0):
        start = time.time()

        while rclpy.ok() and self.current_q is None:
            rclpy.spin_once(self, timeout_sec=0.1)

            if time.time() - start > timeout:
                self.get_logger().error(
                    "No se recibió /brazo/joint_states. "
                    "Verifica Micro-ROS Agent y ESP32."
                )
                return False

        return True

    def smoothstep(self, s):
        return 3.0 * s**2 - 2.0 * s**3

    def publish_q_ref(self, q5, gripper):
        msg = Float32MultiArray()
        msg.data = [float(v) for v in q5] + [float(gripper)]
        self.pub.publish(msg)

    def run_once(self):
        if not self.wait_for_state():
            return False

        if self.command == "open":
            target_gripper = GRIPPER_OPEN
        elif self.command == "close":
            target_gripper = GRIPPER_CLOSED
        else:
            self.get_logger().error("Comando inválido. Usa: open o close")
            return False

        q_hold = list(self.current_q)
        g_start = float(self.current_gripper)
        g_target = float(target_gripper)

        rate_hz = 50.0
        steps = max(2, int(self.duration * rate_hz))
        dt = 1.0 / rate_hz

        self.get_logger().info(f"q brazo mantenido: {np.round(q_hold, 3).tolist()}")
        self.get_logger().info(
            f"Garra: {g_start:.3f} rad -> {g_target:.3f} rad "
            f"en {self.duration:.2f} s"
        )

        for k in range(steps + 1):
            s = k / steps
            a = self.smoothstep(s)

            g_ref = g_start + a * (g_target - g_start)

            self.publish_q_ref(q_hold, g_ref)
            rclpy.spin_once(self, timeout_sec=0.0)
            time.sleep(dt)

        for _ in range(10):
            self.publish_q_ref(q_hold, g_target)
            rclpy.spin_once(self, timeout_sec=0.02)

        self.get_logger().info("Comando de garra terminado.")
        return True


def main(args=None):
    rclpy.init(args=args)

    command = "open"
    duration = 1.2

    if len(sys.argv) >= 2:
        command = sys.argv[1].lower()

    if len(sys.argv) >= 3:
        duration = float(sys.argv[2])

    node = GripperCommandNode(command=command, duration=duration)
    node.run_once()

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
