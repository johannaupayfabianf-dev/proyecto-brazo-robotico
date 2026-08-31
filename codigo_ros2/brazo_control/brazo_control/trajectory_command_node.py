import sys
import math
import time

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
    "Joint_Griper",
]


POSES = {
    "home": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],

    "open_gripper": [0.0, 0.0, 0.0, 0.0, 0.0, -1.545],
    "close_gripper": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],

    "test_base_left": [0.3, 0.0, 0.0, 0.0, 0.0, 0.0],
    "test_base_right": [-0.3, 0.0, 0.0, 0.0, 0.0, 0.0],

    "test_arm": [0.0, 0.25, -0.25, 0.0, 0.0, 0.0],

    "demo_1": [0.25, 0.20, -0.25, 0.15, 0.0, 0.0],
    "demo_2": [-0.25, -0.10, 0.20, -0.15, 0.0, -1.545],

    "pick_ready": [0.0, 0.25, -0.35, 0.15, 0.0, -1.545],
    "pick_close": [0.0, 0.25, -0.35, 0.15, 0.0, 0.0],
}


class TrajectoryCommandNode(Node):
    def __init__(self):
        super().__init__("trajectory_command_node")

        self.publisher = self.create_publisher(
            Float32MultiArray,
            "/brazo/q_ref",
            10
        )
        joint_state_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        self.subscription = self.create_subscription(
            JointState,
            "/brazo/joint_states",
            self.joint_state_callback,
            joint_state_qos
        )
        

        self.current_q = None

    def joint_state_callback(self, msg: JointState):
        q = []

        for joint_name in JOINT_NAMES:
            if joint_name not in msg.name:
                return

            index = msg.name.index(joint_name)
            q.append(msg.position[index])

        self.current_q = q

    def wait_for_current_state(self, timeout_sec=5.0):
        start = time.time()

        while rclpy.ok() and self.current_q is None:
            rclpy.spin_once(self, timeout_sec=0.1)

            if time.time() - start > timeout_sec:
                self.get_logger().error(
                    "No se recibió /brazo/joint_states. Verifica Micro-ROS y RViz."
                )
                return False

        return True

    def smoothstep(self, s: float) -> float:
        """
        Interpolación suave:
        s = 0 → 0
        s = 1 → 1
        con velocidad inicial/final más suave que una línea recta.
        """
        return 3.0 * s**2 - 2.0 * s**3

    def publish_q_ref(self, q):
        msg = Float32MultiArray()
        msg.data = [float(value) for value in q]
        self.publisher.publish(msg)

    def execute_trajectory(self, target_q, duration=4.0, rate_hz=50.0):
        if self.current_q is None:
            self.get_logger().error("No hay estado actual del robot.")
            return False

        start_q = list(self.current_q)
        steps = max(2, int(duration * rate_hz))
        dt = 1.0 / rate_hz

        self.get_logger().info(f"q inicial: {[round(x, 3) for x in start_q]}")
        self.get_logger().info(f"q objetivo: {[round(x, 3) for x in target_q]}")
        self.get_logger().info(f"Duración: {duration:.2f} s | Frecuencia: {rate_hz:.1f} Hz")

        for k in range(steps + 1):
            s = k / steps
            a = self.smoothstep(s)

            q_ref = []

            for q0, q1 in zip(start_q, target_q):
                q_ref.append(q0 + a * (q1 - q0))

            self.publish_q_ref(q_ref)
            rclpy.spin_once(self, timeout_sec=0.0)
            time.sleep(dt)

        # Reforzar referencia final
        for _ in range(10):
            self.publish_q_ref(target_q)
            rclpy.spin_once(self, timeout_sec=0.02)

        self.get_logger().info("Trayectoria terminada.")
        return True

    def execute_pose(self, pose_name: str, duration=4.0):
        if pose_name not in POSES:
            self.get_logger().error(f"Pose no encontrada: {pose_name}")
            self.get_logger().info(f"Poses disponibles: {list(POSES.keys())}")
            return False

        if not self.wait_for_current_state():
            return False

        target_q = POSES[pose_name]
        return self.execute_trajectory(target_q, duration=duration)


def main(args=None):
    rclpy.init(args=args)

    node = TrajectoryCommandNode()

    if len(sys.argv) < 2:
        node.get_logger().info(
            "Uso: ros2 run brazo_control trajectory_command_node <pose> [duracion_seg]"
        )
        node.get_logger().info(f"Poses disponibles: {list(POSES.keys())}")
        node.destroy_node()
        rclpy.shutdown()
        return

    pose_name = sys.argv[1]

    duration = 4.0
    if len(sys.argv) >= 3:
        try:
            duration = float(sys.argv[2])
        except ValueError:
            node.get_logger().warn("Duración inválida. Usando 4.0 segundos.")
            duration = 4.0

    node.execute_pose(pose_name, duration=duration)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
