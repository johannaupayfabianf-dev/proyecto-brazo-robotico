import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

from sensor_msgs.msg import JointState

from brazo_control.dh_kinematics import BrazoDH


JOINT_NAMES = [
    "Joint_1",
    "Joint_2",
    "Joint_3",
    "Joint_4",
    "Joint_5",
]


class FKMonitorNode(Node):
    def __init__(self):
        super().__init__("fk_monitor_node")

        self.robot = BrazoDH()

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        self.subscription = self.create_subscription(
            JointState,
            "/brazo/joint_states",
            self.joint_state_callback,
            qos
        )

        self.last_print_time = self.get_clock().now()

    def joint_state_callback(self, msg: JointState):
        q = []

        for joint_name in JOINT_NAMES:
            if joint_name not in msg.name:
                self.get_logger().warn(f"No se encontró {joint_name} en /brazo/joint_states")
                return

            idx = msg.name.index(joint_name)
            q.append(msg.position[idx])

        p = self.robot.end_effector_position(q)

        now = self.get_clock().now()
        elapsed = (now - self.last_print_time).nanoseconds / 1e9

        if elapsed >= 1.0:
            self.last_print_time = now

            self.get_logger().info(
                f"q = {[round(v, 3) for v in q]} | "
                f"EE = x:{p[0]:.4f} m, y:{p[1]:.4f} m, z:{p[2]:.4f} m"
            )


def main(args=None):
    rclpy.init(args=args)

    node = FKMonitorNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
