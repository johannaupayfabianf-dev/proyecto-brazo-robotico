import sys
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray


POSES = {
    # Brazo neutro + garra cerrada
    "home": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],

    # Brazo neutro + garra abierta
    "open_gripper": [0.0, 0.0, 0.0, 0.0, 0.0, -1.545],

    # Brazo neutro + garra cerrada
    "close_gripper": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],

    # Prueba base
    "test_base_left": [0.3, 0.0, 0.0, 0.0, 0.0, 0.0],
    "test_base_right": [-0.3, 0.0, 0.0, 0.0, 0.0, 0.0],

    # Prueba hombro y codo suave
    "test_arm": [0.0, 0.25, -0.25, 0.0, 0.0, 0.0],

    # Pequeña postura de demostración
    "demo_1": [0.25, 0.20, -0.25, 0.15, 0.0, 0.0],
    "demo_2": [-0.25, -0.10, 0.20, -0.15, 0.0, -1.545],
}


class JointCommandNode(Node):
    def __init__(self):
        super().__init__("joint_command_node")
        self.publisher = self.create_publisher(
            Float32MultiArray,
            "/brazo/q_ref",
            10
        )

    def send_pose(self, pose_name: str):
        if pose_name not in POSES:
            self.get_logger().error(f"Pose no encontrada: {pose_name}")
            self.get_logger().info(f"Poses disponibles: {list(POSES.keys())}")
            return False

        msg = Float32MultiArray()
        msg.data = POSES[pose_name]

        # Publicamos varias veces para asegurar recepción por Micro-ROS.
        # Publicamos durante 2 segundos para asegurar recepción por Micro-ROS.
        start_time = self.get_clock().now()

        while (self.get_clock().now() - start_time).nanoseconds < 2_000_000_000:
            self.publisher.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.05)        


        self.get_logger().info(f"Enviada pose '{pose_name}': {msg.data}")
        return True


def main(args=None):
    rclpy.init(args=args)

    node = JointCommandNode()

    if len(sys.argv) < 2:
        node.get_logger().info("Uso: ros2 run brazo_control joint_command_node <pose>")
        node.get_logger().info(f"Poses disponibles: {list(POSES.keys())}")
        node.destroy_node()
        rclpy.shutdown()
        return

    pose_name = sys.argv[1]
    node.send_pose(pose_name)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
