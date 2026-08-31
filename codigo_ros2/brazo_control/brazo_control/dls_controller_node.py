import sys
import time
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

from sensor_msgs.msg import JointState
from std_msgs.msg import Float32MultiArray

from brazo_control.dh_kinematics import BrazoDH

from brazo_control.safe_workspace import (
    is_target_in_workspace,
    workspace_error_message,
    clip_q_to_safe_limits,
)


# ============================================================
# NOMBRES DE ARTICULACIONES
# ============================================================
JOINT_NAMES = [
    "Joint_1",
    "Joint_2",
    "Joint_3",
    "Joint_4",
    "Joint_5",
]

GRIPPER_NAME = "Joint_Griper"


# ============================================================
# TARGETS FÍSICOS DESEADOS
# ============================================================
# Estos puntos son coordenadas físicas deseadas de la punta media
# del gripper, en metros.
#
# El nodo aplica compensación empírica antes del control DLS.
TARGETS = {
    # Puntos ya calibrados
    "center": [0.200, 0.000, 0.250],
    "front":  [0.250, 0.000, 0.180],
    "low":    [0.300, 0.000, 0.120],
    "left":   [0.000, 0.220, 0.250],
    "right":  [0.000, -0.220, 0.250],

    # Puntos auxiliares seguros
    "safe_front": [0.200, 0.000, 0.280],
    "safe_left":  [0.000, 0.220, 0.280],
    "safe_right": [0.000, -0.220, 0.280],

    # Pick and place tentativo.
    # Luego los ajustamos según el objeto real.
    "pick_above":  [0.220, -0.050, 0.200],
    "pick":        [0.220, -0.050, 0.120],
    "place_above": [0.220,  0.120, 0.200],
    "place":       [0.220,  0.120, 0.120],
}


# ============================================================
# COMPENSACIÓN EMPÍRICA CARTESIANA
# ============================================================
def compensate_target_position(target):
    """
    Compensación empírica del TCP físico.

    Entrada:
        target = [x, y, z] físico deseado, en metros.

    Salida:
        target_cmd = [x, y, z_cmd] que se usa internamente para el control.

    Calibración experimental actual:
        TCP en dh_kinematics.py:
            self.tcp_offset = [-0.0017, -0.0078, 0.1475]

        Plano frontal X-Z:
            deseado [20, 0, 25] cm -> mandar z = 23.9 cm
            deseado [25, 0, 18] cm -> mandar z = 17.0 cm
            deseado [30, 0, 12] cm -> mandar z = 12.0 cm

        Plano lateral Y-Z:
            deseado [0, ±22, 25] cm -> mandar z = 24.9 cm
    """
    x, y, z = float(target[0]), float(target[1]), float(target[2])

    ax = abs(x)
    ay = abs(y)

    denom = ax + ay + 1e-9
    w_x = ax / denom
    w_y = ay / denom

    # Compensación frontal en Z
    if z >= 0.24:
        dz_front = 0.019
    elif z >= 0.18:
        dz_front = 0.010
    elif z > 0.12:
        dz_front = (z - 0.12) / (0.18 - 0.12) * 0.010
    else:
        dz_front = 0.0

    # Compensación lateral en Z
    if z >= 0.20:
        dz_lateral = 0.001
    else:
        dz_lateral = 0.0

    dz = w_x * dz_front + w_y * dz_lateral

    return np.array([x, y, z - dz], dtype=float)


class DLSControllerNode(Node):
    def __init__(self):
        super().__init__("dls_controller_node")

        self.robot = BrazoDH()

        self.current_q = None
        self.current_gripper = 0.0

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

    # ============================================================
    # CALLBACK DE FEEDBACK
    # ============================================================
    def joint_state_callback(self, msg: JointState):
        q = []

        for joint_name in JOINT_NAMES:
            if joint_name not in msg.name:
                return

            idx = msg.name.index(joint_name)
            q.append(float(msg.position[idx]))

        if GRIPPER_NAME in msg.name:
            idx_g = msg.name.index(GRIPPER_NAME)
            self.current_gripper = float(msg.position[idx_g])

        self.current_q = np.array(q, dtype=float)

    def wait_for_state(self, timeout_sec=5.0):
        start = time.time()

        while rclpy.ok() and self.current_q is None:
            rclpy.spin_once(self, timeout_sec=0.1)

            if time.time() - start > timeout_sec:
                self.get_logger().error("No se recibió /brazo/joint_states.")
                self.get_logger().error(
                    "Verifica Micro-ROS Agent, ESP32 y el tópico /brazo/joint_states."
                )
                return False

        return True

    # ============================================================
    # PUBLICACIÓN DE REFERENCIA
    # ============================================================
    def publish_q_ref(self, q5, gripper_hold):
        msg = Float32MultiArray()
        msg.data = [float(v) for v in q5] + [float(gripper_hold)]
        self.publisher.publish(msg)

    # ============================================================
    # CONTROL CINEMÁTICO DLS
    # ============================================================
    
    def execute_dls_control(
        self,
        target_position,
        max_time=12.0,
        rate_hz=25.0,
        damping=0.055,
        kp=0.65,
        tolerance=0.004,
        max_dq_norm=0.035
    ):
        """
        Segundo enfoque: control cinemático con Damped Least Squares.

        Implementación correcta para este prototipo:

            e = x_d - x(q_ref)
            dx = K e
            dq = J_DLS^+ dx
            q_ref(k+1) = q_ref(k) + dq

        El nodo genera referencias articulares incrementales.
        El firmware/servos actúan como lazo interno de seguimiento articular.
        """

        if not self.wait_for_state():
            return False

        target_user = np.array(target_position, dtype=float)
        target_cmd = compensate_target_position(target_user)

        if not is_target_in_workspace(target_user):
            self.get_logger().error(workspace_error_message(target_user))
            self.get_logger().error("Control DLS cancelado por seguridad.")
            return False

        if not is_target_in_workspace(target_cmd):
            self.get_logger().error(workspace_error_message(target_cmd))
            self.get_logger().error(
                "Control DLS cancelado: target compensado fuera del workspace seguro."
            )
            return False

        dt = 1.0 / rate_hz
        max_steps = int(max_time * rate_hz)

        gripper_hold = float(self.current_gripper)

        self.get_logger().info(
            f"Target físico deseado: "
            f"[{target_user[0]:.4f}, {target_user[1]:.4f}, {target_user[2]:.4f}]"
        )

        self.get_logger().info(
            f"Target compensado DLS: "
            f"[{target_cmd[0]:.4f}, {target_cmd[1]:.4f}, {target_cmd[2]:.4f}]"
        )

        self.get_logger().info(
            f"DLS referencia: max_time={max_time:.1f}s, "
            f"rate={rate_hz:.1f}Hz, damping={damping:.4f}, "
            f"kp={kp:.3f}, tol={tolerance:.4f}"
        )

        self.get_logger().info(f"Garra mantenida: {gripper_hold:.3f} rad")

        # Estado inicial real, pero desde aquí se integra una referencia q_ref.
        q_ref = np.array(self.current_q, dtype=float)

        reached = False

        for step in range(max_steps):
            rclpy.spin_once(self, timeout_sec=0.0)

            # En este segundo enfoque usamos q_ref como estado cinemático
            # de la referencia operacional.
            p_current = self.robot.end_effector_position(q_ref)

            error = target_cmd - p_current
            error_norm = float(np.linalg.norm(error))

            if step % max(1, int(rate_hz)) == 0:
                self.get_logger().info(
                    f"step={step}, error={error_norm:.4f} m, "
                    f"p_ref=[{p_current[0]:.3f}, "
                    f"{p_current[1]:.3f}, {p_current[2]:.3f}]"
                )

                metrics = self.robot.singularity_metrics(q_ref)
                self.get_logger().info(
                    f"Singularidad: sigma_min={metrics['sigma_min']:.6f}, "
                    f"cond={metrics['condition_number']:.3f}"
                )

            if error_norm < tolerance:
                self.get_logger().info(
                    f"Objetivo DLS alcanzado en modelo. error={error_norm:.4f} m"
                )
                reached = True
                break

            J = self.robot.numerical_jacobian_position(q_ref)

            if self.robot.is_near_singularity(q_ref):
                if step % max(1, int(rate_hz)) == 0:
                    self.get_logger().warn(
                        "Configuración cercana a singularidad. "
                        "DLS amortigua la inversión del Jacobiano."
                    )

            J_dls = self.robot.dls_inverse(J, damping=damping)

            # Paso cartesiano proporcional.
            dx = kp * error

            # Incremento articular por cinemática diferencial inversa.
            dq = J_dls @ dx

            dq_norm = float(np.linalg.norm(dq))
            if dq_norm > max_dq_norm:
                dq = dq * (max_dq_norm / dq_norm)

            q_ref = q_ref + dq
            q_ref = clip_q_to_safe_limits(q_ref)

            self.publish_q_ref(q_ref, gripper_hold)

            time.sleep(dt)

        # Mantener referencia final.
        for _ in range(20):
            self.publish_q_ref(q_ref, gripper_hold)
            rclpy.spin_once(self, timeout_sec=0.02)

        # Leer feedback final.
        for _ in range(10):
            rclpy.spin_once(self, timeout_sec=0.05)

        p_final_ref = self.robot.end_effector_position(q_ref)
        error_final_ref = float(np.linalg.norm(target_cmd - p_final_ref))

        if self.current_q is not None:
            q_final_fb = np.array(self.current_q, dtype=float)
            p_final_fb = self.robot.end_effector_position(q_final_fb)
            error_final_fb = float(np.linalg.norm(target_cmd - p_final_fb))
        else:
            q_final_fb = None
            p_final_fb = None
            error_final_fb = float("inf")

        if reached:
            self.get_logger().info("Control DLS terminado con convergencia del modelo.")
        else:
            self.get_logger().warn(
                f"Control DLS terminó por tiempo máximo. "
                f"error_ref={error_final_ref:.4f} m"
            )

        self.get_logger().info(
            f"q_ref_final={np.round(q_ref, 3).tolist()}"
        )

        self.get_logger().info(
            f"p_ref_final=[{p_final_ref[0]:.4f}, "
            f"{p_final_ref[1]:.4f}, {p_final_ref[2]:.4f}]"
        )

        self.get_logger().info(
            f"error_final_ref={error_final_ref:.4f} m"
        )

        if q_final_fb is not None:
            self.get_logger().info(
                f"q_feedback_final={np.round(q_final_fb, 3).tolist()}"
            )
            self.get_logger().info(
                f"p_feedback_final=[{p_final_fb[0]:.4f}, "
                f"{p_final_fb[1]:.4f}, {p_final_fb[2]:.4f}]"
            )
            self.get_logger().info(
                f"error_final_feedback={error_final_fb:.4f} m"
            )

        return True
    
    


    # ============================================================
    # TARGET PREDEFINIDO
    # ============================================================
    def execute_target(self, target_name, max_time=10.0):
        if target_name not in TARGETS:
            self.get_logger().error(f"Target no encontrado: {target_name}")
            self.get_logger().info(f"Targets disponibles: {list(TARGETS.keys())}")
            return False

        return self.execute_dls_control(
            target_position=TARGETS[target_name],
            max_time=max_time
        )


# ============================================================
# MAIN
# ============================================================
def main(args=None):
    rclpy.init(args=args)

    node = DLSControllerNode()

    if len(sys.argv) < 2:
        node.get_logger().info("Uso:")
        node.get_logger().info(
            "  ros2 run brazo_control dls_controller_node <target> [max_time_seg]"
        )
        node.get_logger().info(
            "  ros2 run brazo_control dls_controller_node <x> <y> <z> [max_time_seg]"
        )
        node.get_logger().info(f"Targets disponibles: {list(TARGETS.keys())}")

        node.destroy_node()
        rclpy.shutdown()
        return

    # ==================================================
    # MODO MANUAL
    # ==================================================
    # Ejemplo:
    # ros2 run brazo_control dls_controller_node 0.200 0.000 0.250 10
    #
    # x, y, z son el target físico deseado.
    # La compensación se aplica internamente.
    if len(sys.argv) >= 4:
        try:
            x = float(sys.argv[1])
            y = float(sys.argv[2])
            z = float(sys.argv[3])

            max_time = 10.0
            if len(sys.argv) >= 5:
                max_time = float(sys.argv[4])

            target_position = [x, y, z]

            node.execute_dls_control(
                target_position=target_position,
                max_time=max_time
            )

        except ValueError:
            node.get_logger().error(
                "Argumentos inválidos. Usa: "
                "dls_controller_node <x> <y> <z> [tiempo]"
            )

        node.destroy_node()
        rclpy.shutdown()
        return

    # ==================================================
    # MODO TARGET PREDEFINIDO
    # ==================================================
    # Ejemplo:
    # ros2 run brazo_control dls_controller_node center 10
    target_name = sys.argv[1]

    max_time = 10.0
    if len(sys.argv) >= 3:
        try:
            max_time = float(sys.argv[2])
        except ValueError:
            node.get_logger().warn("Tiempo inválido. Usando 10.0 segundos.")
            max_time = 10.0

    node.execute_target(target_name, max_time=max_time)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()