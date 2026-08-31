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
    classify_ik_error,
    is_q_inside_safe_limits,
    q_limit_error_message,
)


# ============================================================
# NOMBRES DE ARTICULACIONES DEL BRAZO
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
# PUNTOS CARTESIANOS PREDEFINIDOS
# ============================================================
# Coordenadas en metros respecto al sistema base del robot.
#
# Importante:
# Estos puntos representan el TARGET FÍSICO DESEADO de la punta media
# de la garra. El nodo aplica internamente una compensación empírica
# antes de resolver la IK.
TARGETS = {
    # Validación cartesiana general
    "center": [0.200, 0.000, 0.250],
    "front":  [0.250, 0.000, 0.180],
    "low":    [0.300, 0.000, 0.120],

    # Puntos antiguos de prueba
    "pick_old_above":  [0.220, 0.000, 0.180],
    "pick_old":        [0.220, 0.000, 0.105],
    "place_old_above": [0.260, 0.100, 0.180],
    "place_old":       [0.260, 0.100, 0.105],

    # Puntos recomendados para tarea pick and place.
    # Ajustar después con pruebas físicas del objeto real.
    "pick_above":  [0.240, -0.050, 0.200],
    "pick":        [0.240, -0.050, 0.080],
    "place_above": [0.260,  0.100, 0.200],
    "place":       [0.260,  0.100, 0.080],
}


# ============================================================
# COMPENSACIÓN EMPÍRICA DEL TARGET CARTESIANO
# ============================================================
def compensate_target_position(target):
    """
    Compensación empírica del TCP físico.

    Entrada:
        target = [x, y, z] deseado físicamente, en metros.

    Salida:
        target_cmd = [x, y, z_cmd] para enviar a la IK.

    Calibración experimental obtenida:
        - TCP usado en dh_kinematics.py:
          self.tcp_offset = [-0.0017, -0.0078, 0.1475]

        - Para movimiento frontal:
            Deseado [20, 0, 25] cm -> mandar z = 23.9 cm
            Deseado [25, 0, 18] cm -> mandar z = 17.0 cm
            Deseado [30, 0, 12] cm -> mandar z = 12.0 cm

        - Para movimiento lateral:
            Deseado [0, ±22, 25] cm -> mandar z = 24.9 cm

    La compensación se mezcla según el peso relativo de |x| y |y|.
    """
    x, y, z = float(target[0]), float(target[1]), float(target[2])

    ax = abs(x)
    ay = abs(y)

    denom = ax + ay + 1e-9
    w_x = ax / denom
    w_y = ay / denom

    # ------------------------------------------------------------
    # Compensación frontal en Z
    # ------------------------------------------------------------
    # Datos calibrados:
    # z deseado = 0.25 -> restar 0.011
    # z deseado = 0.18 -> restar 0.010
    # z deseado = 0.12 -> restar 0.000
    if z >= 0.24:
        dz_front = 0.011
    elif z >= 0.18:
        dz_front = 0.010
    elif z > 0.12:
        dz_front = (z - 0.12) / (0.18 - 0.12) * 0.010
    else:
        dz_front = 0.0

    # ------------------------------------------------------------
    # Compensación lateral en Z
    # ------------------------------------------------------------
    # Datos calibrados:
    # z deseado = 0.25 -> restar 0.001
    # Para alturas bajas no se aplica por ahora.
    if z >= 0.20:
        dz_lateral = 0.001
    else:
        dz_lateral = 0.0

    dz = w_x * dz_front + w_y * dz_lateral

    target_cmd = [x, y, z - dz]
    return target_cmd


class IKCommandNode(Node):
    def __init__(self):
        super().__init__("ik_command_node")

        # Modelo cinemático del brazo.
        #
        # Enfoque usado:
        # - Cinemática inversa numérica de posición.
        # - Método Newton-Jacobiano.
        # - Pseudoinversa de Moore-Penrose.
        # - Preferencia postural en espacio nulo.
        #
        # No se usa Lagrange en este nodo.
        self.robot = BrazoDH()

        # Estado actual leído desde /brazo/joint_states
        self.current_q = None
        self.current_gripper = 0.0

        # Publicador de referencias articulares.
        #
        # El firmware ESP32 espera:
        # [q1, q2, q3, q4, q5, gripper]
        self.publisher = self.create_publisher(
            Float32MultiArray,
            "/brazo/q_ref",
            10
        )

        # El ESP32 publica joint_states como BEST_EFFORT.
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
        """
        Lee el estado real publicado por el ESP32.

        Se extraen:
        - Las 5 articulaciones del brazo para usar como q_init.
        - La posición actual de la garra para preservarla.
        """
        q = []

        for joint_name in JOINT_NAMES:
            if joint_name not in msg.name:
                return

            idx = msg.name.index(joint_name)
            q.append(float(msg.position[idx]))

        if GRIPPER_NAME in msg.name:
            idx_g = msg.name.index(GRIPPER_NAME)
            self.current_gripper = float(msg.position[idx_g])

        self.current_q = q

    def wait_for_state(self, timeout_sec=5.0):
        """
        Espera hasta recibir /brazo/joint_states.
        """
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
    # PERFIL DE TRAYECTORIA
    # ============================================================
    def smoothstep(self, s):
        """
        Interpolación suave 0→1.
        """
        return 3.0 * s**2 - 2.0 * s**3

    # ============================================================
    # PUBLICACIÓN DE REFERENCIA
    # ============================================================
    def publish_q_ref(self, q5, gripper):
        """
        Publica:
            q_ref = [q1, q2, q3, q4, q5, gripper]
        """
        msg = Float32MultiArray()
        msg.data = [float(v) for v in q5] + [float(gripper)]
        self.publisher.publish(msg)

    # ============================================================
    # EJECUCIÓN DE TRAYECTORIA ARTICULAR
    # ============================================================
    def execute_joint_trajectory(self, q_target, duration=4.0, rate_hz=50.0):
        """
        Interpola desde la postura actual q_start hasta q_target.
        La garra se mantiene fija durante el movimiento.
        """
        q_start = np.array(self.current_q, dtype=float)
        q_target = np.array(q_target, dtype=float)

        gripper_hold = float(self.current_gripper)

        steps = max(2, int(duration * rate_hz))
        dt = 1.0 / rate_hz

        self.get_logger().info(f"q actual:   {np.round(q_start, 3).tolist()}")
        self.get_logger().info(f"q objetivo: {np.round(q_target, 3).tolist()}")
        self.get_logger().info(f"garra mantenida: {gripper_hold:.3f} rad")
        self.get_logger().info(
            f"Duración: {duration:.2f} s | Frecuencia: {rate_hz:.1f} Hz"
        )

        for k in range(steps + 1):
            s = k / steps
            a = self.smoothstep(s)

            q_ref = q_start + a * (q_target - q_start)

            self.publish_q_ref(q_ref, gripper_hold)

            rclpy.spin_once(self, timeout_sec=0.0)
            time.sleep(dt)

        # Mantiene referencia final unos ciclos.
        for _ in range(10):
            self.publish_q_ref(q_target, gripper_hold)
            rclpy.spin_once(self, timeout_sec=0.02)

        # Actualiza estado después del movimiento.
        for _ in range(5):
            rclpy.spin_once(self, timeout_sec=0.05)

    # ============================================================
    # RESOLUCIÓN DE IK Y EJECUCIÓN
    # ============================================================
    def solve_and_execute_ik(self, target_position, duration=4.0, source_label="target"):
        """
        Flujo:
        1. Recibe target físico deseado.
        2. Aplica compensación empírica.
        3. Verifica workspace.
        4. Espera feedback real.
        5. Calcula IK Newton-Jacobiano.
        6. Valida error, límites y singularidad.
        7. Ejecuta trayectoria articular.
        """
        target_position_user = np.array(target_position, dtype=float)

        # Target compensado que realmente se envía a la IK.
        target_position_cmd = np.array(
            compensate_target_position(target_position_user),
            dtype=float
        )

        # Verificación de seguridad del target físico deseado.
        if not is_target_in_workspace(target_position_user):
            self.get_logger().error(workspace_error_message(target_position_user))
            self.get_logger().error("Movimiento cancelado por seguridad.")
            return False

        # Verificación adicional del target compensado.
        if not is_target_in_workspace(target_position_cmd):
            self.get_logger().error(workspace_error_message(target_position_cmd))
            self.get_logger().error(
                "Movimiento cancelado: el target compensado sale del workspace seguro."
            )
            return False

        if not self.wait_for_state():
            return False

        self.get_logger().info(
            f"Target físico deseado {source_label}: "
            f"[{target_position_user[0]:.4f}, "
            f"{target_position_user[1]:.4f}, "
            f"{target_position_user[2]:.4f}]"
        )

        self.get_logger().info(
            f"Target compensado para IK: "
            f"[{target_position_cmd[0]:.4f}, "
            f"{target_position_cmd[1]:.4f}, "
            f"{target_position_cmd[2]:.4f}]"
        )

        # ========================================================
        # CINEMÁTICA INVERSA
        # ========================================================
        q_sol, success, iters, err = self.robot.inverse_kinematics_newton(
            target_position=target_position_cmd,
            q_init=self.current_q
        )

        self.get_logger().info(
            f"IK success={success}, iters={iters}, error={err:.5f} m"
        )

        ik_status = classify_ik_error(err)

        if ik_status == "reject":
            self.get_logger().error(
                f"Error IK demasiado alto ({err:.5f} m). Movimiento cancelado."
            )
            return False

        if ik_status == "warn":
            self.get_logger().warn(
                f"IK con error moderado ({err:.5f} m). Se continuará con advertencia."
            )

        if not success:
            self.get_logger().warn(
                "La IK no convergió completamente, pero el error está dentro del margen aceptable."
            )

        # Verificación de límites articulares.
        if not is_q_inside_safe_limits(q_sol):
            self.get_logger().error(q_limit_error_message(q_sol))
            self.get_logger().error(
                "Movimiento cancelado por límites articulares seguros."
            )
            return False

        # Posición final calculada por FK usando el target compensado.
        p_sol = self.robot.end_effector_position(q_sol)

        self.get_logger().info(
            f"p_sol compensado = x:{p_sol[0]:.4f}, "
            f"y:{p_sol[1]:.4f}, z:{p_sol[2]:.4f}"
        )

        # Métricas de singularidad.
        metrics = self.robot.singularity_metrics(q_sol)

        self.get_logger().info(
            f"Singularidad: sigma_min={metrics['sigma_min']:.6f}, "
            f"cond={metrics['condition_number']:.3f}"
        )

        if self.robot.is_near_singularity(q_sol):
            self.get_logger().warn(
                "Advertencia: la solución IK está cerca de una singularidad. "
                "Se recomienda evitar esta zona o usar una trayectoria más lenta."
            )

        q_delta_norm = np.linalg.norm(np.array(q_sol) - np.array(self.current_q))

        self.get_logger().info(
            f"||q_sol - q_actual|| = {q_delta_norm:.4f} rad"
        )

        warn_jump = 1.60
        hard_jump = 3.20

        if q_delta_norm > hard_jump:
            self.get_logger().error(
                f"Movimiento cancelado: salto articular excesivo "
                f"||q_sol - q_actual|| = {q_delta_norm:.4f} rad > {hard_jump:.2f} rad"
            )
            return False

        if q_delta_norm > warn_jump:
            self.get_logger().warn(
                f"Movimiento articular grande, pero permitido "
                f"||q_sol - q_actual|| = {q_delta_norm:.4f} rad > {warn_jump:.2f} rad. "
                f"Usar mayor duración o punto intermedio."
            )

        # Ejecuta la trayectoria articular.
        self.execute_joint_trajectory(q_sol, duration=duration)

        self.get_logger().info("Movimiento IK terminado.")
        return True

    # ============================================================
    # TARGET PREDEFINIDO
    # ============================================================
    def execute_target(self, target_name, duration=4.0):
        """
        Ejecuta un target definido en TARGETS.
        """
        if target_name not in TARGETS:
            self.get_logger().error(f"Target no encontrado: {target_name}")
            self.get_logger().info(f"Targets disponibles: {list(TARGETS.keys())}")
            return False

        target_position = TARGETS[target_name]

        return self.solve_and_execute_ik(
            target_position=target_position,
            duration=duration,
            source_label=target_name
        )


# ============================================================
# MAIN
# ============================================================
def main(args=None):
    rclpy.init(args=args)

    node = IKCommandNode()

    if len(sys.argv) < 2:
        node.get_logger().info("Uso:")
        node.get_logger().info(
            "  ros2 run brazo_control ik_command_node <target> [duracion_seg]"
        )
        node.get_logger().info(
            "  ros2 run brazo_control ik_command_node <x> <y> <z> [duracion_seg]"
        )
        node.get_logger().info(f"Targets disponibles: {list(TARGETS.keys())}")

        node.destroy_node()
        rclpy.shutdown()
        return

    # ==========================================================
    # MODO MANUAL
    # ==========================================================
    # Ejemplo:
    # ros2 run brazo_control ik_command_node 0.200 0.000 0.250 8
    #
    # Interpreta:
    # x y z duración
    #
    # x, y, z son el target físico deseado.
    # La compensación se aplica internamente.
    if len(sys.argv) >= 4:
        try:
            x = float(sys.argv[1])
            y = float(sys.argv[2])
            z = float(sys.argv[3])

            duration = 4.0
            if len(sys.argv) >= 5:
                duration = float(sys.argv[4])

            target_position = [x, y, z]

            node.solve_and_execute_ik(
                target_position=target_position,
                duration=duration,
                source_label="manual"
            )

        except ValueError:
            node.get_logger().error(
                "Argumentos inválidos. Usa: ik_command_node <x> <y> <z> [duracion]"
            )

        node.destroy_node()
        rclpy.shutdown()
        return

    # ==========================================================
    # MODO TARGET PREDEFINIDO
    # ==========================================================
    # Ejemplo:
    # ros2 run brazo_control ik_command_node center 8
    target_name = sys.argv[1]

    duration = 4.0
    if len(sys.argv) >= 3:
        try:
            duration = float(sys.argv[2])
        except ValueError:
            node.get_logger().warn("Duración inválida. Usando 4.0 segundos.")
            duration = 4.0

    node.execute_target(target_name, duration=duration)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()