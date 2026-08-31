#!/usr/bin/env python3

import sys
import json
import time
import threading
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

from std_msgs.msg import String, Float32MultiArray
from sensor_msgs.msg import JointState

try:
    from brazo_control.dh_kinematics import BrazoDH
except Exception:
    from .dh_kinematics import BrazoDH


HOME_Q = np.array([0.0, 0.0, 0.0, 0.0, 0.0], dtype=float)

SAFE_FRONT_Q = np.array([-0.140, -0.130, -1.300, 0.120, -1.350], dtype=float)

GRIPPER_OPEN = -1.545
GRIPPER_CLOSE = 0.0

SAFE_FRONT = np.array([0.200, 0.000, 0.180], dtype=float)

PICK_ABOVE = np.array([0.200, 0.000, 0.180], dtype=float)
PICK_POINT = np.array([0.200, 0.000, 0.080], dtype=float)

PLACE_ABOVE = np.array([0.000, 0.200, 0.180], dtype=float)
PLACE_POINT = np.array([0.000, 0.200, 0.080], dtype=float)

Q_MIN = np.array([-1.57, -1.30, -1.30, -1.30, -1.40], dtype=float)
Q_MAX = np.array([ 1.57,  1.30,  1.30,  1.30,  1.40], dtype=float)

DLS_MAX_TIME = 6.0
DLS_RATE_HZ = 25.0
DLS_DAMPING = 0.055
DLS_KP = 0.80
DLS_TOLERANCE = 0.006
DLS_MAX_DQ_NORM = 0.045

# Parámetros especiales para PLAY DLS / trayectoria operacional
DLS_REPLAY_TOLERANCE = 0.007
DLS_REPLAY_SEGMENT_MAX_TIME = 1.2
DLS_REPLAY_STEP = 0.035

# Corrección de postura para evitar cambios de rama
DLS_POSTURE_KP = 0.10
DLS_MAX_NULL_DQ_NORM = 0.008

# Seguimiento continuo para PLAY DLS fluido
DLS_TRACK_KP = 2.2
DLS_TRACK_POSTURE_KP = 0.45
DLS_TRACK_MAX_NULL_QDOT = 0.35

DLS_CART_SPEED = 0.055          # m/s
DLS_LINE_MIN_DURATION = 1.4     # s
DLS_LINE_MAX_DURATION = 9.0     # s
DLS_LINE_SETTLE_TIME = 0.45     # s
DLS_LINE_GOAL_TOL = 0.012       # m
DLS_LINE_MAX_DQ_STEP = 0.018    # rad por ciclo

class PickPlaceProgramNode(Node):
    def __init__(self):
        super().__init__("pick_place_program_node")

        self.kin = BrazoDH()

        # Escala de velocidad enviada desde la interfaz web
        self.speed_scale = 1.0


        self.current_q = np.zeros(5, dtype=float)
        self.current_gripper = GRIPPER_CLOSE
        self.have_joint_state = False

        self.last_arm_q_ref = None
        self.last_gripper_ref = GRIPPER_CLOSE

        self.task_lock = threading.Lock()
        self.task_running = False
        self.stop_requested = False

        self.recorded_points = []
        self.record_counter = 0

        self.q_ref_pub = self.create_publisher(
            Float32MultiArray,
            "/brazo/q_ref",
            10
        )

        self.status_pub = self.create_publisher(
            String,
            "/teach_pendant/status",
            10
        )

        self.recorded_points_pub = self.create_publisher(
            String,
            "/teach_pendant/recorded_points",
            10
        )

        joint_state_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        self.joint_sub = self.create_subscription(
            JointState,
            "/brazo/joint_states",
            self.joint_state_callback,
            joint_state_qos
        )

        self.command_sub = self.create_subscription(
            String,
            "/teach_pendant/command",
            self.command_callback,
            10
        )

        self.move_xyz_sub = self.create_subscription(
            Float32MultiArray,
            "/teach_pendant/move_xyz",
            self.move_xyz_callback,
            10
        )

        self.publish_status("Backend Teach Pendant iniciado. Esperando comandos.")
        self.get_logger().info("pick_place_program_node listo.")

    # ========================================================
    # Callbacks
    # ========================================================

    def joint_state_callback(self, msg):
        name_to_pos = {}

        for name, pos in zip(msg.name, msg.position):
            name_to_pos[name] = float(pos)

        joint_names = ["Joint_1", "Joint_2", "Joint_3", "Joint_4", "Joint_5"]

        if all(j in name_to_pos for j in joint_names):
            self.current_q = np.array(
                [name_to_pos[j] for j in joint_names],
                dtype=float
            )
            self.have_joint_state = True

        if "Joint_Griper" in name_to_pos:
            self.current_gripper = float(name_to_pos["Joint_Griper"])

    def command_callback(self, msg):
        command = msg.data.strip()
        self.run_command(command)

    def move_xyz_callback(self, msg):
        if len(msg.data) < 3:
            self.publish_status("ERROR: move_xyz requiere [x, y, z].")
            return

        target = np.array(
            [float(msg.data[0]), float(msg.data[1]), float(msg.data[2])],
            dtype=float
        )

        self.start_async_task(self.move_to_xyz_dls, target, "move_xyz", True)

    # ========================================================
    # Utilidades ROS
    # ========================================================

    def publish_status(self, text):
        msg = String()
        msg.data = str(text)
        self.status_pub.publish(msg)
        self.get_logger().info(str(text))

    def gripper_state_from_value(self, value):
        try:
            value = float(value)
        except Exception:
            value = 0.0

        return "OPEN" if value < -0.70 else "CLOSE"

    def waypoint_description(self, index, gripper_state=None):
        try:
            index = int(index)
        except Exception:
            index = len(self.recorded_points) + 1

        if index < 1:
            index = len(self.recorded_points) + 1

        labels = [
            "Arriba del fusible",
            "Abajo en el fusible",
            "Arriba del fusible",
            "Arriba del destino",
            "Abajo en destino",
            "Arriba del destino",
        ]

        if 1 <= index <= len(labels):
            return labels[index - 1]

        return f"Waypoint enseñado {index}"

    def publish_recorded_points(self):
        if not hasattr(self, "recorded_points_pub"):
            return

        points = []

        for idx, point in enumerate(self.recorded_points, start=1):
            q = point.get("q", [0.0, 0.0, 0.0, 0.0, 0.0])
            xyz = point.get("xyz", [0.0, 0.0, 0.0])
            gripper = float(point.get("gripper", 0.0))
            gripper_state = self.gripper_state_from_value(gripper)

            points.append({
                "index": idx,
                "name": point.get("name", f"P{idx}"),
                "description": point.get("description", self.waypoint_description(idx, gripper_state)),
                "q": [float(v) for v in q],
                "xyz": [float(v) for v in xyz],
                "gripper": gripper,
                "gripper_state": gripper_state,
            })

        payload = {
            "count": len(points),
            "points": points,
        }

        msg = String()
        msg.data = json.dumps(payload)
        self.recorded_points_pub.publish(msg)

    def publish_q_ref(self, q_full):
        q_full = list(q_full)

        if len(q_full) != 6:
            self.publish_status("ERROR: q_ref debe tener 6 valores.")
            return

        msg = Float32MultiArray()
        msg.data = [float(v) for v in q_full]
        self.q_ref_pub.publish(msg)

        self.last_arm_q_ref = np.array(q_full[:5], dtype=float)
        self.last_gripper_ref = float(q_full[5])

    def start_async_task(self, func, *args):
        with self.task_lock:
            if self.task_running:
                self.publish_status("Robot ocupado. Espere a que termine la tarea actual.")
                return

            self.task_running = True
            self.stop_requested = False

        thread = threading.Thread(
            target=self._task_wrapper,
            args=(func, args),
            daemon=True
        )
        thread.start()

    def _task_wrapper(self, func, args):
        try:
            func(*args)
        except Exception as exc:
            self.publish_status(f"ERROR en tarea: {exc}")
            self.get_logger().error(str(exc))
        finally:
            with self.task_lock:
                self.task_running = False

    # ========================================================
    # Comandos
    # ========================================================

    def parse_repeat_count(self, parts):
        repeat_count = 1

        if len(parts) >= 2:
            try:
                repeat_count = int(parts[1])
            except ValueError:
                repeat_count = 1

        return max(1, min(repeat_count, 50))

    def run_command(self, command):
        if command == "":
            return

        self.publish_status(f"Comando recibido: {command}")

        if command == "stop":
            self.stop_requested = True
            self.publish_status("STOP solicitado.")
            return
        
        if command.startswith("speed "):
            parts = command.split()

            try:
                value = float(parts[1])
            except Exception:
                value = 1.0

            self.speed_scale = max(0.30, min(value, 1.30))
            self.publish_status(f"Velocidad configurada: {self.speed_scale:.2f}x")
            return



        if command == "home":
            self.start_async_task(self.go_home)
            return

        if command == "safe":
            self.start_async_task(self.go_safe_front_joint)
            return

        if command == "open":
            self.start_async_task(self.move_gripper, GRIPPER_OPEN)
            return

        if command == "close":
            self.start_async_task(self.move_gripper, GRIPPER_CLOSE)
            return

        if command == "run":
            self.start_async_task(self.run_program)
            return

        if command == "pick_above":
            self.start_async_task(self.go_safe_front_joint)
            return

        if command == "pick":
            self.start_async_task(self.move_to_xyz_dls, PICK_POINT, "pick", True)
            return

        if command == "place_above":
            self.start_async_task(self.move_to_xyz_dls, PLACE_ABOVE, "place_above", True)
            return

        if command == "place":
            self.start_async_task(self.move_to_xyz_dls, PLACE_POINT, "place", True)
            return

        if command == "record":
            self.record_current_point()
            return

        if command == "clear_recording":
            self.clear_recording()
            return

        if command == "list_recording":
            self.list_recording()
            return

        if command.startswith("play_recording"):
            parts = command.split()
            repeat_count = self.parse_repeat_count(parts)
            self.start_async_task(self.play_recording_joint, repeat_count)
            return

        if command.startswith("play_joint"):
            parts = command.split()
            repeat_count = self.parse_repeat_count(parts)
            self.start_async_task(self.play_recording_joint, repeat_count)
            return

        if command.startswith("play_dls"):
            parts = command.split()
            repeat_count = self.parse_repeat_count(parts)
            self.start_async_task(self.play_recording_dls, repeat_count)
            return

        if command.startswith("move "):
            parts = command.split()

            if len(parts) != 4:
                self.publish_status("ERROR: comando move debe ser: move x y z")
                return

            try:
                target = np.array(
                    [float(parts[1]), float(parts[2]), float(parts[3])],
                    dtype=float
                )
            except ValueError:
                self.publish_status("ERROR: coordenadas move inválidas.")
                return

            self.start_async_task(self.move_to_xyz_dls, target, "move", True)
            return

        self.publish_status(f"ERROR: comando desconocido: {command}")

    # ========================================================
    # Movimiento articular
    # ========================================================

    def get_start_arm_q(self):
        if self.last_arm_q_ref is not None:
            return np.array(self.last_arm_q_ref, dtype=float)

        if self.have_joint_state:
            return np.array(self.current_q, dtype=float)

        return np.array(HOME_Q, dtype=float)

    def get_start_gripper(self):
        return float(self.last_gripper_ref)

    def move_to_q_arm(self, q_target, duration=2.5, label="move_q"):
        q_target = np.array(q_target, dtype=float)
        q_target = np.clip(q_target, Q_MIN, Q_MAX)

        gripper = self.get_start_gripper()
        q_full_target = list(q_target) + [gripper]

        self.move_to_q_full(q_full_target, duration=duration, label=label)

    def move_to_q_full(self, q_full_target, duration=2.5, label="move_q_full"):
        q_full_target = np.array(q_full_target, dtype=float)

        if len(q_full_target) != 6:
            self.publish_status("ERROR: move_to_q_full requiere 6 valores.")
            return

        q_arm_target = np.clip(q_full_target[:5], Q_MIN, Q_MAX)
        gripper_target = float(q_full_target[5])

        q_arm_start = self.get_start_arm_q()
        gripper_start = self.get_start_gripper()

        q_full_start = np.array(list(q_arm_start) + [gripper_start], dtype=float)
        q_full_target = np.array(list(q_arm_target) + [gripper_target], dtype=float)

        speed_scale = getattr(self, "speed_scale", 1.0)
        effective_duration = duration / max(0.30, speed_scale)
        effective_duration = max(0.35, effective_duration)

        rate_hz = 25.0
        dt = 1.0 / rate_hz
        steps = max(2, int(effective_duration * rate_hz))

        self.publish_status(f"{label}: trayectoria articular iniciada.")

        for k in range(steps + 1):
            if self.stop_requested:
                self.publish_status(f"{label}: cancelado por STOP.")
                return

            s = k / float(steps)
            a = 3.0 * s * s - 2.0 * s * s * s

            q_cmd = q_full_start + a * (q_full_target - q_full_start)

            self.publish_q_ref(q_cmd)
            time.sleep(dt)

        self.publish_q_ref(q_full_target)
        self.publish_status(f"{label}: trayectoria articular finalizada.")

    def go_home(self):
        self.publish_status("Moviendo a HOME.")
        self.move_to_q_arm(HOME_Q, duration=3.0, label="HOME")
        self.publish_status("HOME terminado.")

    def go_safe_front_joint(self):
        self.publish_status("Moviendo a SAFE mediante trayectoria articular.")
        self.move_to_q_arm(SAFE_FRONT_Q, duration=3.0, label="SAFE")
        self.publish_status("SAFE terminado.")

    def move_gripper(self, gripper_target):
        if self.last_arm_q_ref is None:
            if self.have_joint_state:
                self.last_arm_q_ref = np.array(self.current_q, dtype=float)
            else:
                self.last_arm_q_ref = np.array(HOME_Q, dtype=float)

        q_full = list(self.last_arm_q_ref) + [float(gripper_target)]

        label = "ABRIR GARRA" if gripper_target < -0.5 else "CERRAR GARRA"

        self.publish_status(f"{label}: iniciando.")
        self.move_to_q_full(q_full, duration=0.8, label=label)
        self.publish_status(f"{label}: terminado.")

    # ========================================================
    # Cinemática y DLS
    # ========================================================

    def compensate_target_position(self, target):
        x = float(target[0])
        y = float(target[1])
        z = float(target[2])

        if z >= 0.24:
            dz_front = 0.019
        elif z >= 0.18:
            dz_front = 0.010
        elif z > 0.12:
            dz_front = (z - 0.12) / (0.18 - 0.12) * 0.010
        else:
            dz_front = 0.0

        dz_lateral = 0.001 if z >= 0.20 else 0.0

        z_cmd = z - dz_front - dz_lateral

        return np.array([x, y, z_cmd], dtype=float)

    def fk_position(self, q):
        q = np.array(q, dtype=float)

        method_names = [
            "forward_kinematics",
            "fk",
            "compute_fk",
            "get_fk",
            "end_effector_position",
        ]

        for name in method_names:
            if hasattr(self.kin, name):
                result = getattr(self.kin, name)(q)
                pos = self.extract_position(result)
                if pos is not None:
                    return pos

        raise RuntimeError("No se pudo obtener FK desde BrazoDH.")

    def extract_position(self, result):
        if result is None:
            return None

        if isinstance(result, dict):
            for key in ["position", "p", "pos", "tcp", "ee_position"]:
                if key in result:
                    return self.extract_position(result[key])

        try:
            arr_float = np.array(result, dtype=float)

            if arr_float.shape == (3,):
                return arr_float.astype(float)

            if arr_float.shape == (4, 4):
                return arr_float[:3, 3].astype(float)

            if len(arr_float.shape) == 2 and arr_float.shape[0] >= 3 and arr_float.shape[1] >= 4:
                return arr_float[:3, 3].astype(float)

        except Exception:
            pass

        if isinstance(result, (list, tuple)):
            for item in reversed(result):
                pos = self.extract_position(item)
                if pos is not None:
                    return pos

        return None

    def jacobian_position(self, q):
        q = np.array(q, dtype=float)

        method_names = [
            "jacobian",
            "compute_jacobian",
            "geometric_jacobian",
            "jacobian_position",
            "get_jacobian",
        ]

        for name in method_names:
            if hasattr(self.kin, name):
                result = getattr(self.kin, name)(q)
                J = self.extract_jacobian(result)

                if J is not None:
                    return J

        return self.numeric_jacobian(q)

    def extract_jacobian(self, result):
        if result is None:
            return None

        if isinstance(result, dict):
            for key in ["J", "jacobian", "Jv"]:
                if key in result:
                    return self.extract_jacobian(result[key])

        if isinstance(result, (list, tuple)):
            for item in result:
                J = self.extract_jacobian(item)
                if J is not None:
                    return J

        try:
            arr = np.array(result, dtype=float)

            if arr.shape == (3, 5):
                return arr

            if arr.shape == (6, 5):
                return arr[:3, :]

            if arr.shape[0] >= 3 and arr.shape[1] >= 5:
                return arr[:3, :5]

        except Exception:
            return None

        return None

    def numeric_jacobian(self, q):
        q = np.array(q, dtype=float)

        eps = 1e-5
        J = np.zeros((3, 5), dtype=float)

        p0 = self.fk_position(q)

        for i in range(5):
            q_eps = np.array(q, dtype=float)
            q_eps[i] += eps

            p_eps = self.fk_position(q_eps)
            J[:, i] = (p_eps - p0) / eps

        return J



    def solve_dls_to_position(self, target_cmd, label="DLS", q_hint=None, max_time=None, tolerance=None):
        target_cmd = np.array(target_cmd, dtype=float)

        if max_time is None:
            max_time = DLS_MAX_TIME

        if tolerance is None:
            tolerance = DLS_TOLERANCE

        q_ref = self.get_start_arm_q()
        q_ref = np.clip(q_ref, Q_MIN, Q_MAX)

        if q_hint is not None:
            q_hint = np.array(q_hint, dtype=float)
            q_hint = np.clip(q_hint, Q_MIN, Q_MAX)

        gripper = self.get_start_gripper()

        dt = 1.0 / DLS_RATE_HZ
        steps = max(1, int(max_time * DLS_RATE_HZ))

        last_error_norm = None

        for _ in range(steps):
            if self.stop_requested:
                self.publish_status(f"{label}: cancelado por STOP.")
                return False

            p_current = self.fk_position(q_ref)
            error = target_cmd - p_current
            error_norm = float(np.linalg.norm(error))
            last_error_norm = error_norm

            if error_norm < tolerance:
                self.publish_status(
                    f"{label}: objetivo alcanzado. Error={error_norm:.4f} m."
                )
                return True

            J = self.jacobian_position(q_ref)

            JJt = J @ J.T
            damp_matrix = (DLS_DAMPING ** 2) * np.eye(3)
            J_dls = J.T @ np.linalg.inv(JJt + damp_matrix)

            # Tarea principal: seguir XYZ
            xdot = DLS_KP * error
            dq_task = J_dls @ xdot

            dq = dq_task

            # Tarea secundaria: mantener postura parecida a la grabada
            if q_hint is not None:
                N = np.eye(5) - J_dls @ J
                dq_null = DLS_POSTURE_KP * (N @ (q_hint - q_ref))

                dq_null_norm = float(np.linalg.norm(dq_null))

                if dq_null_norm > DLS_MAX_NULL_DQ_NORM:
                    dq_null = dq_null * (DLS_MAX_NULL_DQ_NORM / dq_null_norm)

                dq = dq_task + dq_null

            dq_norm = float(np.linalg.norm(dq))

            if dq_norm > DLS_MAX_DQ_NORM:
                dq = dq * (DLS_MAX_DQ_NORM / dq_norm)

            q_ref = q_ref + dq
            q_ref = np.clip(q_ref, Q_MIN, Q_MAX)

            q_full = list(q_ref) + [gripper]
            self.publish_q_ref(q_full)

            time.sleep(dt)

        self.publish_q_ref(list(q_ref) + [gripper])

        if last_error_norm is None:
            last_error_norm = 999.0

        self.publish_status(
            f"{label}: terminó por límite de tiempo corto. Error final modelo={last_error_norm:.4f} m."
        )

        # Para replay aceptamos un error un poco mayor para no quedarse esperando.
        return last_error_norm < max(tolerance * 1.5, 0.012)

    def move_to_xyz_dls(self, target, label="DLS", compensate=True):
        target = np.array(target, dtype=float)

        if compensate:
            target_cmd = self.compensate_target_position(target)
        else:
            target_cmd = target

        self.publish_status(
            f"{label}: objetivo XYZ [{target[0]:.3f}, {target[1]:.3f}, {target[2]:.3f}], "
            f"referencia DLS [{target_cmd[0]:.3f}, {target_cmd[1]:.3f}, {target_cmd[2]:.3f}]."
        )

        ok = self.solve_dls_to_position(target_cmd, label)

        if ok:
            self.publish_status(f"{label}: movimiento DLS finalizado correctamente.")
        else:
            self.publish_status(f"{label}: movimiento DLS finalizado con error alto.")

    
    def move_to_xyz_dls_line(self, target, label="DLS_LINE", compensate=False, q_hint=None):
        target = np.array(target, dtype=float)

        if compensate:
            target_cmd = self.compensate_target_position(target)
        else:
            target_cmd = target

        q_ref = self.get_start_arm_q()
        q_ref = np.clip(q_ref, Q_MIN, Q_MAX)

        p_start = self.fk_position(q_ref)
        delta_p = target_cmd - p_start
        distance = float(np.linalg.norm(delta_p))

        if distance < DLS_LINE_GOAL_TOL:
            self.publish_status(
                f"{label}: punto ya alcanzado. Distancia={distance:.4f} m."
            )
            return True

        speed_scale = getattr(self, "speed_scale", 1.0)
        cart_speed = DLS_CART_SPEED * max(0.30, speed_scale)

        duration = distance / cart_speed
        duration = max(
            DLS_LINE_MIN_DURATION / max(0.70, speed_scale),
            min(duration, DLS_LINE_MAX_DURATION)
        )

        rate_hz = DLS_RATE_HZ
        dt = 1.0 / rate_hz
        steps = max(2, int(duration * rate_hz))

        if q_hint is not None:
            q_hint = np.array(q_hint, dtype=float)
            q_hint = np.clip(q_hint, Q_MIN, Q_MAX)

        gripper = self.get_start_gripper()

        self.publish_status(
            f"{label}: trayectoria operacional continua iniciada. "
            f"Distancia={distance:.3f} m, duración={duration:.2f} s."
        )

        last_error_norm = None

        for k in range(steps + 1):
            if self.stop_requested:
                self.publish_status(f"{label}: cancelado por STOP.")
                return False

            s = k / float(steps)

            # Perfil cúbico suave en el espacio operacional
            a = 3.0 * s * s - 2.0 * s * s * s
            adot = (6.0 * s - 6.0 * s * s) / duration

            p_des = p_start + a * delta_p
            v_des = adot * delta_p

            p_current = self.fk_position(q_ref)
            error = p_des - p_current
            error_norm = float(np.linalg.norm(error))
            last_error_norm = error_norm

            J = self.jacobian_position(q_ref)

            JJt = J @ J.T
            damp_matrix = (DLS_DAMPING ** 2) * np.eye(3)
            J_dls = J.T @ np.linalg.inv(JJt + damp_matrix)

            # Seguimiento cartesiano continuo
            xdot_cmd = v_des + DLS_TRACK_KP * error
            qdot_task = J_dls @ xdot_cmd

            qdot = qdot_task

            # Tarea secundaria: mantener postura parecida a la grabada
            if q_hint is not None:
                N = np.eye(5) - J_dls @ J
                qdot_null = DLS_TRACK_POSTURE_KP * (N @ (q_hint - q_ref))

                qdot_null_norm = float(np.linalg.norm(qdot_null))
                if qdot_null_norm > DLS_TRACK_MAX_NULL_QDOT:
                    qdot_null = qdot_null * (DLS_TRACK_MAX_NULL_QDOT / qdot_null_norm)

                qdot = qdot_task + qdot_null

            dq = qdot * dt

            dq_norm = float(np.linalg.norm(dq))
            if dq_norm > DLS_LINE_MAX_DQ_STEP:
                dq = dq * (DLS_LINE_MAX_DQ_STEP / dq_norm)

            q_ref = q_ref + dq
            q_ref = np.clip(q_ref, Q_MIN, Q_MAX)

            self.publish_q_ref(list(q_ref) + [gripper])
            time.sleep(dt)

        # Corrección final corta
        settle_steps = max(1, int(DLS_LINE_SETTLE_TIME * rate_hz))

        for _ in range(settle_steps):
            if self.stop_requested:
                self.publish_status(f"{label}: cancelado por STOP.")
                return False

            p_current = self.fk_position(q_ref)
            error = target_cmd - p_current
            error_norm = float(np.linalg.norm(error))
            last_error_norm = error_norm

            if error_norm < DLS_LINE_GOAL_TOL:
                break

            J = self.jacobian_position(q_ref)

            JJt = J @ J.T
            damp_matrix = (DLS_DAMPING ** 2) * np.eye(3)
            J_dls = J.T @ np.linalg.inv(JJt + damp_matrix)

            qdot_task = J_dls @ (DLS_TRACK_KP * error)
            qdot = qdot_task

            if q_hint is not None:
                N = np.eye(5) - J_dls @ J
                qdot_null = DLS_TRACK_POSTURE_KP * (N @ (q_hint - q_ref))

                qdot_null_norm = float(np.linalg.norm(qdot_null))
                if qdot_null_norm > DLS_TRACK_MAX_NULL_QDOT:
                    qdot_null = qdot_null * (DLS_TRACK_MAX_NULL_QDOT / qdot_null_norm)

                qdot = qdot_task + qdot_null

            dq = qdot * dt

            dq_norm = float(np.linalg.norm(dq))
            if dq_norm > DLS_LINE_MAX_DQ_STEP:
                dq = dq * (DLS_LINE_MAX_DQ_STEP / dq_norm)

            q_ref = q_ref + dq
            q_ref = np.clip(q_ref, Q_MIN, Q_MAX)

            self.publish_q_ref(list(q_ref) + [gripper])
            time.sleep(dt)

        if last_error_norm is None:
            last_error_norm = 999.0

        self.publish_status(
            f"{label}: trayectoria operacional continua finalizada. "
            f"Error final modelo={last_error_norm:.4f} m."
        )

        return last_error_norm < 0.030
    # ========================================================
    # Pick and place
    # ========================================================

    def run_program(self):
        self.publish_status("Programa pick-and-place iniciado.")

        steps = [
            ("HOME", self.go_home),
            ("abrir_garra", lambda: self.move_gripper(GRIPPER_OPEN)),
            ("safe_front", self.go_safe_front_joint),
            ("pick_above", self.go_safe_front_joint),
            ("pick_point", lambda: self.move_to_xyz_dls_line(PICK_POINT, "pick_point", compensate=True)),
            ("cerrar_garra", lambda: self.move_gripper(GRIPPER_CLOSE)),
            ("espera_agarre", lambda: time.sleep(0.6)),
            ("subir_pick", self.go_safe_front_joint),
            ("safe_front_transicion", self.go_safe_front_joint),
            ("place_above", lambda: self.move_to_xyz_dls_line(PLACE_ABOVE, "place_above", compensate=True)),
            ("place_point", lambda: self.move_to_xyz_dls_line(PLACE_POINT, "place_point", compensate=True)),
            ("abrir_garra", lambda: self.move_gripper(GRIPPER_OPEN)),
            ("espera_suelta", lambda: time.sleep(0.6)),
            ("subir_place", lambda: self.move_to_xyz_dls_line(PLACE_ABOVE, "subir_place", compensate=True)),
            ("safe_front_final", self.go_safe_front_joint),
            ("cerrar_garra_final", lambda: self.move_gripper(GRIPPER_CLOSE)),
            ("HOME_final", self.go_home),
        ]

        total = len(steps)

        for i, (name, func) in enumerate(steps, start=1):
            if self.stop_requested:
                self.publish_status(f"Programa cancelado por STOP en paso {i}/{total}: {name}.")
                return

            self.publish_status(f"Paso {i}/{total}: {name}")
            func()

        self.publish_status("Programa pick-and-place terminado.")

    # ========================================================
    # Teach & Replay
    # ========================================================

    def record_current_point(self):
        if not self.have_joint_state:
            self.publish_status("ERROR: no hay joint_states para grabar punto.")
            return

        q = np.array(self.current_q, dtype=float)

        try:
            xyz = self.fk_position(q)
        except Exception as exc:
            self.publish_status(f"ERROR: no se pudo calcular XYZ del punto: {exc}")
            return

        self.record_counter = len(self.recorded_points) + 1
        point_name = f"P{self.record_counter}"

        gripper_value = float(self.current_gripper)
        gripper_state = self.gripper_state_from_value(gripper_value)

        point = {
            "name": point_name,
            "description": self.waypoint_description(self.record_counter, gripper_state),
            "q": [float(v) for v in q],
            "xyz": [float(v) for v in xyz],
            "gripper": gripper_value,
            "gripper_state": gripper_state,
            "stamp": time.time(),
        }

        self.recorded_points.append(point)
        self.publish_recorded_points()

        self.publish_status(
            f"Grabado {point_name} terminado: "
            f"XYZ=[{point['xyz'][0]:.3f}, {point['xyz'][1]:.3f}, {point['xyz'][2]:.3f}] | "
            f"q=[{point['q'][0]:.3f}, {point['q'][1]:.3f}, {point['q'][2]:.3f}, "
            f"{point['q'][3]:.3f}, {point['q'][4]:.3f}] | "
            f"gripper={point['gripper']:.3f}"
        )

    def clear_recording(self):
        self.recorded_points = []
        self.record_counter = 0

        self.publish_recorded_points()
        self.publish_status("Programa grabado limpiado.")

    def list_recording(self):
        self.publish_recorded_points()

        if len(self.recorded_points) == 0:
            self.publish_status("Programa grabado vacío.")
            return

        lines = []
        lines.append(f"Programa grabado: {len(self.recorded_points)} punto(s).")

        for idx, point in enumerate(self.recorded_points, start=1):
            q = point["q"]
            xyz = point.get("xyz", [0.0, 0.0, 0.0])
            gripper = point["gripper"]

            lines.append(
                f"{idx}. {point['name']} | "
                f"XYZ=[{xyz[0]:.3f}, {xyz[1]:.3f}, {xyz[2]:.3f}] | "
                f"q=[{q[0]:.3f}, {q[1]:.3f}, {q[2]:.3f}, {q[3]:.3f}, {q[4]:.3f}] | "
                f"gripper={gripper:.3f}"
            )

        self.publish_status("\n".join(lines))

    def play_recording_joint(self, repeat_count=1):
        if len(self.recorded_points) == 0:
            self.publish_status("ERROR: no hay puntos grabados para reproducir.")
            return

        repeat_count = max(1, min(int(repeat_count), 50))
        total_points = len(self.recorded_points)

        self.publish_status(
            f"Iniciando PLAY JOINT: {total_points} punto(s), "
            f"{repeat_count} repetición(es)."
        )

        for rep in range(repeat_count):
            if self.stop_requested:
                self.publish_status(f"PLAY JOINT cancelado antes de repetición {rep + 1}.")
                return

            self.publish_status(f"PLAY JOINT repetición {rep + 1}/{repeat_count}.")

            for idx, point in enumerate(self.recorded_points):
                if self.stop_requested:
                    self.publish_status(
                        f"PLAY JOINT cancelado en repetición {rep + 1}, "
                        f"punto {idx + 1}/{total_points}."
                    )
                    return

                q_target = np.array(point["q"], dtype=float)
                gripper_target = float(point["gripper"])
                q_full_target = list(q_target) + [gripper_target]

                self.publish_status(
                    f"PLAY JOINT {rep + 1}/{repeat_count} - "
                    f"{point.get('name', 'P')}"
                )

                self.move_to_q_full(
                    q_full_target,
                    duration=2.0,
                    label=f"PLAY JOINT {point.get('name', 'P')}"
                )

                time.sleep(0.25)

        self.publish_status(
            f"PLAY JOINT finalizado. {repeat_count} repetición(es) completada(s)."
        )

    def play_recording_dls(self, repeat_count=1):
        if len(self.recorded_points) == 0:
            self.publish_status("ERROR: no hay puntos grabados para reproducir con DLS.")
            return

        repeat_count = max(1, min(int(repeat_count), 50))
        total_points = len(self.recorded_points)

        self.publish_status(
            f"Iniciando PLAY DLS estabilizado: {total_points} punto(s), "
            f"{repeat_count} repetición(es)."
        )

        for rep in range(repeat_count):
            if self.stop_requested:
                self.publish_status(f"PLAY DLS cancelado antes de repetición {rep + 1}.")
                return

            self.publish_status(f"PLAY DLS repetición {rep + 1}/{repeat_count}.")

            # Preposicionamiento seguro al primer punto grabado.
            # Esto evita que el DLS arranque desde una rama mala.
            first_point = self.recorded_points[0]
            first_q = np.array(first_point["q"], dtype=float)
            first_gripper = float(first_point["gripper"])
            first_q_full = list(first_q) + [first_gripper]

            self.publish_status(
                f"PLAY DLS: preposicionamiento articular a {first_point.get('name', 'P1')}."
            )

            self.move_to_q_full(
                first_q_full,
                duration=2.0,
                label=f"PLAY DLS START {first_point.get('name', 'P1')}"
            )

            time.sleep(0.25)

            # Si solo hay un punto, no hay trayectoria operacional que reproducir.
            if total_points == 1:
                continue

            # Desde el segundo punto en adelante se usa DLS operacional.
            for idx, point in enumerate(self.recorded_points[1:], start=2):
                if self.stop_requested:
                    self.publish_status(
                        f"PLAY DLS cancelado en repetición {rep + 1}, "
                        f"punto {idx}/{total_points}."
                    )
                    return

                xyz = np.array(point["xyz"], dtype=float)
                q_hint = np.array(point["q"], dtype=float)
                gripper_target = float(point["gripper"])

                self.publish_status(
                    f"PLAY DLS {rep + 1}/{repeat_count} - "
                    f"{point.get('name', 'P')} | "
                    f"XYZ=[{xyz[0]:.3f}, {xyz[1]:.3f}, {xyz[2]:.3f}] | "
                    f"con postura guía q grabada."
                )

                self.move_to_xyz_dls_line(
                    xyz,
                    label=f"PLAY DLS {point.get('name', 'P')}",
                    compensate=False,
                    q_hint=q_hint
                )

                if abs(gripper_target - self.get_start_gripper()) > 0.08:
                    self.move_gripper(gripper_target)
                    time.sleep(0.15)
                else:
                    self.last_gripper_ref = gripper_target

        self.publish_status(
            f"PLAY DLS estabilizado finalizado. "
            f"{repeat_count} repetición(es) completada(s)."
        )

def main(args=None):
    rclpy.init(args=args)

    node = PickPlaceProgramNode()

    try:
        node.get_logger().info("pick_place_program_node listo.")
        rclpy.spin(node)
    except KeyboardInterrupt:
        try:
            node.publish_status("Backend detenido por teclado.")
        except Exception:
            pass
    finally:
        node.destroy_node()

        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
