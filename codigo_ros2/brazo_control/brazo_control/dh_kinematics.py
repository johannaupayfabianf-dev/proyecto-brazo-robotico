import numpy as np


def translation_matrix(xyz):
    T = np.eye(4)
    T[0:3, 3] = np.array(xyz, dtype=float)
    return T


def rotation_matrix_axis(axis, theta):
    """
    Rotación alrededor de un eje arbitrario usando Rodrigues.
    axis: [x, y, z]
    theta: radianes
    """
    axis = np.array(axis, dtype=float)
    norm = np.linalg.norm(axis)

    if norm < 1e-12:
        raise ValueError("El eje de rotación no puede ser cero.")

    axis = axis / norm
    x, y, z = axis

    c = np.cos(theta)
    s = np.sin(theta)
    C = 1.0 - c

    R = np.array([
        [c + x*x*C,     x*y*C - z*s,   x*z*C + y*s],
        [y*x*C + z*s,   c + y*y*C,     y*z*C - x*s],
        [z*x*C - y*s,   z*y*C + x*s,   c + z*z*C],
    ], dtype=float)

    T = np.eye(4)
    T[0:3, 0:3] = R
    return T


class BrazoDH:
    def __init__(self):
        """
        Modelo cinemático del robot basado en la cadena del URDF.

        Importante:
        Se mantiene el nombre BrazoDH para no romper los nodos existentes.
        Internamente se usa una cadena de transformaciones homogéneas:
        T = Trans(origin_joint) * Rot(axis_joint, q_i)

        Las distancias están en metros.
        """

        # Orígenes y ejes tomados del URDF del robot.
        # Cada joint se modela como:
        # T_i = Trans(xyz_i) * Rot(axis_i, q_i)

        self.joint_origins = [
            [0.000000,  0.000000,  0.054000],   # Joint_1
            [0.013826,  0.001607,  0.070276],   # Joint_2
            [0.000036,  0.000004,  0.120000],   # Joint_3
            [-0.001375, 0.010411,  0.089751],   # Joint_4
            [0.001650, -0.014103,  0.032500],   # Joint_5
        ]

        self.joint_axes = [
            [0.0,       0.0,       1.0],        # Joint_1
            [-0.115469, 0.993311,  0.0],        # Joint_2
            [0.115469, -0.993311,  0.0],        # Joint_3
            [0.000392,  0.000046,  1.0],        # Joint_4
            [0.115318, -0.993329,  0.0],        # Joint_5
        ]

        # TCP aproximado:
        # Punto de trabajo en el centro útil de la garra.
        #
        # Para esta etapa se mantiene el offset usado actualmente
        # en el código y validado como referencia inicial del proyecto:
        #
        #   tcp_offset = [-0.005394, 0.005472, 0.090000] m
        #
        # Este punto representa la punta media funcional de la garra
        # respecto al frame Base_de_la_garra1.
        #
        # Importante:
        # Este valor todavía debe validarse físicamente midiendo
        # la posición real de la punta media de la garra.

        
        self.tcp_offset = [-0.0017, -0.0078, 0.1475]  # TCP efectivo calibrado
        # Límites articulares seguros para IK numérica.
        # Joint_1 se amplía a ±90° para permitir posiciones laterales puras
        # como x=0, y=±0.22.
        self.q_min = np.array([-1.57, -1.30, -1.30, -1.30, -1.40], dtype=float)
        self.q_max = np.array([ 1.57,  1.30,  1.30,  1.30,  1.40], dtype=float)
        # Postura nominal preferida para evitar soluciones pegadas a límites.
        # Esta postura favorece una configuración tipo "codo flexionado",
        # más útil para pick and place que una postura saturada.
        self.q_nominal = np.array([0.0, 0.30, -0.90, 0.0, -0.70], dtype=float)
    def forward_kinematics(self, q):
        """
        q: lista o array de 5 valores en radianes.
        Retorna matriz homogénea 4x4 del TCP.
        """
        if len(q) < 5:
            raise ValueError("Se requieren al menos 5 joints para FK del brazo.")

        q = np.array(q[:5], dtype=float)

        T = np.eye(4)

        for i in range(5):
            T = T @ translation_matrix(self.joint_origins[i])
            T = T @ rotation_matrix_axis(self.joint_axes[i], q[i])

        # Offset fijo hacia el centro de la garra / TCP.
        T = T @ translation_matrix(self.tcp_offset)

        return T

    def wrist_position(self, q):
        """
        Posición de la base de la garra, antes del offset hacia la punta.
        Sirve para validar si el modelo del brazo está correcto.
        """
        if len(q) < 5:
            raise ValueError("Se requieren al menos 5 joints.")

        q = np.array(q[:5], dtype=float)

        T = np.eye(4)

        for i in range(5):
            T = T @ translation_matrix(self.joint_origins[i])
            T = T @ rotation_matrix_axis(self.joint_axes[i], q[i])

        return T[0:3, 3]
    
    def end_effector_position(self, q):
        T = self.forward_kinematics(q)
        return T[0:3, 3]

    def numerical_jacobian_position(self, q, delta=1e-5):
        """
        Jacobiano numérico de posición.
        Retorna matriz 3x5:
        Jv = d[x,y,z] / d[q1,q2,q3,q4,q5]
        """
        q = np.array(q[:5], dtype=float)

        p0 = self.end_effector_position(q)
        J = np.zeros((3, 5))

        for i in range(5):
            q_perturbed = q.copy()
            q_perturbed[i] += delta

            p1 = self.end_effector_position(q_perturbed)
            J[:, i] = (p1 - p0) / delta

        return J

    def dls_inverse(self, J, damping=0.05):
        """
        Pseudoinversa amortiguada DLS:
        J_dls = J^T (J J^T + lambda^2 I)^-1
        """
        J = np.array(J, dtype=float)
        m = J.shape[0]

        return J.T @ np.linalg.inv(
            J @ J.T + (damping ** 2) * np.eye(m)
        )
    def newton_pseudoinverse(self, J, rcond=1e-4):
        """
        Pseudoinversa de Moore-Penrose para cinemática inversa
        tipo Newton-Raphson generalizado.

        Como el Jacobiano es rectangular 3x5, no se usa inversa clásica.
        """
        J = np.array(J, dtype=float)
        return np.linalg.pinv(J, rcond=rcond)
    def joint_limit_cost(self, q):
        """
        Costo que aumenta cuando una solución se acerca a los límites articulares.
        """
        q = np.array(q, dtype=float)
        q_mid = 0.5 * (self.q_min + self.q_max)
        q_range = 0.5 * (self.q_max - self.q_min)

        normalized = (q - q_mid) / q_range
        return float(np.sum(normalized ** 2))
    def singularity_metrics(self, q):
        """
        Métrica de singularidad para Jacobiano rectangular 3x5.
        Se usan valores singulares, no determinante.
        """
        J = self.numerical_jacobian_position(q)
        singular_values = np.linalg.svd(J, compute_uv=False)

        sigma_max = float(np.max(singular_values))
        sigma_min = float(np.min(singular_values))

        if sigma_min < 1e-9:
            condition_number = float("inf")
        else:
            condition_number = sigma_max / sigma_min

        return {
            "singular_values": singular_values,
            "sigma_min": sigma_min,
            "sigma_max": sigma_max,
            "condition_number": condition_number,
        }

    def is_near_singularity(self, q, sigma_threshold=0.005):
        metrics = self.singularity_metrics(q)
        return metrics["sigma_min"] < sigma_threshold

    def inverse_kinematics_position(
        self,
        target_position,
        q_init=None,
        max_iters=700,
        tolerance=0.003,
        damping=0.06,
        step_limit=0.04
    ):
        """
        IK numérica para posición x,y,z.

        Enfoque 1:
        método tipo Newton-Jacobiano con pseudoinversa del Jacobiano,
        preferencia postural y selección de la mejor solución.

        target_position: [x, y, z] en metros.
        q_init: configuración inicial de 5 joints en radianes.
        """

        target_position = np.array(target_position, dtype=float)

        seeds = []

        if q_init is not None:
            seeds.append(np.array(q_init[:5], dtype=float))

        # Semillas adicionales para evitar caer en ramas articulares saturadas.
        seeds.append(self.q_nominal.copy())
        seeds.append(np.array([0.0, 0.10, -1.00, 0.0, -0.80], dtype=float))
        seeds.append(np.array([0.0, 0.50, -1.00, 0.0, -0.60], dtype=float))
        seeds.append(np.array([0.0, 0.80, -0.80, 0.0, -0.50], dtype=float))

        best_q = None
        best_success = False
        best_iters = max_iters
        best_error = float("inf")
        best_score = float("inf")

        for seed in seeds:
            q = np.clip(seed, self.q_min, self.q_max)

            for iteration in range(max_iters):
                current_position = self.end_effector_position(q)
                error = target_position - current_position
                error_norm = np.linalg.norm(error)

                if error_norm < tolerance:
                    break

                J = self.numerical_jacobian_position(q)

                # Pseudoinversa tipo Newton-Jacobiano.
                J_pinv = self.newton_pseudoinverse(J, rcond=1e-4)

                dq_task = J_pinv @ error

                # Término de espacio nulo:
                # empuja la solución hacia una postura nominal sin cambiar
                # significativamente la tarea cartesiana.
                N = np.eye(5) - J_pinv @ J
                dq_null = 0.08 * (self.q_nominal - q)

                dq = dq_task + N @ dq_null

                dq_norm = np.linalg.norm(dq)
                if dq_norm > step_limit:
                    dq = dq * (step_limit / dq_norm)

                q = q + dq
                q = np.clip(q, self.q_min, self.q_max)

            final_position = self.end_effector_position(q)
            final_error = np.linalg.norm(target_position - final_position)

            limit_cost = self.joint_limit_cost(q)
            nominal_cost = np.linalg.norm(q - self.q_nominal)

            # Score total:
            # prioriza bajo error, pero penaliza soluciones pegadas a límites.
            score = final_error + 0.003 * limit_cost + 0.001 * nominal_cost

            success = final_error < tolerance

            if success and not best_success:
                best_q = q.copy()
                best_success = True
                best_iters = iteration
                best_error = final_error
                best_score = score

            elif success and score < best_score:
                best_q = q.copy()
                best_success = True
                best_iters = iteration
                best_error = final_error
                best_score = score

            elif not best_success and score < best_score:
                best_q = q.copy()
                best_iters = iteration
                best_error = final_error
                best_score = score

        return best_q, best_success, best_iters, best_error
    def inverse_kinematics_newton(
        self,
        target_position,
        q_init=None,
        max_iters=700,
        tolerance=0.003,
        damping=0.06,
        step_limit=0.04
    ):
        """
        Cinemática inversa numérica por Newton-Jacobiano.

        Se resuelve iterativamente:

            e_k = p_d - f(q_k)
            J(q_k) = ∂f(q_k)/∂q
            Δq_k = J(q_k)^+ e_k
            q_{k+1} = q_k + Δq_k

        Como la tarea usa solo posición cartesiana [x,y,z] y el robot
        posee 5 articulaciones principales, el Jacobiano es rectangular
        de tamaño 3x5. Por ello se usa pseudoinversa de Moore-Penrose
        en lugar de una inversa clásica.

        Esta función llama internamente a inverse_kinematics_position()
        para mantener compatibilidad con los nodos existentes.
        """
        return self.inverse_kinematics_position(
            target_position=target_position,
            q_init=q_init,
            max_iters=max_iters,
            tolerance=tolerance,
            damping=damping,
            step_limit=step_limit
        )
    def print_fk(self, q):
        T = self.forward_kinematics(q)
        p = T[0:3, 3]

        print("T_0_TCP =")
        print(np.round(T, 4))
        print(f"x = {p[0]:.4f} m")
        print(f"y = {p[1]:.4f} m")
        print(f"z = {p[2]:.4f} m")


if __name__ == "__main__":
    robot = BrazoDH()

    q_home = [0.0, 0.0, 0.0, 0.0, 0.0]
    print("FK en q_home:")
    robot.print_fk(q_home)

    J = robot.numerical_jacobian_position(q_home)
    print("\nJv =")
    print(np.round(J, 4))

    print("\nPrueba IK 1:")
    target = [0.300, 0.000, 0.120]
    q_sol, success, iters, err = robot.inverse_kinematics_newton(
        target_position=target,
        q_init=q_home
    )

    print("target =", target)
    print("success =", success)
    print("iters =", iters)
    print("error =", round(err, 5), "m")
    print("q_sol =", np.round(q_sol, 4))

    p_sol = robot.end_effector_position(q_sol)
    print("p_sol =", np.round(p_sol, 4))

    print("\nMétrica de singularidad:")
    metrics = robot.singularity_metrics(q_sol)
    print("singular_values =", np.round(metrics["singular_values"], 6))
    print("sigma_min =", round(metrics["sigma_min"], 6))
    print("condition_number =", round(metrics["condition_number"], 3))
    print("near_singularity =", robot.is_near_singularity(q_sol))
