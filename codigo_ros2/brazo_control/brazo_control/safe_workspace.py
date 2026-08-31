import numpy as np


# ============================================================
# WORKSPACE SEGURO DEL ROBOT
# ============================================================
# Coordenadas en metros.
#
# Ahora se permite x positivo, x negativo y x = 0.
# La seguridad principal en el plano horizontal se controla con:
#
# r = sqrt(x^2 + y^2)
#
# Esto evita que la punta de la garra intente llegar demasiado cerca
# del eje central de la base, donde el robot no puede plegarse bien.


WORKSPACE_LIMITS = {
    # Límites cartesianos amplios
    "x_min": -0.320,
    "x_max":  0.320,

    "y_min": -0.320,
    "y_max":  0.320,

    "z_min":  0.070,
    "z_max":  0.450,

    # Límite radial horizontal
    # r_min evita puntos demasiado cerca del eje de Joint_1.
    # r_max evita puntos demasiado lejos.
    "r_min": 0.170,
    "r_max": 0.340,
}


# ============================================================
# LÍMITES ARTICULARES SEGUROS
# ============================================================
# Deben coincidir con los límites usados en dh_kinematics.py.
# Son límites prácticos para evitar posturas forzadas.

Q_MIN_SAFE = np.array([-1.57, -1.30, -1.30, -1.30, -1.40], dtype=float)
Q_MAX_SAFE = np.array([ 1.57,  1.30,  1.30,  1.30,  1.40], dtype=float)

def horizontal_radius(x, y):
    return float(np.sqrt(x**2 + y**2))


def is_target_in_workspace(target_position):
    """
    Verifica si un punto cartesiano [x, y, z] está dentro
    del workspace seguro.

    A diferencia del workspace anterior, aquí NO se exige x > 0.
    Se permite x = 0 o x negativo, siempre que el radio horizontal
    sea seguro.
    """
    x, y, z = [float(v) for v in target_position]
    r = horizontal_radius(x, y)

    if x < WORKSPACE_LIMITS["x_min"] or x > WORKSPACE_LIMITS["x_max"]:
        return False

    if y < WORKSPACE_LIMITS["y_min"] or y > WORKSPACE_LIMITS["y_max"]:
        return False

    if z < WORKSPACE_LIMITS["z_min"] or z > WORKSPACE_LIMITS["z_max"]:
        return False

    if r < WORKSPACE_LIMITS["r_min"] or r > WORKSPACE_LIMITS["r_max"]:
        return False

    return True


def workspace_error_message(target_position):
    """
    Mensaje detallado cuando un target está fuera del workspace.
    """
    x, y, z = [float(v) for v in target_position]
    r = horizontal_radius(x, y)

    return (
        "Target fuera del workspace seguro. "
        f"Recibido: x={x:.3f}, y={y:.3f}, z={z:.3f}, r={r:.3f}. "
        "Límites: "
        f"x=[{WORKSPACE_LIMITS['x_min']:.3f}, {WORKSPACE_LIMITS['x_max']:.3f}], "
        f"y=[{WORKSPACE_LIMITS['y_min']:.3f}, {WORKSPACE_LIMITS['y_max']:.3f}], "
        f"z=[{WORKSPACE_LIMITS['z_min']:.3f}, {WORKSPACE_LIMITS['z_max']:.3f}], "
        f"r=[{WORKSPACE_LIMITS['r_min']:.3f}, {WORKSPACE_LIMITS['r_max']:.3f}]"
    )


def classify_ik_error(error_m):
    """
    Clasifica el error final de la cinemática inversa.

    accept: error bajo, movimiento aceptado.
    warn: error moderado, se permite con advertencia.
    reject: error alto, movimiento cancelado.
    """
    error_m = float(error_m)

    if error_m <= 0.005:
        return "accept"

    if error_m <= 0.015:
        return "warn"

    return "reject"


def is_q_inside_safe_limits(q):
    """
    Verifica si la solución articular está dentro de límites seguros.
    """
    q = np.array(q[:5], dtype=float)

    if np.any(q < Q_MIN_SAFE):
        return False

    if np.any(q > Q_MAX_SAFE):
        return False

    return True


def q_limit_error_message(q):
    """
    Mensaje detallado cuando una solución articular sale de límites.
    """
    q = np.array(q[:5], dtype=float)

    return (
        "Solución articular fuera de límites seguros. "
        f"q={np.round(q, 3).tolist()}, "
        f"q_min={np.round(Q_MIN_SAFE, 3).tolist()}, "
        f"q_max={np.round(Q_MAX_SAFE, 3).tolist()}"
    )
def clip_q_to_safe_limits(q):
    """
    Saturación de una configuración articular dentro de límites seguros.
    Útil para control cinemático DLS y nodos que integran q_ref.
    """
    q = np.array(q[:5], dtype=float)
    return np.clip(q, Q_MIN_SAFE, Q_MAX_SAFE)