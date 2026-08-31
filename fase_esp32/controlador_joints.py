#!/usr/bin/env python3
# ============================================================
#  controlador_joints.py
#
#  Controlador de joints con:
#   - Límites articulares basados en la geometría del URDF
#   - Detección de colisión con el suelo (z < 0.05 m)
#   - Detección de auto-colisión entre links
#   - Límite de workspace (radio máximo alcanzable)
#   - Movimiento suave con interpolación
#   - Advertencias antes de ejecutar movimientos peligrosos
#
#  Uso: python controlador_joints.py
# ============================================================

import socket
import json
import math
import time
import threading
import numpy as np

# ─── CONFIGURACIÓN ────────────────────────────────────────
ESP32_IP      = "192.168.1.103"
ESP32_PORT    = 9997   # puerto de RECEPCIÓN del ESP32 (envía comandos aquí)
LISTEN_PORT   = 9998   # puerto de FEEDBACK del ESP32 (recibe posición aquí)
# ──────────────────────────────────────────────────────────

JOINT_NAMES = ['Joint_1', 'Joint_2', 'Joint_3', 'Joint_4', 'Joint_Griper']
NUM_JOINTS  = 5

# ─── LÍMITES ARTICULARES (grados) ─────────────────────────
# Basados en análisis de la geometría del URDF Ensamblecomplete
# J2 > 65° causa colisión con el suelo (verificado numéricamente)
JOINT_MIN_DEG = [-180, -90, -120, -90, -45]
JOINT_MAX_DEG = [ 180,  65,  120,  90,  45]

JOINT_DESCRIPTIONS = [
    "Rotación base (horizontal)",
    "Elevación brazo  [límite +65° evita colisión suelo]",
    "Codo",
    "Muñeca",
    "Gripper",
]

# ─── PARÁMETROS DE COLISIÓN ────────────────────────────────
MIN_Z_SUELO        = 0.05   # m — altura mínima sobre el suelo
MIN_DIST_LINKS     = 0.08   # m — distancia mínima entre links no adyacentes
MAX_WORKSPACE_R    = 2.20   # m — radio máximo del workspace
MIN_WORKSPACE_R    = 0.15   # m — radio mínimo (evita singularidad)

# ─── FK EXACTA DEL URDF ────────────────────────────────────
def _Rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1,0,0,0],[0,c,-s,0],[0,s,c,0],[0,0,0,1]], float)

def _Rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c,-s,0,0],[s,c,0,0],[0,0,1,0],[0,0,0,1]], float)

def _T(x, y, z):
    return np.array([[1,0,0,x],[0,1,0,y],[0,0,1,z],[0,0,0,1]], float)

def fk_frames(q_rad):
    """Retorna lista de matrices 4x4 para cada frame de la cadena."""
    q1, q2, q3, q4, q5 = q_rad
    frames = [np.eye(4)]                                  # base

    M = _T(0, 0, 0.450) @ _Rz(-q1)
    frames.append(M.copy())                               # frame J1

    M @= _T(0.270, -0.003, 0.274) @ _Rx(-q2)
    frames.append(M.copy())                               # frame J2

    M @= _T(0, 0, 0.860) @ _Rx(-q3)
    frames.append(M.copy())                               # frame J3

    M @= _T(-0.420, 0.700, 0) @ _Rx(+q4)
    frames.append(M.copy())                               # frame J4

    M @= _T(0.080, 0.445, 0.028) @ _Rz(-q5)
    frames.append(M.copy())                               # EEF

    return frames

def get_positions(q_rad):
    """Retorna lista de posiciones xyz de cada frame."""
    return [f[0:3, 3] for f in fk_frames(q_rad)]

# ─── VERIFICADOR DE COLISIONES ─────────────────────────────
def verificar_colisiones(q_deg):
    """
    Verifica si la configuración es segura.
    Retorna (seguro: bool, advertencias: list[str])
    """
    q_rad = [math.radians(a) for a in q_deg]
    advertencias = []

    # 1. Límites articulares
    for i in range(NUM_JOINTS):
        if q_deg[i] < JOINT_MIN_DEG[i] or q_deg[i] > JOINT_MAX_DEG[i]:
            advertencias.append(
                f"[FUERA DE RANGO] {JOINT_NAMES[i]}: {q_deg[i]:.1f}° fuera de rango "
                f"[{JOINT_MIN_DEG[i]}°, {JOINT_MAX_DEG[i]}°]"
            )

    if advertencias:
        return False, advertencias

    # 2. FK para análisis de colisiones
    positions = get_positions(q_rad)
    eef = positions[-1]

    # 3. Colisión con el suelo
    for i, pos in enumerate(positions[1:], 1):
        if pos[2] < MIN_Z_SUELO:
            advertencias.append(
                f"[COLISION] Colision con suelo: Link {i} en z={pos[2]:.3f}m "
                f"(mínimo {MIN_Z_SUELO}m)"
            )

    # 4. Límite de workspace (radio)
    eef_r = math.sqrt(eef[0]**2 + eef[1]**2)
    if eef_r > MAX_WORKSPACE_R:
        advertencias.append(
            f"[ADVERTENCIA] EEF fuera del workspace: radio={eef_r:.3f}m "
            f"(máximo {MAX_WORKSPACE_R}m)"
        )
    if eef_r < MIN_WORKSPACE_R:
        advertencias.append(
            f"[ADVERTENCIA] Posicion singular: radio={eef_r:.3f}m "
            f"(mínimo {MIN_WORKSPACE_R}m)"
        )

    # 5. Auto-colisión entre links no adyacentes
    # Solo verificamos pares no adyacentes: (0,2), (0,3), (0,4), (1,3), (1,4), (2,4)
    pares_no_adyacentes = [(0,2), (0,3), (0,4), (1,3), (1,4), (2,4)]
    for i, j in pares_no_adyacentes:
        dist = np.linalg.norm(positions[i] - positions[j])
        if dist < MIN_DIST_LINKS:
            advertencias.append(
                f"[ADVERTENCIA] Posible auto-colision: Link {i} <-> Link {j} "
                f"dist={dist:.3f}m (mínimo {MIN_DIST_LINKS}m)"
            )

    # 6. Advertencias no críticas
    for i, pos in enumerate(positions[1:], 1):
        if pos[2] < MIN_Z_SUELO + 0.10:  # margen de 10 cm
            advertencias.append(
                f"[ADVERTENCIA] Link {i} cerca del suelo: z={pos[2]:.3f}m"
            )
            break  # solo una advertencia de este tipo

    seguro = not any(a.startswith("[FUERA DE RANGO]") or a.startswith("[COLISION]") for a in advertencias)
    return seguro, advertencias

# ─── COMUNICACIÓN UDP ──────────────────────────────────────
posicion_actual_deg = [0.0] * NUM_JOINTS
esp32_conectado     = False
ultimo_feedback     = 0.0

def enviar_comando(angles_deg):
    angles_rad = [math.radians(a) for a in angles_deg]
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    # Primero cambiar a modo 4 (comando fijo)
    modo_payload = json.dumps({"m": 4}).encode()
    sock.sendto(modo_payload, (ESP32_IP, ESP32_PORT))
    time.sleep(0.05)

    # Luego enviar los ángulos
    cmd_payload = json.dumps({"c": angles_rad}).encode()
    sock.sendto(cmd_payload, (ESP32_IP, ESP32_PORT))
    sock.close()

def enviar_modo(modo):
    payload = json.dumps({"m": modo}).encode()
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.sendto(payload, (ESP32_IP, ESP32_PORT))
    sock.close()

def recibir_feedback():
    global posicion_actual_deg, esp32_conectado, ultimo_feedback
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", LISTEN_PORT))
    sock.settimeout(2.0)
    while True:
        try:
            data, _ = sock.recvfrom(256)
            msg = json.loads(data.decode())
            if "j" in msg:
                posicion_actual_deg = [round(math.degrees(r), 2) for r in msg["j"]]
                esp32_conectado     = True
                ultimo_feedback     = time.time()
        except socket.timeout:
            if time.time() - ultimo_feedback > 3.0:
                esp32_conectado = False
        except:
            pass

# ─── MOVIMIENTO SUAVE ──────────────────────────────────────
def mover_suave(origen, destino, pasos=30, delay=0.05):
    """Interpolación lineal entre 2 configuraciones."""
    for step in range(1, pasos + 1):
        t = step / pasos
        interpolado = [origen[i] + (destino[i] - origen[i]) * t
                       for i in range(NUM_JOINTS)]
        # Verificar colisiones en cada paso
        seguro, warns = verificar_colisiones(interpolado)
        if not seguro:
            print(f"\n[DETENIDO] Detenido en paso {step}/{pasos} por colisión:")
            for w in warns:
                print(f"   {w}")
            return False
        enviar_comando(interpolado)
        time.sleep(delay)
    return True

# ─── VISUALIZACIÓN ─────────────────────────────────────────
def barra(val, mn, mx, width=18):
    pct    = (val - mn) / (mx - mn) if mx != mn else 0
    pct    = max(0.0, min(1.0, pct))
    filled = int(pct * width)
    return '#' * filled + '-' * (width - filled)

def mostrar_estado(comandado_deg):
    # FK usa posición REAL si está conectado, si no usa la comandada
    pos_fk = posicion_actual_deg if esp32_conectado else comandado_deg
    seguro, warns = verificar_colisiones(pos_fk)
    q_rad = [math.radians(a) for a in pos_fk]
    positions = get_positions(q_rad)
    eef = positions[-1]

    print("\n" + "=" * 70)
    estado_esp32 = "CONECTADO" if esp32_conectado else "DESCONECTADO"
    estado_col   = "SEGURO" if seguro else "ADVERTENCIA"
    print(f"  ESP32: {estado_esp32}   Colisión: {estado_col}")
    print("-" * 70)
    print(f"  {'Joint':<14} {'Cmd':>7}  {'Real':>7}  {'Error':>7}  {'Barra (real)'}")
    print("-" * 70)
    for i, name in enumerate(JOINT_NAMES):
        cmd  = comandado_deg[i]
        real = posicion_actual_deg[i] if esp32_conectado else cmd
        err  = real - cmd
        bar  = barra(real, JOINT_MIN_DEG[i], JOINT_MAX_DEG[i])
        margen = min(abs(real - JOINT_MIN_DEG[i]), abs(real - JOINT_MAX_DEG[i]))
        alerta = " [!]" if margen < 10 or abs(err) > 5 else ""
        print(f"  {name:<14} {cmd:>+6.1f}°  {real:>+6.1f}°  {err:>+6.1f}°  [{bar}]{alerta}")
    print("-" * 70)
    print(f"  EEF (posicion real): x={eef[0]:+.3f} m  y={eef[1]:+.3f} m  z={eef[2]:+.3f} m")
    if warns:
        print("-" * 70)
        for w in warns:
            print(f"  {w}")
    print("=" * 70)

# ─── POSICIONES PREDEFINIDAS ───────────────────────────────
POSICIONES = {
    "home":      [0,    0,    0,    0,    0  ],
    "reposo":    [0,   -45,   45,   0,    0  ],
    "arriba":    [0,   -60,   0,    0,    0  ],
    "derecha":   [90,   0,    0,    0,    0  ],
    "izq":       [-90,  0,    0,    0,    0  ],
    "extendido": [0,    0,    0,    90,   0  ],
    "abierto":   [0,    0,    0,    0,   -45 ],
    "cerrado":   [0,    0,    0,    0,    45 ],
}

# ─── CLI ───────────────────────────────────────────────────
def cli():
    comandado_deg = [0.0] * NUM_JOINTS

    print("=" * 65)
    print("  Controlador de Joints con Deteccion de Colisiones")
    print("=" * 65)
    print(f"  ESP32: {ESP32_IP}:{ESP32_PORT}")
    print()
    print("  Límites articulares:")
    for i in range(NUM_JOINTS):
        print(f"    {JOINT_NAMES[i]:<16} [{JOINT_MIN_DEG[i]:+4d}°, {JOINT_MAX_DEG[i]:+4d}°]  "
              f"{JOINT_DESCRIPTIONS[i]}")
    print()
    print("  COMANDOS DISPONIBLES:")
    print("  set J1 J2 J3 J4 J5   - posicion en grados")
    print("  j1 45                - mover un solo joint")
    print("  suave J1 J2 J3 J4 J5 - movimiento interpolado con verificacion")
    print("  home                 - mover todos a 0 grados")
    print("  ir <nombre>          - ir a posicion predefinida")
    print("  pos                  - listar posiciones predefinidas")
    print("  limites              - mostrar limites articulares")
    print("  estado               - mostrar estado actual del sistema")
    print("  modo <0/1/2/3>       - cambiar modo del ESP32")
    print("  quit                 - cerrar el controlador")
    print("=" * 65)

    while True:
        try:
            line = input("\ncmd> ").strip().lower()
        except (EOFError, KeyboardInterrupt):
            print("\n Cerrando...")
            break

        if not line:
            continue

        parts = line.split()
        cmd   = parts[0]

        # ── set ──
        if cmd == "set":
            try:
                vals = [float(v) for v in parts[1:]]
                if len(vals) != NUM_JOINTS:
                    print(f"[PARAMETRO INVALIDO] Se requieren {NUM_JOINTS} valores. Ej: set 0 45 -30 0 0")
                    continue
                seguro, warns = verificar_colisiones(vals)
                for w in warns:
                    print(f"  {w}")
                if not seguro:
                    resp = input("  ¿Continuar de todos modos? (s/N): ").strip().lower()
                    if resp != 's':
                        print("  [CANCELADO] Movimiento no ejecutado.")
                        continue
                comandado_deg = vals
                enviar_comando(comandado_deg)
                mostrar_estado(comandado_deg)
            except ValueError:
                print("  [ERROR] Valores no validos. Ingresar numeros decimales.")

        # ── j1..j5 ──
        elif cmd.startswith("j") and len(cmd) == 2 and cmd[1].isdigit():
            idx = int(cmd[1]) - 1
            if 0 <= idx < NUM_JOINTS:
                try:
                    val = float(parts[1])
                    nueva = list(comandado_deg)
                    nueva[idx] = val
                    seguro, warns = verificar_colisiones(nueva)
                    for w in warns:
                        print(f"  {w}")
                    if not seguro:
                        resp = input("  ¿Continuar de todos modos? (s/N): ").strip().lower()
                        if resp != 's':
                            print("  [CANCELADO] Movimiento no ejecutado.")
                            continue
                    comandado_deg = nueva
                    enviar_comando(comandado_deg)
                    mostrar_estado(comandado_deg)
                except (ValueError, IndexError):
                    print(f"  [ERROR] Uso: j{idx+1} <grados>")
            else:
                print(f"  [ERROR] Numero de joint invalido. Usar j1 a j{NUM_JOINTS}")

        # ── home ──
        elif cmd == "home":
            print("Ejecutando movimiento a posicion home...")
            ok = mover_suave(comandado_deg, [0.0]*NUM_JOINTS)
            if ok:
                comandado_deg = [0.0] * NUM_JOINTS
                mostrar_estado(comandado_deg)

        # ── suave ──
        elif cmd == "suave":
            try:
                vals = [float(v) for v in parts[1:]]
                if len(vals) != NUM_JOINTS:
                    print(f"[PARAMETRO INVALIDO] Se requieren {NUM_JOINTS} valores.")
                    continue
                seguro, warns = verificar_colisiones(vals)
                for w in warns:
                    print(f"  {w}")
                if not seguro:
                    resp = input("  ¿Continuar de todos modos? (s/N): ").strip().lower()
                    if resp != 's':
                        print("  [CANCELADO] Movimiento no ejecutado.")
                        continue
                print("Ejecutando movimiento interpolado...")
                ok = mover_suave(comandado_deg, vals)
                if ok:
                    comandado_deg = vals
                    mostrar_estado(comandado_deg)
            except ValueError:
                print("  [ERROR] Valores no validos. Ingresar numeros decimales.")

        # ── ir ──
        elif cmd == "ir":
            if len(parts) < 2:
                print("[ERROR] Uso: ir <nombre>. Ejecutar pos para ver opciones.")
            elif parts[1] in POSICIONES:
                destino = POSICIONES[parts[1]]
                seguro, warns = verificar_colisiones(destino)
                for w in warns:
                    print(f"  {w}")
                if not seguro:
                    resp = input("  ¿Continuar de todos modos? (s/N): ").strip().lower()
                    if resp != 's':
                        print("  [CANCELADO] Movimiento no ejecutado.")
                        continue
                print(f"Ejecutando movimiento a posicion '{parts[1]}'...")
                ok = mover_suave(comandado_deg, list(destino))
                if ok:
                    comandado_deg = list(destino)
                    mostrar_estado(comandado_deg)
            else:
                print(f"[!]  '{parts[1]}' no existe. Opciones: {list(POSICIONES.keys())}")

        # ── pos ──
        elif cmd == "pos":
            print("\n  Posiciones predefinidas:")
            for nombre, vals in POSICIONES.items():
                seguro, _ = verificar_colisiones(vals)
                icono = "[OK]" if seguro else "[!] "
                print(f"    {icono} {nombre:<12}: {vals}")

        # ── limites ──
        elif cmd == "limites":
            print("\n  Límites articulares:")
            for i in range(NUM_JOINTS):
                print(f"    {JOINT_NAMES[i]:<16} [{JOINT_MIN_DEG[i]:+4d}°, {JOINT_MAX_DEG[i]:+4d}°]")
            print(f"\n  Workspace:")
            print(f"    Radio minimo  : {MIN_WORKSPACE_R} m")
            print(f"    Radio maximo  : {MAX_WORKSPACE_R} m")
            print(f"    Altura minima : {MIN_Z_SUELO} m sobre el suelo")
            print(f"    Auto-colision : distancia minima entre links = {MIN_DIST_LINKS} m")

        # ── estado ──
        elif cmd == "estado":
            mostrar_estado(comandado_deg)

        # ── modo ──
        elif cmd == "modo":
            try:
                m = int(parts[1])
                if 0 <= m <= 3:
                    enviar_modo(m)
                    modos = {0:"seno", 1:"secuencial", 2:"potenciómetros", 3:"servo+pot"}
                    print(f"  [OK] Modo configurado: {m} ({modos[m]})")
                else:
                    print("  [ERROR] Modo invalido. Rango permitido: 0 a 3")
            except (ValueError, IndexError):
                print("  [ERROR] Uso: modo <0/1/2/3>")

        # ── quit ──
        elif cmd in ("quit", "exit", "q"):
            print("Cerrando controlador...")
            break

        # ── help ──
        elif cmd == "help":
            print("  set | j1-j5 | home | suave | ir | pos | limites | estado | modo | quit")

        else:
            print(f"[ERROR] Comando no reconocido: '{cmd}'. Escribe 'help'.")


def main():
    t = threading.Thread(target=recibir_feedback, daemon=True)
    t.start()
    print("Iniciando controlador...")
    time.sleep(0.5)
    cli()


if __name__ == '__main__':
    main()
