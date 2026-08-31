#!/usr/bin/env python3
# ============================================================
#  puente_final.py  (versión con ESP32 UDP real)
#
#  1. Recibe ángulos del ESP32 por UDP (puerto 9999)
#  2. Los reenvía a The Construct via WebSocket (ngrok)
#  3. Recibe comandos de The Construct y los envía al ESP32
#
#  Uso: python puente_final.py
# ============================================================

import asyncio
import websockets
import socket
import json
import math
import time
import threading

# ─── CONFIGURACIÓN ────────────────────────────────────────
UDP_LISTEN_PORT = 9999             # Puerto donde escucha del ESP32
ESP32_IP        = "10.255.13.169"  # IP del ESP32
ESP32_UDP_PORT  = 9999             # Puerto del ESP32 para enviar comandos
WS_PORT         = 9090             # Puerto WebSocket local (ngrok apunta aquí)

JOINT_NAMES = ['Joint_1', 'Joint_2', 'Joint_3', 'Joint_4', 'Joint_Griper']

# Simulación de seno (se usa si el ESP32 no está conectado)
SIMULATE = False  # ← cambia a True para simular sin ESP32
# ──────────────────────────────────────────────────────────

# Estado global
latest_positions = [0.0] * 5
connected_clients = set()
esp32_connected   = False
last_esp32_msg    = 0.0

# ─── Recibir datos del ESP32 por UDP ──────────────────────
def recibir_esp32():
    global latest_positions, esp32_connected, last_esp32_msg

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", UDP_LISTEN_PORT))
    sock.settimeout(1.0)
    print(f"📡 Escuchando ESP32 en UDP puerto {UDP_LISTEN_PORT}...")

    while True:
        try:
            data, addr = sock.recvfrom(256)
            msg = json.loads(data.decode())
            if "j" in msg:
                latest_positions = msg["j"]
                esp32_connected  = True
                last_esp32_msg   = time.time()
        except socket.timeout:
            if esp32_connected and time.time() - last_esp32_msg > 3.0:
                esp32_connected = False
                print("⚠️  ESP32 desconectado")
        except Exception as e:
            pass

# ─── Simulación de seno (si no hay ESP32) ─────────────────
def simular_seno():
    global latest_positions
    amplitudes = [0.8, 0.6, 0.5, 0.4, 0.3]
    freqs      = [0.2, 0.15, 0.25, 0.1, 0.3]
    phases     = [0.0, 0.5, 1.0, 1.5, 2.0]
    t = 0
    while True:
        for i in range(5):
            latest_positions[i] = amplitudes[i] * math.sin(
                2 * math.pi * freqs[i] * t + phases[i])
        t += 0.05
        time.sleep(0.05)

# ─── Enviar comando al ESP32 ───────────────────────────────
def enviar_comando_esp32(angles):
    try:
        payload = json.dumps({"c": angles}).encode()
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.sendto(payload, (ESP32_IP, ESP32_UDP_PORT))
        sock.close()
    except Exception as e:
        print(f"Error enviando comando al ESP32: {e}")

# ─── Servidor WebSocket (The Construct se conecta aquí) ───
async def handler(websocket):
    global connected_clients
    connected_clients.add(websocket)
    print(f"✅ The Construct conectado!")
    try:
        async for message in websocket:
            try:
                data = json.loads(message)
                op   = data.get("op", "")

                if op == "subscribe":
                    print(f"📡 Suscripción: {data.get('topic')}")

                elif op == "publish":
                    topic = data.get("topic", "")
                    if topic == "/joint_commands":
                        angles = data.get("msg", {}).get("data", [])
                        if angles:
                            print(f"📥 Comando → ESP32: {[round(a,3) for a in angles]}")
                            enviar_comando_esp32(angles)

                elif op == "advertise":
                    print(f"📢 Advertise: {data.get('topic')}")

            except Exception as e:
                pass
    except Exception as e:
        print(f"The Construct desconectado: {e}")
    finally:
        connected_clients.discard(websocket)
        print("⚠️  The Construct desconectado")

# ─── Publicar joint_states a The Construct ────────────────
async def publicar():
    global connected_clients
    seq = 0
    while True:
        if connected_clients:
            msg = json.dumps({
                "op":    "publish",
                "topic": "/joint_states",
                "msg": {
                    "header": {
                        "seq":   seq,
                        "stamp": {"secs": int(time.time()), "nsecs": 0},
                        "frame_id": ""
                    },
                    "name":     JOINT_NAMES,
                    "position": list(latest_positions),
                    "velocity": [0.0] * 5,
                    "effort":   [0.0] * 5
                }
            })
            dead = set()
            for ws in list(connected_clients):
                try:
                    await ws.send(msg)
                except:
                    dead.add(ws)
            connected_clients -= dead
            seq += 1
        await asyncio.sleep(0.05)  # 20 Hz

# ─── Log de estado ─────────────────────────────────────────
def log_status():
    while True:
        time.sleep(3)
        estado_esp32  = "🟢 CONECTADO" if esp32_connected else "🔴 DESCONECTADO"
        estado_ws     = f"🟢 {len(connected_clients)} cliente(s)" if connected_clients else "🔴 Sin clientes"
        pos_deg = [round(p * 57.3, 1) for p in latest_positions]
        print(f"\n  ESP32: {estado_esp32}  |  WebSocket: {estado_ws}")
        print(f"  Joints (°): {pos_deg}")

# ─── Main ──────────────────────────────────────────────────
async def main():
    print("=" * 55)
    print("  Puente ESP32 ↔ The Construct")
    print("=" * 55)
    print(f"  UDP entrada (ESP32): puerto {UDP_LISTEN_PORT}")
    print(f"  WebSocket (ngrok):   puerto {WS_PORT}")
    print(f"  Modo simulación:     {'SÍ' if SIMULATE else 'NO — esperando ESP32'}")
    print("=" * 55)

    # Hilo para recibir del ESP32 o simular
    if SIMULATE:
        t1 = threading.Thread(target=simular_seno, daemon=True)
        print("🔄 Modo simulación activo")
    else:
        t1 = threading.Thread(target=recibir_esp32, daemon=True)
    t1.start()

    # Hilo de log
    t2 = threading.Thread(target=log_status, daemon=True)
    t2.start()

    # Servidor WebSocket
    async with websockets.serve(handler, "0.0.0.0", WS_PORT):
        print(f"✅ Servidor WebSocket en puerto {WS_PORT}")
        print(f"   ngrok apunta aquí → The Construct se conecta")
        print(f"\n   Presiona Ctrl+C para detener\n")
        await publicar()

asyncio.run(main())
