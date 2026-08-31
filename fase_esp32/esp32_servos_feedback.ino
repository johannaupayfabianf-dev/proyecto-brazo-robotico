// ============================================================
//  esp32_servos_feedback.ino
//
//  Para servos SG90/MG90 con modificación de feedback:
//  Cable soldado al wiper del potenciómetro interno.
//
//  TIENE_FEEDBACK: activa/desactiva feedback por joint
//  -> false = sin 5V o sin sensor -> reporta lo comandado
//  -> true  = con 5V y sensor calibrado -> reporta posición real
//
//  CABLEADO:
//   Joint | Servo PWM | Feedback (wiper pot interno)
//   ──────|───────────|─────────────────────────────
//     1   |  GPIO 13  |  GPIO 34
//     2   |  GPIO 12  |  GPIO 35
//     3   |  GPIO 14  |  GPIO 32
//     4   |  GPIO 27  |  GPIO 33
//     5   |  GPIO 26  |  GPIO 36
//
//  PUERTOS UDP:
//   9997 -> RECIBE comandos del controlador_joints.py
//   9998 -> ENVÍA feedback al controlador_joints.py
//   9999 -> ENVÍA posición real al puente_final.py
// ============================================================

#include <WiFi.h>
#include <WiFiUdp.h>
#include <ESP32Servo.h>
#include <math.h>

#ifndef LED_BUILTIN
  #define LED_BUILTIN 2
#endif

// ─── CONFIGURACIÓN RED ────────────────────────────────────
#define WIFI_SSID   "REDMI Note 15 Pro+ 5G"
#define WIFI_PASS   "alexander"
#define PC_IP       "10.255.13.45"
#define RECV_PORT   9997
#define CTRL_PORT   9998
#define SEND_PORT   9999
#define PUB_HZ      20
// ──────────────────────────────────────────────────────────

#define NUM_JOINTS  5
#define ADC_SAMPLES 12

// ─── PINES ────────────────────────────────────────────────
const int SERVO_PINS[NUM_JOINTS]    = {13, 12, 14, 27, 26};
const int FEEDBACK_PINS[NUM_JOINTS] = {34, 35, 32, 33, 36};

const char* JOINT_NAMES[NUM_JOINTS] = {
  "Joint_1", "Joint_2", "Joint_3", "Joint_4", "Joint_Griper"
};

// ─── ACTIVAR/DESACTIVAR FEEDBACK POR JOINT ────────────────
// false = sin 5V o sin sensor -> reporta ángulo comandado
// true  = con 5V y calibrado  -> reporta posición real del pot
//
// Cambiar a true unicamente cuando:
//   1. Los servos tienen 5V estable
//   2. Has calibrado ese joint con 'm' y 'x'
const bool TIENE_FEEDBACK[NUM_JOINTS] = {
  false,   // Joint_1    -> cambiar a true cuando calibres
  false,   // Joint_2    -> cambiar a true cuando calibres
  false,   // Joint_3    -> cambiar a true cuando calibres
  false,   // Joint_4    -> cambiar a true cuando calibres
  false    // Joint_Griper -> cambiar a true cuando calibres
};
// ──────────────────────────────────────────────────────────

// ─── POT INVERTIDO ────────────────────────────────────────
// true = el pot está cableado al revés
// (ADC máximo en posición mínima y viceversa)
const bool FEEDBACK_INVERTIDO[NUM_JOINTS] = {
  false,  // Joint_1
  true,   // Joint_2 ← pot invertido
  false,  // Joint_3
  false,  // Joint_4
  false   // Joint_Griper
};
// ──────────────────────────────────────────────────────────

// ─── OFFSET DE POSICIÓN CERO ─────────────────────────────
// Suma este offset al ángulo comandado antes de mover el servo.
// Permite que 0° en el controlador = posición inicial real del robot.
// Ejemplo: JOINT_OFFSET_DEG[1] = -20 -> cuando el controlador envía
// j2=0°, el servo se mueve a -20° físico (posición inicial del robot).
const float JOINT_OFFSET_DEG[NUM_JOINTS] = {
  0,    // Joint_1
  -20,  // Joint_2 ← posición inicial = −20° físico
  0,    // Joint_3
  0,    // Joint_4
  0     // Joint_Griper
};
// ──────────────────────────────────────────────────────────

// ─── LÍMITES MECÁNICOS (grados) del URDF ──────────────────
float JOINT_MIN_DEG[NUM_JOINTS] = {-180, -90, -120, -90, -45};  // se actualiza tras calibración
float JOINT_MAX_DEG[NUM_JOINTS] = { 180,  65,  120,  90,  45};  // se actualiza tras calibración

// ─── CALIBRACIÓN DEL POT INTERNO ─────────────────────────
// Valores por defecto para SG90/MG90 con 5V
// Calibrar individualmente con 'm' (mínimo) y 'x' (máximo)
int FEEDBACK_MIN[NUM_JOINTS] = {0,    0,    0,    0,    0   };  // pot interno llega a 0V en mínimo
int FEEDBACK_MAX[NUM_JOINTS] = {4095, 4095, 4095, 4095, 4095};  // pot interno llega a VCC en máximo

// ─── PWM DEL SERVO SG90/MG90 ─────────────────────────────
int SERVO_MIN_US[NUM_JOINTS] = {500,  500,  500,  500,  500 };
int SERVO_MAX_US[NUM_JOINTS] = {2400, 2400, 2400, 2400, 2400};
// ──────────────────────────────────────────────────────────

WiFiUDP udpTx;
WiFiUDP udpRx;
Servo   servos[NUM_JOINTS];

float target_deg[NUM_JOINTS]  = {0};
float current_deg[NUM_JOINTS] = {0};
float error_deg[NUM_JOINTS]   = {0};

unsigned long last_send  = 0;
unsigned long ultimo_cmd = 0;   // momento del último comando recibido
bool servos_activos      = true; // false = servos en detach (sin vibración)

// ─── Utilidades ───────────────────────────────────────────
inline float deg2rad(float d) { return d * M_PI / 180.0f; }
inline float rad2deg(float r) { return r * 180.0f / M_PI; }
float clampf(float v, float mn, float mx) {
  return v < mn ? mn : (v > mx ? mx : v);
}

// ─── Leer ADC con promedio ────────────────────────────────
int leerADC(int pin) {
  long suma = 0;
  for (int i = 0; i < ADC_SAMPLES; i++) {
    suma += analogRead(pin);
    delayMicroseconds(150);
  }
  return (int)(suma / ADC_SAMPLES);
}

// ─── Convertir ADC -> grados ───────────────────────────────
float adcADeg(int joint, int adc) {
  // Invertir ADC si el pot está cableado al revés
  if (FEEDBACK_INVERTIDO[joint])
    adc = 4095 - adc;

  adc = constrain(adc, FEEDBACK_MIN[joint], FEEDBACK_MAX[joint]);
  float rango_adc = (float)(FEEDBACK_MAX[joint] - FEEDBACK_MIN[joint]);
  float rango_deg = JOINT_MAX_DEG[joint] - JOINT_MIN_DEG[joint];
  float deg_real = (float)(adc - FEEDBACK_MIN[joint]) / rango_adc * rango_deg
                   + JOINT_MIN_DEG[joint];
  // Restar el offset para reportar en el mismo sistema que el controlador
  // (0° en controlador = posición inicial del robot)
  return deg_real - JOINT_OFFSET_DEG[joint];
}

// ─── Leer feedback de todos los joints ────────────────────
void leerFeedback() {
  for (int i = 0; i < NUM_JOINTS; i++) {

    // Sin feedback activo -> reportar exactamente lo comandado
    if (!TIENE_FEEDBACK[i]) {
      current_deg[i] = target_deg[i];
      error_deg[i]   = 0.0f;
      continue;
    }

    // Con feedback -> leer ADC real
    int adc = leerADC(FEEDBACK_PINS[i]);

    // Guardar último ADC válido (evita zona muerta en extremos)
    // ADC < 10 = pin flotante o sin alimentación -> usar último valor válido
    if (adc < 10) {
      // No actualizar — mantener último valor válido
      error_deg[i] = target_deg[i] - current_deg[i];
    } else {
      current_deg[i] = adcADeg(i, adc);
      error_deg[i]   = target_deg[i] - current_deg[i];
    }
  }
}

// ─── Mover servo ──────────────────────────────────────────
void moverServo(int joint, float deg) {
  // Aplicar offset: convierte grados del controlador -> grados físicos reales
  float deg_real = deg + JOINT_OFFSET_DEG[joint];
  deg_real = clampf(deg_real, JOINT_MIN_DEG[joint], JOINT_MAX_DEG[joint]);
  float pct = (deg_real - JOINT_MIN_DEG[joint]) /
              (JOINT_MAX_DEG[joint] - JOINT_MIN_DEG[joint]);
  int us = (int)(SERVO_MIN_US[joint] +
                 pct * (SERVO_MAX_US[joint] - SERVO_MIN_US[joint]));
  servos[joint].writeMicroseconds(us);
}

// ─── Enviar posición a la PC ──────────────────────────────
void enviarUDP() {
  char buf[128];
  snprintf(buf, sizeof(buf),
    "{\"j\":[%.4f,%.4f,%.4f,%.4f,%.4f]}",
    deg2rad(current_deg[0]), deg2rad(current_deg[1]),
    deg2rad(current_deg[2]), deg2rad(current_deg[3]),
    deg2rad(current_deg[4]));

  udpTx.beginPacket(PC_IP, SEND_PORT);
  udpTx.write((uint8_t*)buf, strlen(buf));
  udpTx.endPacket();

  udpTx.beginPacket(PC_IP, CTRL_PORT);
  udpTx.write((uint8_t*)buf, strlen(buf));
  udpTx.endPacket();
}

// ─── Recibir comandos ─────────────────────────────────────
void recibirComandos() {
  int len = udpRx.parsePacket();
  if (len <= 0) return;

  char buf[128] = {0};
  udpRx.read(buf, sizeof(buf) - 1);

  if (strstr(buf, "\"c\":[") || strstr(buf, "\"c\": [")) {
    char* ptr = strstr(buf, "[") + 1;

    float anteriores[NUM_JOINTS];
    for (int i = 0; i < NUM_JOINTS; i++)
      anteriores[i] = target_deg[i];

    for (int i = 0; i < NUM_JOINTS; i++) {
      float val     = atof(ptr);
      target_deg[i] = clampf(rad2deg(val),
                              JOINT_MIN_DEG[i], JOINT_MAX_DEG[i]);
      ptr = strstr(ptr, ",");
      if (ptr) ptr++;
    }

    for (int i = 0; i < NUM_JOINTS; i++)
      moverServo(i, target_deg[i]);

    delay(200);
    leerFeedback();

    // ── Log Monitor Serie ──
    Serial.println("\n╔══════════════════════════════════════════════════╗");
    Serial.println("║            NUEVO COMANDO RECIBIDO                ║");
    Serial.println("╠══════════════════════════════════════════════════╣");
    Serial.printf("  %-14s %8s %8s %8s %8s\n",
      "Joint", "Anterior", "Objetivo", "Real", "Error");
    Serial.println("  ──────────────────────────────────────────────");

    for (int i = 0; i < NUM_JOINTS; i++) {
      bool cambio      = abs(target_deg[i] - anteriores[i]) > 0.5f;
      bool errorGrande = abs(error_deg[i]) > 5.0f;
      const char* icono = !cambio ? "" : (errorGrande ? " [!]" : " [ok]");
      const char* fuente = TIENE_FEEDBACK[i] ? "(pot)" : "(cmd)";

      Serial.printf("  %-14s %+7.1f° %+7.1f° %+7.1f° %+7.1f° %s%s\n",
        JOINT_NAMES[i],
        anteriores[i], target_deg[i],
        current_deg[i], error_deg[i],
        icono, fuente);
    }
    Serial.println("╚══════════════════════════════════════════════════╝");

    ultimo_cmd = millis();
    // Al recibir un comando -> activar modo FIJO automáticamente
    if (!servos_activos) {
      for (int i = 0; i < NUM_JOINTS; i++)
        servos[i].attach(SERVO_PINS[i], SERVO_MIN_US[i], SERVO_MAX_US[i]);
      servos_activos = true;
      Serial.println("[FIJO] Modo FIJO activado por comando");
    }
    digitalWrite(LED_BUILTIN, LOW);  delay(30);
    digitalWrite(LED_BUILTIN, HIGH);
  }
}

// ─── Modo calibración ─────────────────────────────────────
void mostrarCalibracion() {
  Serial.println("\n╔══════════════════════════════════════════════════╗");
  Serial.println("║    CALIBRACION — Potenciometro Interno SG90      ║");
  Serial.println("╠══════════════════════════════════════════════════╣");
  Serial.printf("  %-14s %6s %8s %8s %8s %6s\n",
    "Joint", "ADC", "MIN cal", "MAX cal", "Grados", "FB");
  Serial.println("  ──────────────────────────────────────────────");

  for (int i = 0; i < NUM_JOINTS; i++) {
    int   adc    = leerADC(FEEDBACK_PINS[i]);
    float deg    = adcADeg(i, adc);
    const char* fb = TIENE_FEEDBACK[i] ? "ON " : "OFF";
    const char* estado = (adc < 100)    ? " [SIN_5V/MIN]" :
                         (adc > 4000)  ? " [MAX]" :
                         (adc < FEEDBACK_MIN[i] + 50) ? " [MIN]" :
                         (adc > FEEDBACK_MAX[i] - 50) ? " [MAX]" : "";
    Serial.printf("  %-14s %6d %8d %8d %+7.1f° %s%s\n",
      JOINT_NAMES[i], adc,
      FEEDBACK_MIN[i], FEEDBACK_MAX[i], deg, fb, estado);
  }
  Serial.println("╠══════════════════════════════════════════════════╣");
  Serial.println("  NOTA: Verificar 5V en servos antes de calibrar.");
  Serial.println("  'm' = guardar posición actual como MÍNIMO");
  Serial.println("  'x' = guardar posición actual como MÁXIMO");
  Serial.println("  'c' = actualizar lectura");
  Serial.println("╚══════════════════════════════════════════════════╝");
}


// ─── Calibración adaptativa ──────────────────────────────
// Mueve cada servo lentamente detectando los límites mecánicos reales.
// Cuando el ADC deja de cambiar = el servo se trabó = límite real.
// Requiere 5V en los servos
void calibracionAutomatica() {
  Serial.println("\n╔══════════════════════════════════════════════════╗");
  Serial.println("║    CALIBRACION ADAPTATIVA                        ║");
  Serial.println("║    Detecta limites mecanicos reales del robot    ║");
  Serial.println("║    Mueve lentamente y detecta el limite          ║");
  Serial.println("╠══════════════════════════════════════════════════╣");
  Serial.println("  Iniciando en 3 segundos — verifica 5V en servos...");
  delay(3000);

  // Re-attach si estaban en detach
  for (int i = 0; i < NUM_JOINTS; i++)
    servos[i].attach(SERVO_PINS[i], SERVO_MIN_US[i], SERVO_MAX_US[i]);
  servos_activos = true;

  // Primero ir a posición 0 (centro) suavemente
  Serial.println("  Moviendo todos los joints a posicion 0 grados...");
  for (int i = 0; i < NUM_JOINTS; i++) {
    float pct = (0.0f - JOINT_MIN_DEG[i]) / (JOINT_MAX_DEG[i] - JOINT_MIN_DEG[i]);
    int us_cero = (int)(SERVO_MIN_US[i] + pct * (SERVO_MAX_US[i] - SERVO_MIN_US[i]));
    servos[i].writeMicroseconds(us_cero);
  }
  delay(2000);
  Serial.println("  Todos los joints en posicion 0 grados.");

  for (int joint = 0; joint < NUM_JOINTS; joint++) {
    if (!TIENE_FEEDBACK[joint]) {
      Serial.printf("  %-14s  FEEDBACK desactivado — saltando\n", JOINT_NAMES[joint]);
      continue;
    }

    Serial.printf("\n  ── Calibrando %-14s ──\n", JOINT_NAMES[joint]);

    int us_min_hw = SERVO_MIN_US[joint];
    int us_max_hw = SERVO_MAX_US[joint];

    // Calcular us actual (en 0°)
    float pct_cero = (0.0f - JOINT_MIN_DEG[joint]) /
                     (JOINT_MAX_DEG[joint] - JOINT_MIN_DEG[joint]);
    int us_actual = (int)(us_min_hw + pct_cero * (us_max_hw - us_min_hw));

    // ── Buscar MÍNIMO mecánico ──────────────────────────
    Serial.println("    Buscando limite mecanico minimo...");
    int adc_prev   = leerADC(FEEDBACK_PINS[joint]);
    int adc_estable = 0;
    int us_limite_min = us_actual;

    for (int us = us_actual; us >= us_min_hw; us -= 15) {
      servos[joint].writeMicroseconds(us);
      delay(30);
      int adc_now = leerADC(FEEDBACK_PINS[joint]);
      int delta   = abs(adc_now - adc_prev);

      Serial.printf("    us=%4d  ADC=%4d  Δ=%3d\n", us, adc_now, delta);

      // Detectar límite: ADC estable O entró en zona muerta (ADC < 50)
      if (delta < 8 || adc_now < 50) {
        adc_estable++;
        if (adc_estable >= 3) {
          us_limite_min = us + 45;
          // Guardar último ADC válido antes de zona muerta
          // Si el pot está invertido, el mínimo mecánico = ADC alto
          int adc_guardar = (adc_now < 50) ? 50 : adc_now;
          if (FEEDBACK_INVERTIDO[joint]) {
            FEEDBACK_MAX[joint] = 4095 - adc_guardar;  // invertir
          } else {
            FEEDBACK_MIN[joint] = adc_guardar;
          }
          Serial.printf("    Limite MIN detectado: us=%d  ADC=%d\n",
            us_limite_min, adc_guardar);
          break;
        }
      } else {
        adc_estable = 0;
      }
      adc_prev = adc_now;
    }

    // Volver a 0° antes de buscar el máximo
    servos[joint].writeMicroseconds(us_actual);
    delay(800);

    // ── Buscar MÁXIMO mecánico ──────────────────────────
    Serial.println("    Buscando limite mecanico maximo...");
    adc_prev    = leerADC(FEEDBACK_PINS[joint]);
    adc_estable = 0;
    int us_limite_max = us_actual;

    for (int us = us_actual; us <= us_max_hw; us += 15) {
      servos[joint].writeMicroseconds(us);
      delay(30);
      int adc_now = leerADC(FEEDBACK_PINS[joint]);
      int delta   = abs(adc_now - adc_prev);

      Serial.printf("    us=%4d  ADC=%4d  Δ=%3d\n", us, adc_now, delta);

      // Detectar límite: ADC estable O entró en zona muerta (ADC > 4050)
      if (delta < 8 || adc_now > 4050) {
        adc_estable++;
        if (adc_estable >= 3) {
          us_limite_max = us - 45;
          // Guardar último ADC válido antes de zona muerta
          int adc_guardar_max = (adc_now > 4050) ? 4050 : adc_now;
          if (FEEDBACK_INVERTIDO[joint]) {
            FEEDBACK_MIN[joint] = 4095 - adc_guardar_max;  // invertir
          } else {
            FEEDBACK_MAX[joint] = adc_guardar_max;
          }
          Serial.printf("    Limite MAX detectado: us=%d  ADC=%d\n",
            us_limite_max, adc_guardar_max);
          break;
        }
      } else {
        adc_estable = 0;
      }
      adc_prev = adc_now;
    }

    // Actualizar límites PWM reales del servo
    SERVO_MIN_US[joint] = us_limite_min;
    SERVO_MAX_US[joint] = us_limite_max;

    // Volver a 0°
    Serial.println("    Retornando a posicion 0 grados...");
    servos[joint].writeMicroseconds(us_actual);
    target_deg[joint] = 0.0f;
    delay(500);
  }

  // ── Calcular ángulos reales a partir de los límites PWM ──
  // Fórmula: deg = (us - US_MIN_HW) / (US_MAX_HW - US_MIN_HW)
  //               * (JOINT_MAX - JOINT_MIN) + JOINT_MIN
  // Donde US_MIN_HW y US_MAX_HW son los valores ORIGINALES del hardware
  // antes de ser actualizados por la calibración

  // Guardamos los rangos PWM del hardware (500-2400 originales)
  const int US_HW_MIN = 500;
  const int US_HW_MAX = 2400;
  const int US_HW_RANGO = US_HW_MAX - US_HW_MIN;

  float angulo_min_real[NUM_JOINTS];
  float angulo_max_real[NUM_JOINTS];

  // Guardar límites originales del URDF para el cálculo
  const float URDF_MIN[NUM_JOINTS] = {-180, -90, -120, -90, -45};
  const float URDF_MAX[NUM_JOINTS] = { 180,  65,  120,  90,  45};

  for (int i = 0; i < NUM_JOINTS; i++) {
    if (!TIENE_FEEDBACK[i]) {
      angulo_min_real[i] = URDF_MIN[i];
      angulo_max_real[i] = URDF_MAX[i];
      continue;
    }

    // Convertir us límite -> grado usando rangos ORIGINALES del hardware
    float pct_min = (float)(SERVO_MIN_US[i] - US_HW_MIN) / US_HW_RANGO;
    float pct_max = (float)(SERVO_MAX_US[i] - US_HW_MIN) / US_HW_RANGO;
    float ang_min = pct_min * (URDF_MAX[i] - URDF_MIN[i]) + URDF_MIN[i];
    float ang_max = pct_max * (URDF_MAX[i] - URDF_MIN[i]) + URDF_MIN[i];

    // Solo actualizar si el rango detectado es razonable (> 10°)
    if (abs(ang_max - ang_min) > 10.0f) {
      angulo_min_real[i] = ang_min;
      angulo_max_real[i] = ang_max;
      JOINT_MIN_DEG[i]   = ang_min;
      JOINT_MAX_DEG[i]   = ang_max;
    } else {
      // Calibración falló para este joint -> mantener valores URDF
      angulo_min_real[i] = URDF_MIN[i];
      angulo_max_real[i] = URDF_MAX[i];
      JOINT_MIN_DEG[i]   = URDF_MIN[i];
      JOINT_MAX_DEG[i]   = URDF_MAX[i];
      Serial.printf("  ADVERTENCIA: %s calibracion invalida, usando limites del URDF.\n",
        JOINT_NAMES[i]);
    }
  }

  // ── Mostrar resultados ──
  Serial.println("\n╠══════════════════════════════════════════════════╣");
  Serial.println("  Calibracion adaptativa completada.");
  Serial.println("\n  Ángulos reales detectados:");
  Serial.printf("  %-14s %8s %8s %8s\n", "Joint", "MIN°", "MAX°", "Rango°");
  Serial.println("  ──────────────────────────────────────────────");
  for (int i = 0; i < NUM_JOINTS; i++) {
    float rango = angulo_max_real[i] - angulo_min_real[i];
    Serial.printf("  %-14s %+7.1f° %+7.1f° %7.1f°\n",
      JOINT_NAMES[i], angulo_min_real[i], angulo_max_real[i], rango);
  }

  Serial.println("\n  Copia estos valores al código:");
  Serial.print("  float JOINT_MIN_DEG[] = {");
  for (int i = 0; i < NUM_JOINTS; i++) {
    Serial.print(angulo_min_real[i], 1);
    if (i < NUM_JOINTS-1) Serial.print(", ");
  }
  Serial.println("};");
  Serial.print("  float JOINT_MAX_DEG[] = {");
  for (int i = 0; i < NUM_JOINTS; i++) {
    Serial.print(angulo_max_real[i], 1);
    if (i < NUM_JOINTS-1) Serial.print(", ");
  }
  Serial.println("};");

  Serial.println("\n  Valores ADC calibrados:");
  Serial.print("  int FEEDBACK_MIN[] = {");
  for (int i = 0; i < NUM_JOINTS; i++) {
    Serial.print(FEEDBACK_MIN[i]);
    if (i < NUM_JOINTS-1) Serial.print(", ");
  }
  Serial.println("};");
  Serial.print("  int FEEDBACK_MAX[] = {");
  for (int i = 0; i < NUM_JOINTS; i++) {
    Serial.print(FEEDBACK_MAX[i]);
    if (i < NUM_JOINTS-1) Serial.print(", ");
  }
  Serial.println("};");

  // Verificar
  Serial.println("\n  Verificación:");
  Serial.printf("  %-14s %8s %8s %8s\n", "Joint", "ADC MIN", "ADC MAX", "Estado");
  for (int i = 0; i < NUM_JOINTS; i++) {
    int rango_adc = FEEDBACK_MAX[i] - FEEDBACK_MIN[i];
    const char* estado = rango_adc < 300  ? " [ADVERTENCIA: rango pequeno]" :
                         rango_adc > 3500 ? " [ADVERTENCIA: rango grande]" : " [OK]";
    Serial.printf("  %-14s %8d %8d%s\n",
      JOINT_NAMES[i], FEEDBACK_MIN[i], FEEDBACK_MAX[i], estado);
  }
  Serial.println("╚══════════════════════════════════════════════════╝");
}

// ─── Setup ────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
  delay(1000);
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);

  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  Serial.println("╔══════════════════════════════════════════════════╗");
  Serial.println("║  ESP32 — SG90/MG90 + Retroalimentacion ADC       ║");
  Serial.println("╠══════════════════════════════════════════════════╣");

  // Estado del feedback
  Serial.println("  Estado feedback y offsets:");
  for (int i = 0; i < NUM_JOINTS; i++) {
    Serial.printf("  %-14s  FB:%s  Offset:%+.0f°\n",
      JOINT_NAMES[i],
      TIENE_FEEDBACK[i] ? "ON " : "OFF",
      JOINT_OFFSET_DEG[i]);
  }

  // Inicializar servos en 0°
  Serial.println("╠══════════════════════════════════════════════════╣");
  for (int i = 0; i < NUM_JOINTS; i++) {
    servos[i].attach(SERVO_PINS[i], SERVO_MIN_US[i], SERVO_MAX_US[i]);
    moverServo(i, 0.0f);
    target_deg[i] = 0.0f;
  }
  delay(800);
  leerFeedback();

  // WiFi
  Serial.println("  Conectando WiFi...");
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  int intentos = 0;
  while (WiFi.status() != WL_CONNECTED && intentos < 30) {
    delay(500); Serial.print("."); intentos++;
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\n  WiFi conectado correctamente.");
    Serial.print("  IP: "); Serial.println(WiFi.localIP());
  } else {
    Serial.println("\n  ERROR: No fue posible conectar al WiFi.");
    while (true) { digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN)); delay(200); }
  }

  udpTx.begin(SEND_PORT);
  udpRx.begin(RECV_PORT);
  digitalWrite(LED_BUILTIN, HIGH);

  Serial.println("╠══════════════════════════════════════════════════╣");
  Serial.println("  Sistema listo. Comandos disponibles:");
  Serial.println("  'f' = modo FIJO (servo sostiene posición)");
  Serial.println("  'l' = modo LIBRE (mover con la mano)");
  Serial.println("  'h' = home (0°)");
  Serial.println("  'a' = calibración AUTOMÁTICA");
  Serial.println("  'c' = calibración manual (ver ADC)");
  Serial.println("  'm' = guardar MIN calibración");
  Serial.println("  'x' = guardar MAX calibración");
  Serial.println("╚══════════════════════════════════════════════════╝\n");
}

// ─── Loop ─────────────────────────────────────────────────
void loop() {
  if (Serial.available()) {
    char ch = Serial.read();
    if (ch == 'a') calibracionAutomatica();
    if (ch == 'c') mostrarCalibracion();

    // ── Modo FIJO: servo mantiene posición ──
    if (ch == 'f') {
      if (!servos_activos) {
        for (int i = 0; i < NUM_JOINTS; i++)
          servos[i].attach(SERVO_PINS[i], SERVO_MIN_US[i], SERVO_MAX_US[i]);
        servos_activos = true;
      }
      // Re-enviar posición actual para mantenerla
      for (int i = 0; i < NUM_JOINTS; i++)
        moverServo(i, target_deg[i]);
      Serial.println("  [FIJO] Servos activos — posicion sostenida.");
      Serial.println("  Envie l para modo libre.");
    }

    // ── Modo LIBRE: servo sin torque, se puede mover con la mano ──
    if (ch == 'l') {
      for (int i = 0; i < NUM_JOINTS; i++)
        servos[i].detach();
      servos_activos = false;
      Serial.println("  [LIBRE] Servos sin torque — movimiento manual habilitado.");
      Serial.println("  El ADC continua leyendo la posicion real.");
      Serial.println("  Envie f para volver a modo fijo.");
    }

    if (ch == 'h') {
      Serial.println("  [HOME] Moviendo todos los joints a 0 grados...");
      for (int i = 0; i < NUM_JOINTS; i++) {
        target_deg[i] = 0.0f;
        moverServo(i, 0.0f);
      }
    }
    if (ch == 'm') {
      Serial.println("\n Guardando MÍNIMO:");
      for (int i = 0; i < NUM_JOINTS; i++) {
        FEEDBACK_MIN[i] = leerADC(FEEDBACK_PINS[i]);
        Serial.printf("  %-14s  MIN = %d\n", JOINT_NAMES[i], FEEDBACK_MIN[i]);
      }
      Serial.println("  Mueva todos los joints al maximo mecanico y envie x.");
    }
    if (ch == 'x') {
      Serial.println("\n Guardando MÁXIMO:");
      for (int i = 0; i < NUM_JOINTS; i++) {
        FEEDBACK_MAX[i] = leerADC(FEEDBACK_PINS[i]);
        Serial.printf("  %-14s  MAX = %d\n", JOINT_NAMES[i], FEEDBACK_MAX[i]);
      }
      Serial.println("\n  [OK] Copia estos valores al código:");
      Serial.print("  int FEEDBACK_MIN[] = {");
      for (int i = 0; i < NUM_JOINTS; i++) {
        Serial.print(FEEDBACK_MIN[i]);
        if (i < NUM_JOINTS-1) Serial.print(", ");
      }
      Serial.println("};");
      Serial.print("  int FEEDBACK_MAX[] = {");
      for (int i = 0; i < NUM_JOINTS; i++) {
        Serial.print(FEEDBACK_MAX[i]);
        if (i < NUM_JOINTS-1) Serial.print(", ");
      }
      Serial.println("};");
    }
  }

  // ── Sin detach automático — el modo se controla manualmente ──
  // 'f' = FIJO (hold position)
  // 'l' = LIBRE (detach, mover con la mano)

  recibirComandos();

  if (millis() - last_send >= (1000 / PUB_HZ)) {
    leerFeedback();
    enviarUDP();
    last_send = millis();

    static unsigned long last_log = 0;
    if (millis() - last_log > 5000) {
      Serial.println("\n Estado:");
      Serial.printf("  %-14s %8s %8s %8s %6s\n",
        "Joint", "Objetivo", "Real", "Error", "Fuente");
      Serial.println("  ──────────────────────────────────────────");
      for (int i = 0; i < NUM_JOINTS; i++) {
        char alerta = abs(error_deg[i]) > 5.0f ? '!' : ' ';
        const char* fuente = TIENE_FEEDBACK[i] ? "(pot)" : "(cmd)";
        Serial.printf("  %-14s %+7.1f° %+7.1f° %+7.1f° %c %s\n",
          JOINT_NAMES[i],
          target_deg[i], current_deg[i], error_deg[i],
          alerta, fuente);
      }
      last_log = millis();
    }
  }
}
