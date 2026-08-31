#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

#include <micro_ros_arduino.h>

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>

#include <sensor_msgs/msg/joint_state.h>

#include <math.h>
#include <string.h>

// ======================================================
// CONFIGURACIÓN GENERAL
// ======================================================

#define NUM_JOINTS 6
#define LED_PIN 2

#define BAUDRATE 115200
#define PUBLISH_PERIOD_MS 100   // 100 ms = 10 Hz estable

// ======================================================
// FILTROS CONTRA VIBRACIÓN
// ======================================================

// Filtro sobre voltaje ADC.
// Más bajo = más suave, pero responde más lento.
#define VOLTAGE_ALPHA 0.30

// Filtro sobre posición final en radianes.
// Más bajo = menos vibración, pero más retardo visual.
#define POSITION_ALPHA 0.30

// Zona muerta final.
// 0.03 rad ≈ 1.7 grados.
#define POSITION_DEADBAND_RAD 0.025

// ======================================================
// PCA9685
// ======================================================

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

// ======================================================
// LÍMITES PWM — para fases posteriores
// ======================================================

#define TD_MIN 102
#define TD_MAX 500

#define MG_MIN 110
#define MG_MAX 473

// ======================================================
// ADC PINS
// ======================================================

const int PINES[NUM_JOINTS] = {
  36, 39, 34, 35, 32, 33
};

// ======================================================
// NOMBRES DE JOINTS ROS
// Deben coincidir exactamente con el URDF.
// ======================================================

char joint_1_name[] = "joint_1";
char joint_2_name[] = "joint_2";
char joint_3_name[] = "joint_3";
char joint_4_name[] = "joint_4";
char joint_5_name[] = "joint_5";
char joint_gripper_name[] = "joint_gripper";

char *joint_names[NUM_JOINTS] = {
  joint_1_name,
  joint_2_name,
  joint_3_name,
  joint_4_name,
  joint_5_name,
  joint_gripper_name
};

char frame_id[] = "base_link";

// ======================================================
// SIGNOS DE LOS JOINTS
// joint_2 y joint_3 estaban invertidos en RViz.
// ======================================================

float joint_sign[NUM_JOINTS] = {
   1.0,   // joint_1
  -1.0,   // joint_2
  -1.0,   // joint_3
   1.0,   // joint_4
   1.0,   // joint_5
   1.0    // joint_gripper
};

// ======================================================
// OFFSETS MECÁNICOS
// Servo en 90° físico = 0 rad en ROS para joints 1–5.
// ======================================================

float joint_offset_deg[NUM_JOINTS] = {
  90.0,   // joint_1
  90.0,   // joint_2
  90.0,   // joint_3
  90.0,   // joint_4
  90.0,   // joint_5
   0.0    // joint_gripper
};

// ======================================================
// FILTRO DIGITAL DE VOLTAJE
// Media recortada + filtro IIR
// ======================================================

#define ADC_SAMPLES 9
#define ADC_TRIM 2

float voltage_filtered[NUM_JOINTS] = {0, 0, 0, 0, 0, 0};
bool voltage_filter_initialized[NUM_JOINTS] = {
  false, false, false, false, false, false
};

// ======================================================
// FILTRO DIGITAL DE POSICIÓN FINAL
// ======================================================

double position_filtered[NUM_JOINTS] = {0, 0, 0, 0, 0, 0};
bool position_filter_initialized[NUM_JOINTS] = {
  false, false, false, false, false, false
};

// ======================================================
// MICRO-ROS
// ======================================================

rcl_publisher_t joint_state_publisher;
sensor_msgs__msg__JointState joint_state_msg;

rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;

// Memoria estática para JointState
rosidl_runtime_c__String joint_name_data[NUM_JOINTS];
double position_data[NUM_JOINTS] = {0, 0, 0, 0, 0, 0};

// ======================================================
// MACROS MICRO-ROS
// ======================================================

#define RCCHECK(fn) { \
  rcl_ret_t temp_rc = fn; \
  if ((temp_rc != RCL_RET_OK)) { error_loop(); } \
}

#define RCSOFTCHECK(fn) { \
  rcl_ret_t temp_rc = fn; \
  if ((temp_rc != RCL_RET_OK)) { } \
}

// ======================================================
// ERROR LOOP
// ======================================================

void error_loop()
{
  while (1)
  {
    digitalWrite(LED_PIN, !digitalRead(LED_PIN));
    delay(100);
  }
}

// ======================================================
// ORDENAMIENTO SIMPLE PARA FILTRO
// ======================================================

void ordenarArray(int *arr, int n)
{
  for (int i = 0; i < n - 1; i++)
  {
    for (int j = 0; j < n - i - 1; j++)
    {
      if (arr[j] > arr[j + 1])
      {
        int temp = arr[j];
        arr[j] = arr[j + 1];
        arr[j + 1] = temp;
      }
    }
  }
}

// ======================================================
// LEER VOLTAJE FILTRADO
// ======================================================

float leerVoltajeFiltrado(int canal)
{
  int muestras[ADC_SAMPLES];

  for (int i = 0; i < ADC_SAMPLES; i++)
  {
    muestras[i] = analogRead(PINES[canal]);
    delayMicroseconds(150);
  }

  ordenarArray(muestras, ADC_SAMPLES);

  long suma = 0;
  int contador = 0;

  for (int i = ADC_TRIM; i < ADC_SAMPLES - ADC_TRIM; i++)
  {
    suma += muestras[i];
    contador++;
  }

  float adc = suma / (float)contador;
  float voltaje = adc * 3.3 / 4095.0;

  if (!voltage_filter_initialized[canal])
  {
    voltage_filtered[canal] = voltaje;
    voltage_filter_initialized[canal] = true;
  }
  else
  {
    voltage_filtered[canal] =
      VOLTAGE_ALPHA * voltaje +
      (1.0 - VOLTAGE_ALPHA) * voltage_filtered[canal];
  }

  return voltage_filtered[canal];
}

// ======================================================
// ÁNGULO REAL CALIBRADO EN GRADOS
// Usa tu calibración real por canal.
// ======================================================

float calcularAnguloRealDeg(int canal)
{
  float v = leerVoltajeFiltrado(canal);
  float angulo = 0.0;

  switch (canal)
  {
    // =========================================
    // TD8120 DIRECTOS
    // =========================================

    case 0:
      angulo = (v - 0.606) * 180.0 / (2.513 - 0.606);
      angulo = constrain(angulo, 0.0, 180.0);
      break;

    case 1:
      angulo = (v - 0.671) * 180.0 / (2.526 - 0.671);
      angulo = constrain(angulo, 0.0, 180.0);
      break;

    case 2:
      angulo = (v - 0.583) * 180.0 / (2.520 - 0.583);
      angulo = constrain(angulo, 0.0, 180.0);
      break;

    // =========================================
    // MG90S INVERTIDOS
    // =========================================

    case 3:
      angulo = (1.411 - v) * 180.0 / (1.411 - 0.035);
      angulo = constrain(angulo, 0.0, 180.0);
      break;

    case 4:
      angulo = (1.401 - v) * 180.0 / (1.401 - 0.031);
      angulo = constrain(angulo, 0.0, 180.0);
      break;

    // =========================================
    // GARRA — 0 a 90 grados
    // =========================================

    case 5:
      angulo = (1.370 - v) * 90.0 / (1.370 - 0.716);
      angulo = constrain(angulo, 0.0, 90.0);
      break;

    default:
      angulo = 0.0;
      break;
  }

  return angulo;
}

// ======================================================
// SENSOR DEG → ROS RAD
// q_ros = signo * (ángulo_sensor - offset)
// ======================================================

double sensorDegToRosRad(int canal, float sensor_deg)
{
  float ros_deg = joint_sign[canal] * (sensor_deg - joint_offset_deg[canal]);
  return ros_deg * M_PI / 180.0;
}

// ======================================================
// FILTRAR POSICIÓN FINAL EN RADIANES
// ======================================================

double filtrarPosicionRad(int canal, double nueva_pos)
{
  if (!position_filter_initialized[canal])
  {
    position_filtered[canal] = nueva_pos;
    position_filter_initialized[canal] = true;
  }
  else
  {
    position_filtered[canal] =
      POSITION_ALPHA * nueva_pos +
      (1.0 - POSITION_ALPHA) * position_filtered[canal];
  }

  // Zona muerta antes de publicar.
  if (fabs(position_filtered[canal] - position_data[canal]) > POSITION_DEADBAND_RAD)
  {
    position_data[canal] = position_filtered[canal];
  }

  return position_data[canal];
}

// ======================================================
// CONFIGURAR MENSAJE JOINTSTATE
// ======================================================

void configurarMensajeJointState()
{
  joint_state_msg.header.frame_id.data = frame_id;
  joint_state_msg.header.frame_id.size = strlen(frame_id);
  joint_state_msg.header.frame_id.capacity = strlen(frame_id) + 1;

  joint_state_msg.name.data = joint_name_data;
  joint_state_msg.name.size = NUM_JOINTS;
  joint_state_msg.name.capacity = NUM_JOINTS;

  for (int i = 0; i < NUM_JOINTS; i++)
  {
    joint_name_data[i].data = joint_names[i];
    joint_name_data[i].size = strlen(joint_names[i]);
    joint_name_data[i].capacity = strlen(joint_names[i]) + 1;
  }

  joint_state_msg.position.data = position_data;
  joint_state_msg.position.size = NUM_JOINTS;
  joint_state_msg.position.capacity = NUM_JOINTS;

  // Velocity y effort vacíos.
  joint_state_msg.velocity.data = NULL;
  joint_state_msg.velocity.size = 0;
  joint_state_msg.velocity.capacity = 0;

  joint_state_msg.effort.data = NULL;
  joint_state_msg.effort.size = 0;
  joint_state_msg.effort.capacity = 0;
}

// ======================================================
// PUBLICAR JOINT STATES
// ======================================================

void publicarJointStates()
{
  unsigned long now = millis();

  joint_state_msg.header.stamp.sec = now / 1000;
  joint_state_msg.header.stamp.nanosec = (now % 1000) * 1000000;

  for (int i = 0; i < NUM_JOINTS; i++)
  {
    float angulo_deg = calcularAnguloRealDeg(i);
    double nueva_pos = sensorDegToRosRad(i, angulo_deg);
    position_data[i] = filtrarPosicionRad(i, nueva_pos);
  }

  RCSOFTCHECK(rcl_publish(&joint_state_publisher, &joint_state_msg, NULL));
}

// ======================================================
// SETUP
// ======================================================

void setup()
{
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH);

  Serial.begin(BAUDRATE);

  // Esta fue la función que te funcionó en tu instalación.
  set_microros_transports();

  delay(2000);

  // I2C PCA9685
  Wire.begin(21, 22);
  Wire.setClock(400000);

  pwm.begin();
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(50);

  // ADC ESP32
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  for (int i = 0; i < NUM_JOINTS; i++)
  {
    analogSetPinAttenuation(PINES[i], ADC_11db);
  }

  configurarMensajeJointState();

  allocator = rcl_get_default_allocator();

  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));

  RCCHECK(rclc_node_init_default(
    &node,
    "brazo_esp32_node",
    "",
    &support
  ));

  RCCHECK(rclc_publisher_init_best_effort(
    &joint_state_publisher,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, JointState),
    "/brazo/joint_states"
  ));

  digitalWrite(LED_PIN, LOW);
}

// ======================================================
// LOOP
// Publicación manual estable a 10 Hz.
// ======================================================

void loop()
{
  static unsigned long last_publish = 0;
  unsigned long now = millis();

  if (now - last_publish >= PUBLISH_PERIOD_MS)
  {
    last_publish = now;
    publicarJointStates();
  }
}