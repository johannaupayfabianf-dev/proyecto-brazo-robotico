#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

#include <micro_ros_arduino.h>

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>

#include <sensor_msgs/msg/joint_state.h>
#include <std_msgs/msg/float32_multi_array.h>

#include <math.h>
#include <string.h>

// ======================================================
// CONFIGURACIÓN GENERAL
// ======================================================

#define NUM_JOINTS 6
#define LED_PIN 2

#define BAUDRATE 115200

// Publicación hacia ROS/RViz
#define PUBLISH_PERIOD_MS 100    // 10 Hz

// Control local
#define CONTROL_PERIOD_MS 20     // 50 Hz

// ======================================================
// FILTROS CONTRA VIBRACIÓN EN RVIZ
// ======================================================

#define VOLTAGE_ALPHA 0.18
#define POSITION_ALPHA 0.25
#define POSITION_DEADBAND_RAD 0.006

// ======================================================
// PCA9685
// ======================================================

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

// ======================================================
// LÍMITES PWM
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
// Deben coincidir con el URDF bueno del paquete ensam_of.
// ======================================================

char joint_1_name[] = "Joint_1";
char joint_2_name[] = "Joint_2";
char joint_3_name[] = "Joint_3";
char joint_4_name[] = "Joint_4";
char joint_5_name[] = "Joint_5";
char joint_gripper_name[] = "Joint_Griper";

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
// SIGNOS DE JOINTS
// Joint_2 y Joint_3 corregidos porque estaban invertidos.
// Joint_Griper usa conversión especial.
// ======================================================

float joint_sign[NUM_JOINTS] = {
   1.0,   // Joint_1
  -1.0,   // Joint_2
  -1.0,   // Joint_3
   1.0,   // Joint_4
   1.0,   // Joint_5
   1.0    // Joint_Griper
};

// ======================================================
// OFFSETS MECÁNICOS
// Servo 90° físico = 0 rad en ROS para Joint_1 a Joint_5.
// La garra usa conversión especial.
// ======================================================

float joint_offset_deg[NUM_JOINTS] = {
  90.00,   // Joint_1
  82.19,   // Joint_2
  88.18,   // Joint_3
  84.06,   // Joint_4 
  89.40,   // Joint_5
   0.0     // Joint_Griper
};
// ======================================================
// NEUTRO DE COMANDO DE LOS SERVOS
// q_ref = 0 rad debe mandar 90° físico en Joint_1 a Joint_5.
// Esto NO es lo mismo que el offset del feedback.
// ======================================================

float servo_neutral_deg[NUM_JOINTS] = {
  90.0,   // Joint_1
  90.0,   // Joint_2
  90.0,   // Joint_3
  90.0,   // Joint_4
  90.0,   // Joint_5
   0.0    // Joint_Griper
};
// ======================================================
// CONVERSIÓN ESPECIAL DE LA GARRA
// Según prueba con RViz:
// garra física abierta  = 0°  -> Joint_Griper = -1.545035 rad
// garra física cerrada  = 90° -> Joint_Griper =  0.000000 rad
// ======================================================

const double GRIPPER_Q_OPEN = -1.5450352670354603;
const double GRIPPER_Q_CLOSED = 0.0;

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
rcl_subscription_t q_ref_subscriber;

sensor_msgs__msg__JointState joint_state_msg;
std_msgs__msg__Float32MultiArray q_ref_msg;

rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
rclc_executor_t executor;

// Memoria estática para JointState
rosidl_runtime_c__String joint_name_data[NUM_JOINTS];
double position_data[NUM_JOINTS] = {0, 0, 0, 0, 0, 0};

// Memoria estática para q_ref
float q_ref_data[NUM_JOINTS] = {0, 0, 0, 0, 0, 0};

// Referencias de movimiento en grados de servo
float target_deg[NUM_JOINTS] = {90, 90, 90, 90, 90, 90};
float command_deg[NUM_JOINTS] = {90, 90, 90, 90, 90, 90};

// Referencia ROS recibida en radianes.
// Se usa para calcular el error real q_ref - q_actual.
float target_ros_rad[NUM_JOINTS] = {0, 0, 0, 0, 0, 0};

bool has_command = false;

// ======================================================
// CONTROL PD ARTICULAR EXTERNO
// ======================================================

float prev_error_deg[NUM_JOINTS] = {0, 0, 0, 0, 0, 0};

float kp_joint[NUM_JOINTS] = {
  0.0625,  // Joint_1
  0.2500,  // Joint_2
  0.1123,  // Joint_3
  0.0625,  // Joint_4
  0.0625,  // Joint_5
  0.0500   // Joint_Griper
};

float kd_joint[NUM_JOINTS] = {
  0.0019,  // Joint_1
  0.0075,  // Joint_2
  0.0034,  // Joint_3
  0.0019,  // Joint_4
  0.0019,  // Joint_5
  0.0000   // Joint_Griper
};

#define PD_DEADBAND_DEG 1.0
#define MAX_PD_STEP_DEG 3.0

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
// Publicación de feedback hacia RViz.
// ======================================================

double sensorDegToRosRad(int canal, float sensor_deg)
{
  // Conversión especial para garra
  if (canal == 5)
  {
    sensor_deg = constrain(sensor_deg, 0.0, 90.0);

    double q_gripper =
      GRIPPER_Q_OPEN +
      (sensor_deg / 90.0) * (GRIPPER_Q_CLOSED - GRIPPER_Q_OPEN);

    return q_gripper;
  }

  // Conversión normal para brazo
  float ros_deg = joint_sign[canal] * (sensor_deg - joint_offset_deg[canal]);

  return ros_deg * M_PI / 180.0;
}

// ======================================================
// ROS RAD → SERVO DEG
// Recepción de q_ref desde ROS 2.
// ======================================================

float rosRadToServoDeg(int canal, float q_rad)
{
  // Conversión especial para garra
  if (canal == 5)
  {
    float q_min = GRIPPER_Q_OPEN;
    float q_max = GRIPPER_Q_CLOSED;

    q_rad = constrain(q_rad, q_min, q_max);

    float servo_deg =
      90.0 * (q_rad - q_min) / (q_max - q_min);

    return constrain(servo_deg, 0.0, 90.0);
  }

  // Inversa de:
  // q_ros = sign * (sensor_deg - offset)
  float q_deg = q_rad * 180.0 / M_PI;

  float servo_deg = (q_deg / joint_sign[canal]) + servo_neutral_deg[canal];

  return constrain(servo_deg, 0.0, 180.0);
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

  if (fabs(position_filtered[canal] - position_data[canal]) > POSITION_DEADBAND_RAD)
  {
    position_data[canal] = position_filtered[canal];
  }

  return position_data[canal];
}

// ======================================================
// MOVER SERVO POR PCA9685
// Usa grados decimales para calcular PWM.
// ======================================================

void moverServo(int canal, float grados)
{
  float pulso_f;

  if (canal <= 2)
  {
    grados = constrain(grados, 0.0, 180.0);
    pulso_f = TD_MIN + (grados / 180.0) * (TD_MAX - TD_MIN);
  }
  else
  {
    if (canal == 5)
    {
      grados = constrain(grados, 0.0, 90.0);
    }
    else
    {
      grados = constrain(grados, 0.0, 180.0);
    }

    pulso_f = MG_MIN + (grados / 180.0) * (MG_MAX - MG_MIN);
  }

  int pulso = (int)round(pulso_f);
  pwm.setPWM(canal, 0, pulso);
}

// ======================================================
// CALLBACK DE /brazo/q_ref
// Espera Float32MultiArray con 6 valores en radianes:
// [Joint_1, Joint_2, Joint_3, Joint_4, Joint_5, Joint_Griper]
// ======================================================

void qRefCallback(const void * msgin)
{
  const std_msgs__msg__Float32MultiArray * msg =
    (const std_msgs__msg__Float32MultiArray *)msgin;

  if (msg->data.size < NUM_JOINTS)
  {
    return;
  }

  if (!has_command)
  {
    for (int i = 0; i < NUM_JOINTS; i++)
    {
      command_deg[i] = calcularAnguloRealDeg(i);
      prev_error_deg[i] = 0.0;
    }
  }

  for (int i = 0; i < NUM_JOINTS; i++)
  {
    float q_rad = msg->data.data[i];

    target_ros_rad[i] = q_rad;
    target_deg[i] = rosRadToServoDeg(i, q_rad);
  }

  has_command = true;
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

  joint_state_msg.velocity.data = NULL;
  joint_state_msg.velocity.size = 0;
  joint_state_msg.velocity.capacity = 0;

  joint_state_msg.effort.data = NULL;
  joint_state_msg.effort.size = 0;
  joint_state_msg.effort.capacity = 0;
}

// ======================================================
// CONFIGURAR MENSAJE q_ref
// ======================================================

void configurarMensajeQRef()
{
  q_ref_msg.layout.dim.data = NULL;
  q_ref_msg.layout.dim.size = 0;
  q_ref_msg.layout.dim.capacity = 0;

  q_ref_msg.layout.data_offset = 0;

  q_ref_msg.data.data = q_ref_data;
  q_ref_msg.data.size = 0;
  q_ref_msg.data.capacity = NUM_JOINTS;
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
// CONTROL PD ARTICULAR EXTERNO
// ======================================================

void actualizarServos()
{
  if (!has_command)
  {
    return;
  }

  for (int i = 0; i < NUM_JOINTS; i++)
  {
    float measured_deg = calcularAnguloRealDeg(i);
    double measured_q_rad = sensorDegToRosRad(i, measured_deg);

    float error_rad = target_ros_rad[i] - measured_q_rad;

    float error_servo_deg = 0.0;

    if (i == 5)
    {
      // Garra:
      // q_open -> servo 0°
      // q_closed -> servo 90°
      error_servo_deg =
        error_rad * 90.0 / (GRIPPER_Q_CLOSED - GRIPPER_Q_OPEN);
    }
    else
    {
      // Brazo:
      // q_ros = sign * (sensor_deg - offset)
      // por tanto, el error equivalente en grados de servo es:
      float error_q_deg = error_rad * 180.0 / M_PI;
      error_servo_deg = error_q_deg / joint_sign[i];
    }

    float d_error = error_servo_deg - prev_error_deg[i];

    // Si ya está cerca en coordenadas ROS, fijar comando base.
    if (fabs(error_servo_deg) < PD_DEADBAND_DEG)
    {
      command_deg[i] = target_deg[i];
      prev_error_deg[i] = error_servo_deg;
      moverServo(i, command_deg[i]);
      continue;
    }

    // PD supervisor usando error consistente con ROS.
    float u = kp_joint[i] * error_servo_deg + kd_joint[i] * d_error;

    // Limitar corrección PD para evitar comandos agresivos.
    u = constrain(u, -4.0, 4.0);

    float desired_command = target_deg[i] + u;

    // Limitar salto por ciclo para evitar movimientos bruscos.
    float step = desired_command - command_deg[i];

    if (fabs(step) > MAX_PD_STEP_DEG)
    {
      step = (step > 0) ? MAX_PD_STEP_DEG : -MAX_PD_STEP_DEG;
    }

    command_deg[i] += step;

    if (i == 5)
    {
      command_deg[i] = constrain(command_deg[i], 0.0, 90.0);
    }
    else
    {
      command_deg[i] = constrain(command_deg[i], 0.0, 180.0);
    }

    moverServo(i, command_deg[i]);

    prev_error_deg[i] = error_servo_deg;
  }
}

// ======================================================
// SETUP
// ======================================================

void setup()
{
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, HIGH);

  Serial.begin(BAUDRATE);

  // Esta función fue la que funcionó en tu instalación.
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
  configurarMensajeQRef();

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

  RCCHECK(rclc_subscription_init_default(
    &q_ref_subscriber,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray),
    "/brazo/q_ref"
  ));

  RCCHECK(rclc_executor_init(
    &executor,
    &support.context,
    1,
    &allocator
  ));

  RCCHECK(rclc_executor_add_subscription(
    &executor,
    &q_ref_subscriber,
    &q_ref_msg,
    &qRefCallback,
    ON_NEW_DATA
  ));

  digitalWrite(LED_PIN, LOW);
}

// ======================================================
// LOOP
// ======================================================

void loop()
{
  static unsigned long last_publish = 0;
  static unsigned long last_control = 0;

  unsigned long now = millis();

  RCSOFTCHECK(rclc_executor_spin_some(&executor, 0));

  if (now - last_control >= CONTROL_PERIOD_MS)
  {
    last_control = now;
    actualizarServos();
  }

  if (now - last_publish >= PUBLISH_PERIOD_MS)
  {
    last_publish = now;
    publicarJointStates();
  }
}