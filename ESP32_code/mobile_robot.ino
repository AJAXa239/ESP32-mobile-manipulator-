#include <micro_ros_arduino.h>
#include <WiFi.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>

#include <geometry_msgs/msg/twist.h>
#include <std_msgs/msg/float32.h>

#include <math.h>

// ================= WIFI / MICRO-ROS =================
#include "secrets.h"

char agent_ip[] = "192.168.1.5";   // check with `hostname -I` before each session
const uint32_t AGENT_PORT = 8888;

// ================= SERIAL2 JOYSTICK SHIELD =================
#define JOY_RX 16
#define JOY_TX 17

const float JOY_CENTER = 512.0f;
const float JOY_DEADBAND = 45.0f;

// ================= L298N MOTORS =================
const int enA = 14;
const int in1 = 27;
const int in2 = 26;

const int enB = 32;
const int in3 = 25;
const int in4 = 33;

const int freq = 1000;
const int pwmChannelA = 0;
const int pwmChannelB = 1;
const int resolution = 8;

float LEFT_MOTOR_TRIM  = 1.00f;
float RIGHT_MOTOR_TRIM = 2.00f;

const unsigned long CMD_TIMEOUT_MS = 2000;
unsigned long last_cmd_time = 0;
bool motors_timed_out = true;

// ================= PCA9685 ARM =================
Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);

const int SERVO_FREQ = 50;

const int WAIST_CHANNEL = 9;
const int SHOULDER_CHANNEL = 11;
const int ELBOW_CHANNEL = 12;
const int GRIPPER_CHANNEL = 15;

const float JOINT_MIN = 10.0f;
const float JOINT_MAX = 160.0f;
const float ARM_BTN_STEP = 1.5f;

// Targets (set by ROS commands or buttons) and current positions (smoothed)
float waist_angle = 110.0, shoulder_angle = 110.0, elbow_angle = 110.0, gripper_angle = 110.0;
float waist_current = 110.0, shoulder_current = 110.0, elbow_current = 110.0, gripper_current = 110.0;

// Set true once the PCA9685 is found; joints are then driven from boot
bool waist_active = false, shoulder_active = false, elbow_active = false, gripper_active = false;

const float SERVO_STEP = 2.0;
const unsigned long SERVO_UPDATE_INTERVAL = 20;
unsigned long last_servo_update = 0;

const int SERVO_MIN_PULSE = 110;
const int SERVO_MAX_PULSE = 500;

// ================= MICRO-ROS OBJECTS =================
rcl_allocator_t allocator;
rclc_support_t support;
rcl_node_t node;
rclc_executor_t executor;

rcl_subscription_t twist_subscriber;
rcl_subscription_t base_subscriber;
rcl_subscription_t shoulder_subscriber;
rcl_subscription_t elbow_subscriber;
rcl_subscription_t gripper_subscriber;

geometry_msgs__msg__Twist twist_msg;
std_msgs__msg__Float32 base_msg;
std_msgs__msg__Float32 shoulder_msg;
std_msgs__msg__Float32 elbow_msg;
std_msgs__msg__Float32 gripper_msg;

// ================= ERROR HANDLING =================
void stopMotors()
{
  ledcWrite(enA, 0);
  ledcWrite(enB, 0);
  digitalWrite(in1, LOW);
  digitalWrite(in2, LOW);
  digitalWrite(in3, LOW);
  digitalWrite(in4, LOW);
}

void error_loop()
{
  stopMotors();
  Serial.println("Error - rebooting in 3s");
  delay(3000);
  ESP.restart();
}

#define RCCHECK(fn) { \
  rcl_ret_t temp_rc = fn; \
  if (temp_rc != RCL_RET_OK) { \
    Serial.print("micro-ROS error at line "); \
    Serial.print(__LINE__); \
    Serial.print(" rc="); \
    Serial.println(temp_rc); \
    error_loop(); \
  } \
}

// ================= MOTORS =================
void setMotor(int pin1, int pin2, int enablePin, float speed, float motorTrim)
{
  speed = speed * motorTrim;
  speed = constrain(speed, -1.0f, 1.0f);

  if (speed > 0.0f) {
    digitalWrite(pin1, HIGH);
    digitalWrite(pin2, LOW);
  } else if (speed < 0.0f) {
    digitalWrite(pin1, LOW);
    digitalWrite(pin2, HIGH);
  } else {
    digitalWrite(pin1, LOW);
    digitalWrite(pin2, LOW);
  }

  ledcWrite(enablePin, (int)(fabs(speed) * 255.0f));
}

void applyDriveCommand(float linear, float angular)
{
  if (!isfinite(linear) || !isfinite(angular)) {
    stopMotors();
    last_cmd_time = millis();
    motors_timed_out = false;
    return;
  }

  float left = constrain(linear - angular, -1.0f, 1.0f);
  float right = constrain(linear + angular, -1.0f, 1.0f);

  setMotor(in1, in2, enA, left, LEFT_MOTOR_TRIM);
  setMotor(in3, in4, enB, right, RIGHT_MOTOR_TRIM);

  last_cmd_time = millis();
  motors_timed_out = false;
}

void twist_callback(const void *msgin)
{
  const geometry_msgs__msg__Twist *msg = (const geometry_msgs__msg__Twist *)msgin;
  applyDriveCommand(msg->linear.x, msg->angular.z);
}

// ================= JOYSTICK & BUTTON INPUT =================
float normalizeJoyAxis(int rawVal, bool invert = false)
{
  float diff = (float)rawVal - JOY_CENTER;
  if (fabs(diff) <= JOY_DEADBAND) {
    return 0.0f;
  }

  float norm = 0.0f;
  if (diff > 0.0f) {
    norm = (diff - JOY_DEADBAND) / (1023.0f - JOY_CENTER - JOY_DEADBAND);
  } else {
    norm = (diff + JOY_DEADBAND) / (JOY_CENTER - JOY_DEADBAND);
  }

  norm = constrain(norm, -1.0f, 1.0f);
  return invert ? -norm : norm;
}

void processJoystickSerial()
{
  while (Serial2.available()) {
    String data = Serial2.readStringUntil('\n');
    data.trim();
    if (data.length() == 0) continue;

    int values[9];
    int count = 0;
    char buffer[100];
    data.toCharArray(buffer, sizeof(buffer));

    char *token = strtok(buffer, ",");
    while (token != nullptr && count < 9) {
      values[count++] = atoi(token);
      token = strtok(nullptr, ",");
    }

    if (count != 9) continue;

    int joyX = values[0];
    int joyY = values[1];

    bool A = values[2] != 0;  // Arm forward
    bool B = values[3] != 0;  // Arm right (waist)
    bool C = values[4] != 0;  // Arm backward
    bool D = values[5] != 0;  // Arm left (waist)
    // bool E = values[6] != 0;
    // bool F = values[7] != 0;
    // bool K = values[8] != 0;

    // X -> forward/backward, Y -> left/right
    float linear = normalizeJoyAxis(joyX, false);
    float angular = normalizeJoyAxis(joyY, false);

    if (fabs(linear) > 0.0f || fabs(angular) > 0.0f) {
      applyDriveCommand(linear, angular);
    }

    // Buttons move the arm: A = forward, C = backward, D = left, B = right
    if (A) {
      shoulder_angle = constrain(shoulder_angle - ARM_BTN_STEP, JOINT_MIN, JOINT_MAX);
      elbow_angle    = constrain(elbow_angle - ARM_BTN_STEP, JOINT_MIN, JOINT_MAX);
    }
    if (C) {
      shoulder_angle = constrain(shoulder_angle + ARM_BTN_STEP, JOINT_MIN, JOINT_MAX);
      elbow_angle    = constrain(elbow_angle + ARM_BTN_STEP, JOINT_MIN, JOINT_MAX);
    }
    if (D) {
      waist_angle = constrain(waist_angle + ARM_BTN_STEP, JOINT_MIN, JOINT_MAX);
    }
    if (B) {
      waist_angle = constrain(waist_angle - ARM_BTN_STEP, JOINT_MIN, JOINT_MAX);
    }
  }
}

// Rate-limited print so you can see arm commands arriving
void logArm(int i, const char *name, float v)
{
  static unsigned long last[4] = {0, 0, 0, 0};
  if (millis() - last[i] > 500) {
    last[i] = millis();
    Serial.print("ARM ");
    Serial.print(name);
    Serial.print(" = ");
    Serial.println(v);
  }
}

// ================= ARM CALLBACKS =================
void base_callback(const void *msgin)
{
  const std_msgs__msg__Float32 *msg = (const std_msgs__msg__Float32 *)msgin;
  if (!isfinite(msg->data)) return;
  waist_angle = constrain(msg->data, 0.0f, 180.0f);
  logArm(0, "waist", waist_angle);
}

void shoulder_callback(const void *msgin)
{
  const std_msgs__msg__Float32 *msg = (const std_msgs__msg__Float32 *)msgin;
  if (!isfinite(msg->data)) return;
  shoulder_angle = constrain(msg->data, 0.0f, 180.0f);
  logArm(1, "shoulder", shoulder_angle);
}

void elbow_callback(const void *msgin)
{
  const std_msgs__msg__Float32 *msg = (const std_msgs__msg__Float32 *)msgin;
  if (!isfinite(msg->data)) return;
  elbow_angle = constrain(msg->data, 0.0f, 180.0f);
  logArm(2, "elbow", elbow_angle);
}

void gripper_callback(const void *msgin)
{
  const std_msgs__msg__Float32 *msg = (const std_msgs__msg__Float32 *)msgin;
  if (!isfinite(msg->data)) return;
  gripper_angle = constrain(msg->data, 0.0f, 180.0f);
  logArm(3, "gripper", gripper_angle);
}

// ================= ARM UPDATE =================
int angleToPulse(float angle)
{
  angle = constrain(angle, 0.0f, 180.0f);
  return map((int)angle, 0, 180, SERVO_MIN_PULSE, SERVO_MAX_PULSE);
}

void smoothMove(float &current, float target)
{
  if (current < target) {
    current += SERVO_STEP;
    if (current > target) current = target;
  } else if (current > target) {
    current -= SERVO_STEP;
    if (current < target) current = target;
  }
}

void updateArmServos()
{
  if (millis() - last_servo_update < SERVO_UPDATE_INTERVAL) return;
  last_servo_update = millis();

  if (waist_active) {
    smoothMove(waist_current, waist_angle);
    pwm.setPWM(WAIST_CHANNEL, 0, angleToPulse(waist_current));
  }
  if (shoulder_active) {
    smoothMove(shoulder_current, shoulder_angle);
    pwm.setPWM(SHOULDER_CHANNEL, 0, angleToPulse(shoulder_current));
  }
  if (elbow_active) {
    smoothMove(elbow_current, elbow_angle);
    pwm.setPWM(ELBOW_CHANNEL, 0, angleToPulse(elbow_current));
  }
  if (gripper_active) {
    smoothMove(gripper_current, gripper_angle);
    pwm.setPWM(GRIPPER_CHANNEL, 0, angleToPulse(gripper_current));
  }
}

// ================= SETUP =================
void setup()
{
  Serial.begin(115200);
  Serial2.begin(115200, SERIAL_8N1, JOY_RX, JOY_TX);
  delay(2000);
  Serial.println("ESP32 MOBILE MANIPULATOR");

  pinMode(in1, OUTPUT);
  pinMode(in2, OUTPUT);
  pinMode(in3, OUTPUT);
  pinMode(in4, OUTPUT);

  bool pwmA_OK = ledcAttachChannel(enA, freq, resolution, pwmChannelA);
  bool pwmB_OK = ledcAttachChannel(enB, freq, resolution, pwmChannelB);
  if (!pwmA_OK || !pwmB_OK) {
    Serial.println("ERROR: Motor PWM initialization failed!");
    error_loop();
  }
  stopMotors();

  Wire.begin(21, 22);
  if (!pwm.begin()) {
    Serial.println("PCA9685 not detected - arm will not move, base still works");
  } else {
    pwm.setPWMFreq(SERVO_FREQ);

    // Drive the 110 deg reference pose immediately, before WiFi/micro-ROS start
    pwm.setPWM(WAIST_CHANNEL, 0, angleToPulse(waist_current));
    pwm.setPWM(SHOULDER_CHANNEL, 0, angleToPulse(shoulder_current));
    pwm.setPWM(ELBOW_CHANNEL, 0, angleToPulse(elbow_current));
    pwm.setPWM(GRIPPER_CHANNEL, 0, angleToPulse(gripper_current));

    waist_active = shoulder_active = elbow_active = gripper_active = true;
    Serial.println("PCA9685 ready - holding 110 deg reference pose");
  }

  Serial.print("Connecting to WiFi: ");
  Serial.println(WIFI_SSID);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  unsigned long wifi_start = millis();
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
    if (millis() - wifi_start > 20000) {
      Serial.println("\nWiFi connection failed!");
      error_loop();
    }
  }
  WiFi.setSleep(false);
  Serial.print("\nWiFi connected, ESP32 IP: ");
  Serial.println(WiFi.localIP());

  set_microros_wifi_transports(WIFI_SSID, WIFI_PASSWORD, agent_ip, AGENT_PORT);
  delay(2000);

  allocator = rcl_get_default_allocator();
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  RCCHECK(rclc_node_init_default(&node, "esp32_mobile_manipulator", "", &support));

  RCCHECK(rclc_subscription_init_default(&twist_subscriber, &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "/cmd_vel"));
  RCCHECK(rclc_subscription_init_default(&base_subscriber, &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32), "/arm/base/command"));
  RCCHECK(rclc_subscription_init_default(&shoulder_subscriber, &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32), "/arm/shoulder/command"));
  RCCHECK(rclc_subscription_init_default(&elbow_subscriber, &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32), "/arm/elbow/command"));
  RCCHECK(rclc_subscription_init_default(&gripper_subscriber, &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32), "/arm/gripper/command"));

  RCCHECK(rclc_executor_init(&executor, &support.context, 5, &allocator));

  RCCHECK(rclc_executor_add_subscription(&executor, &twist_subscriber, &twist_msg, &twist_callback, ON_NEW_DATA));
  RCCHECK(rclc_executor_add_subscription(&executor, &base_subscriber, &base_msg, &base_callback, ON_NEW_DATA));
  RCCHECK(rclc_executor_add_subscription(&executor, &shoulder_subscriber, &shoulder_msg, &shoulder_callback, ON_NEW_DATA));
  RCCHECK(rclc_executor_add_subscription(&executor, &elbow_subscriber, &elbow_msg, &elbow_callback, ON_NEW_DATA));
  RCCHECK(rclc_executor_add_subscription(&executor, &gripper_subscriber, &gripper_msg, &gripper_callback, ON_NEW_DATA));

  stopMotors();
  last_cmd_time = millis();
  motors_timed_out = true;

  Serial.println("micro-ROS ready - waiting for commands");
}

// ================= LOOP =================
void loop()
{
  processJoystickSerial();

  rcl_ret_t ret = rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));
  if (ret != RCL_RET_OK && ret != RCL_RET_TIMEOUT) {
    Serial.print("Executor error: ");
    Serial.println(ret);
  }

  updateArmServos();

  if (millis() - last_cmd_time > CMD_TIMEOUT_MS) {
    if (!motors_timed_out) {
      Serial.println("cmd_vel timeout - stopping base");
      motors_timed_out = true;
    }
    stopMotors();
  }
}