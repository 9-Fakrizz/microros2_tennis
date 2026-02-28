#include <micro_ros_arduino.h>
#include <stdio.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <geometry_msgs/msg/twist.h>
#include <sensor_msgs/msg/imu.h>
#include <std_msgs/msg/float32_multi_array.h>
#include <Wire.h>
#include "SparkFun_BNO08x_Arduino_Library.h"

// =====================================================
// ---------------- Hardware Pins ----------------------
// =====================================================
const int DIR1_PIN = 21;
const int DIR2_PIN = 20;
const int PWM1_PIN = 23;
const int PWM2_PIN = 22;

const int led_relay_pin = 38;

#define BNO08X_RST 40
BNO08x myIMU;

// ---------------- Encoder Pins -----------------------
const int L_A_MINUS = 14;
const int L_A_PLUS  = 15;
const int R_A_MINUS = 16;
const int R_A_PLUS  = 17;

// =====================================================
// ---------------- Robot Parameters -------------------
// =====================================================
const float WHEEL_DIAMETER_MM = 125.0;
const float CIRCUMFERENCE_M =
  (3.14159265 * WHEEL_DIAMETER_MM) / 1000.0;

float pulsesPerRev = 1000.0;
const float MAX_SPEED = 1.0;     // m/s max speed

const int THRESHOLD_HIGH = 700;
const int THRESHOLD_LOW  = 300;

int64_t leftPulseCount  = 0;
int64_t rightPulseCount = 0;

bool leftIsHigh  = false;
bool rightIsHigh = false;

// =====================================================
// ---------------- micro-ROS Objects ------------------
// =====================================================
rcl_subscription_t subscriber;
rcl_publisher_t imu_pub;
rcl_publisher_t encoder_pub;

geometry_msgs__msg__Twist msg_cmd;
sensor_msgs__msg__Imu msg_imu;
std_msgs__msg__Float32MultiArray msg_encoder;

float encoder_data[2];

rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
rcl_timer_t timer;

unsigned long last_cmd_time = 0;

// =====================================================
#define RCCHECK(fn) { rcl_ret_t rc = fn; if(rc != RCL_RET_OK) error_loop(); }
#define RCSOFTCHECK(fn) { rcl_ret_t rc = fn; (void) rc; }

void error_loop() {
  while (1) {
    digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
    delay(200);
  }
}

// =====================================================
// ---------------- Motor Control ----------------------
// =====================================================
void set_motors(float lin_x, float ang_z) {
    float left = lin_x - ang_z;
    float right = lin_x + ang_z;
    
    auto drive = [](int d_pin, int p_pin, float val) {
        digitalWrite(d_pin, val >= 0 ? HIGH : LOW);
        analogWrite(p_pin, (int)constrain(abs(val) * 255, 0, 255));
    };
    
    drive(DIR1_PIN, PWM1_PIN, left);
    drive(DIR2_PIN, PWM2_PIN, right);
}

void cmd_vel_callback(const void * msgin) {
    const geometry_msgs__msg__Twist * msg = (const geometry_msgs__msg__Twist *)msgin;
    last_cmd_time = millis();
    set_motors(msg->linear.x, msg->angular.z);
}

// =====================================================
// ---------------- Encoder Logic ----------------------
// =====================================================
void readLeftEncoder() {
  int plus  = analogRead(L_A_PLUS);
  int minus = analogRead(L_A_MINUS);

  if (!leftIsHigh && plus > THRESHOLD_HIGH) {
    leftPulseCount += (minus < THRESHOLD_LOW) ? 1 : -1;
    leftIsHigh = true;
  } else if (leftIsHigh && plus < THRESHOLD_LOW) {
    leftIsHigh = false;
  }
}

void readRightEncoder() {
  int plus  = analogRead(R_A_PLUS);
  int minus = analogRead(R_A_MINUS);

  if (!rightIsHigh && plus > THRESHOLD_HIGH) {
    rightPulseCount += (minus < THRESHOLD_LOW) ? 1 : -1;
    rightIsHigh = true;
  } else if (rightIsHigh && plus < THRESHOLD_LOW) {
    rightIsHigh = false;
  }
}

// =====================================================
// ---------------- Timer Callback ---------------------
// =====================================================
void timer_callback(rcl_timer_t * timer, int64_t last_call_time) {
  (void) last_call_time;
  if (timer == NULL) return;

  // ---------- Safety timeout ----------
  // if (millis() - last_cmd_time > 1500) {
  //   set_motors(0, 0);
  // }

  // ---------- IMU ----------
  if (myIMU.getSensorEvent()) {

    msg_imu.header.stamp.sec =
      rmw_uros_epoch_millis() / 1000;
    msg_imu.header.stamp.nanosec =
      (rmw_uros_epoch_millis() % 1000) * 1000000;

    msg_imu.header.frame_id.data = (char*)"imu_link";
    msg_imu.header.frame_id.size = strlen("imu_link");
    msg_imu.header.frame_id.capacity = strlen("imu_link")+1;

    if (myIMU.getSensorEventID() ==
        SENSOR_REPORTID_ROTATION_VECTOR) {

      msg_imu.orientation.x = myIMU.getQuatI();
      msg_imu.orientation.y = myIMU.getQuatJ();
      msg_imu.orientation.z = myIMU.getQuatK();
      msg_imu.orientation.w = myIMU.getQuatReal();
    }

    msg_imu.angular_velocity.x = myIMU.getGyroX();
    msg_imu.angular_velocity.y = myIMU.getGyroY();
    msg_imu.angular_velocity.z = myIMU.getGyroZ();

    msg_imu.linear_acceleration.x = myIMU.getAccelX();
    msg_imu.linear_acceleration.y = myIMU.getAccelY();
    msg_imu.linear_acceleration.z = myIMU.getAccelZ();

    msg_imu.orientation_covariance[0] = -1;
    msg_imu.angular_velocity_covariance[0] = -1;
    msg_imu.linear_acceleration_covariance[0] = -1;

    RCSOFTCHECK(rcl_publish(&imu_pub, &msg_imu, NULL));
  }

  // ---------- Encoder ----------
  readLeftEncoder();
  readRightEncoder();

  encoder_data[0] =
    (leftPulseCount / pulsesPerRev) * CIRCUMFERENCE_M;
  encoder_data[1] =
    (rightPulseCount / pulsesPerRev) * CIRCUMFERENCE_M;

  msg_encoder.data.data = encoder_data;
  msg_encoder.data.size = 2;
  msg_encoder.data.capacity = 2;

  RCSOFTCHECK(rcl_publish(&encoder_pub, &msg_encoder, NULL));
}

// =====================================================
// ---------------- Setup ------------------------------
// =====================================================
void setup() {

  set_microros_transports();
  pinMode(LED_BUILTIN, OUTPUT);

  while (rmw_uros_ping_agent(100, 120) != RCL_RET_OK) {
    digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN));
    delay(300);
  }

  Wire.begin();

  if (!myIMU.begin(0x4B, Wire, -1, BNO08X_RST)) {
    error_loop();
  }

  myIMU.enableRotationVector();
  myIMU.enableGyro();
  myIMU.enableAccelerometer();

  pinMode(DIR1_PIN, OUTPUT);
  pinMode(DIR2_PIN, OUTPUT);
  pinMode(PWM1_PIN, OUTPUT);
  pinMode(PWM2_PIN, OUTPUT);
  pinMode(led_relay_pin, OUTPUT);
  digitalWrite(led_relay_pin, LOW);

  pinMode(L_A_PLUS, INPUT);
  pinMode(L_A_MINUS, INPUT);
  pinMode(R_A_PLUS, INPUT);
  pinMode(R_A_MINUS, INPUT);

  analogReadResolution(10);

  allocator = rcl_get_default_allocator();
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  RCCHECK(rclc_node_init_default(&node, "teensy_bot", "", &support));

  RCCHECK(rclc_subscription_init_default(
    &subscriber,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
    "cmd_vel"));

  RCCHECK(rclc_publisher_init_default(
    &imu_pub,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu),
    "imu_data"));

  RCCHECK(rclc_publisher_init_default(
    &encoder_pub,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32MultiArray),
    "wheel_encoder"));

  RCCHECK(rclc_timer_init_default(
    &timer,
    &support,
    RCL_MS_TO_NS(50),
    timer_callback));

  RCCHECK(rclc_executor_init(&executor, &support.context, 2, &allocator));
  RCCHECK(rclc_executor_add_subscription(
    &executor, &subscriber, &msg_cmd,
    &cmd_vel_callback, ON_NEW_DATA));
  RCCHECK(rclc_executor_add_timer(&executor, &timer));

  digitalWrite(led_relay_pin, HIGH);
  last_cmd_time = millis();
}

// =====================================================
// ---------------- Loop -------------------------------
// =====================================================
void loop() {
  RCSOFTCHECK(
    rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10)));
}
