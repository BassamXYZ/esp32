#include <Arduino.h>
#include <WiFi.h>
#include <Wire.h>
#include <MPU6050_light.h>

// micro-ROS
#include <micro_ros_platformio.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <sensor_msgs/msg/imu.h>
#include <geometry_msgs/msg/twist.h>

// -------------------- Pin definitions --------------------
// Left motor
#define L_IN1 26
#define L_IN2 27
#define L_EN  14   // PWM-capable pin
// Right motor
#define R_IN1 25
#define R_IN2 33
#define R_EN  32   // PWM-capable pin

// -------------------- Robot parameters --------------------
const float wheel_separation = 0.30f;  // distance between wheels (m)
const float max_pwm = 255.0f;          // 8-bit PWM
const float max_linear_vel = 0.5f;     // m/s at max PWM

// -------------------- WiFi & micro-ROS settings --------------------
char* ssid = "your_ssid";
char* password = "your_password";

// micro-ROS Agent IP (laptop running "micro-ROS-agent udp4 --port 8888")
const char* agent_ip = "192.168.1.100";
const uint16_t agent_port = 8888;

// -------------------- Global objects --------------------
MPU6050 mpu(Wire);

rcl_publisher_t imu_publisher;
sensor_msgs__msg__Imu imu_msg;

rcl_subscription_t cmd_vel_sub;
geometry_msgs__msg__Twist cmd_vel_msg;

rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
rcl_timer_t imu_timer;

// Motor control variables
float target_linear_x = 0.0f;
float target_angular_z = 0.0f;
unsigned long last_cmd_time = 0;

// ==================== Motor control functions ====================
void set_motor(int in1, int in2, int en, float speed) {
  // speed: -1.0 .. +1.0
  bool forward = (speed >= 0);
  int pwm_val = constrain(abs(speed) * max_pwm, 0, max_pwm);

  digitalWrite(in1, forward ? HIGH : LOW);
  digitalWrite(in2, forward ? LOW : HIGH);
  analogWrite(en, pwm_val);
}

void stop_motors() {
  set_motor(L_IN1, L_IN2, L_EN, 0);
  set_motor(R_IN1, R_IN2, R_EN, 0);
}

void apply_cmd_vel() {
  // Timeout: stop if no command received for 1 second
  if (millis() - last_cmd_time > 1000) {
    target_linear_x = 0.0f;
    target_angular_z = 0.0f;
  }

  // Differential drive kinematics
  float left_speed = target_linear_x - target_angular_z * wheel_separation / 2.0f;
  float right_speed = target_linear_x + target_angular_z * wheel_separation / 2.0f;

  // Normalize to [-1,1] for PWM
  left_speed = constrain(left_speed / max_linear_vel, -1.0f, 1.0f);
  right_speed = constrain(right_speed / max_linear_vel, -1.0f, 1.0f);

  set_motor(L_IN1, L_IN2, L_EN, left_speed);
  set_motor(R_IN1, R_IN2, R_EN, right_speed);
}

// ==================== micro-ROS callbacks ====================
void cmd_vel_callback(const void *msgin) {
  const geometry_msgs__msg__Twist *msg = (const geometry_msgs__msg__Twist *)msgin;
  target_linear_x = msg->linear.x;
  target_angular_z = msg->angular.z;
  last_cmd_time = millis();
}

// Euler angles (degrees) to quaternion
void euler_to_quat(float roll, float pitch, float yaw, float *q) {
  float cy = cos(yaw * 0.5);
  float sy = sin(yaw * 0.5);
  float cp = cos(pitch * 0.5);
  float sp = sin(pitch * 0.5);
  float cr = cos(roll * 0.5);
  float sr = sin(roll * 0.5);

  q[0] = cr * cp * cy + sr * sp * sy; // w
  q[1] = sr * cp * cy - cr * sp * sy; // x
  q[2] = cr * sp * cy + sr * cp * sy; // y
  q[3] = cr * cp * sy - sr * sp * cy; // z
}

void imu_timer_callback(rcl_timer_t *timer, int64_t last_call_time) {
  (void) last_call_time;
  mpu.update();

  // --- Fill IMU message ---
  // Orientation (from DMP-like fusion)
  float roll  = mpu.getAngleX() * DEG_TO_RAD;
  float pitch = mpu.getAngleY() * DEG_TO_RAD;
  float yaw   = mpu.getAngleZ() * DEG_TO_RAD;
  euler_to_quat(roll, pitch, yaw, imu_msg.orientation.w_array);

  // Angular velocity (raw gyro, rad/s)
  imu_msg.angular_velocity.x = mpu.getGyroX() * DEG_TO_RAD;
  imu_msg.angular_velocity.y = mpu.getGyroY() * DEG_TO_RAD;
  imu_msg.angular_velocity.z = mpu.getGyroZ() * DEG_TO_RAD;

  // Linear acceleration (raw accel, m/s^2)
  imu_msg.linear_acceleration.x = mpu.getAccX() * 9.80665f;
  imu_msg.linear_acceleration.y = mpu.getAccY() * 9.80665f;
  imu_msg.linear_acceleration.z = mpu.getAccZ() * 9.80665f;

  // Set covariance matrices to unknown (-1)
  for (int i = 0; i < 9; i++) {
    imu_msg.orientation_covariance[i] = 0.0;
    imu_msg.angular_velocity_covariance[i] = 0.0;
    imu_msg.linear_acceleration_covariance[i] = 0.0;
  }
  imu_msg.orientation_covariance[0] = -1.0;
  imu_msg.angular_velocity_covariance[0] = -1.0;
  imu_msg.linear_acceleration_covariance[0] = -1.0;

  rcl_publish(&imu_publisher, &imu_msg, NULL);
}

// ==================== Setup ====================
void setup() {
  // Initialize serial for debug
  Serial.begin(115200);
  delay(1000);

  // ---- Wi-Fi ----
  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("WiFi connected, IP: " + WiFi.localIP().toString());

  // ---- Motors pins ----
  pinMode(L_IN1, OUTPUT); pinMode(L_IN2, OUTPUT); pinMode(L_EN, OUTPUT);
  pinMode(R_IN1, OUTPUT); pinMode(R_IN2, OUTPUT); pinMode(R_EN, OUTPUT);
  stop_motors();

  // ---- MPU6050 ----
  Wire.begin(21, 22);  // SDA=21, SCL=22 (default ESP32)
  byte status = mpu.begin();
  if (status != 0) {
    Serial.println("MPU6050 connection failed");
    while (1);
  }
  Serial.println("Calculating offsets (keep the robot still and flat)...");
  mpu.calcOffsets(true, true);
  Serial.println("MPU6050 ready.");

  // ---- micro-ROS ----
  set_microros_wifi_transports(ssid, password, agent_ip, agent_port);
  delay(2000);

  allocator = rcl_get_default_allocator();
  rclc_support_init(&support, 0, NULL, &allocator);
  rclc_node_init_default(&node, "esp32_differential_robot", "", &support);

  // Publisher: IMU data
  rclc_publisher_init_default(
    &imu_publisher,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu),
    "imu/data_raw");

  // Subscriber: cmd_vel
  rclc_subscription_init_default(
    &cmd_vel_sub,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
    "cmd_vel");

  // Executor
  rclc_executor_init(&executor, &support.context, 2, &allocator);
  rclc_executor_add_subscription(
    &executor, &cmd_vel_sub, &cmd_vel_msg, &cmd_vel_callback, ON_NEW_DATA);

  // Timer to publish IMU at 50 Hz (20 ms period)
  rclc_timer_init_default(
    &imu_timer,
    &support,
    RCL_MS_TO_NS(20),
    imu_timer_callback);
  rclc_executor_add_timer(&executor, &imu_timer);

  // Initialize IMU message
  imu_msg.header.frame_id.data = (char*)"imu_link";
  imu_msg.header.frame_id.size = strlen("imu_link");
  imu_msg.header.frame_id.capacity = 20;

  Serial.println("micro-ROS node ready.");
}

// ==================== Loop ====================
void loop() {
  apply_cmd_vel();               // refresh motor outputs
  rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));
}
