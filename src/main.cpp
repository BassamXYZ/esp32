#include <Arduino.h>
#include <WiFi.h>
#include <micro_ros_platformio.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <sensor_msgs/msg/imu.h>
#include <geometry_msgs/msg/twist.h>
#include <std_srvs/srv/set_bool.h>

#include "config.h"
#include "motor_driver.h"
#include "imu_driver.h"
#include "arm_controller.h"

// Define global variables declared in headers
float target_linear_x = 0.0f;
float target_angular_z = 0.0f;
unsigned long last_cmd_time = 0;
MPU6050 mpu(Wire);

// micro-ROS objects
rcl_publisher_t imu_publisher;
rcl_subscription_t cmd_vel_sub;
rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
rcl_timer_t imu_timer;
sensor_msgs__msg__Imu imu_msg;
geometry_msgs__msg__Twist cmd_vel_msg;
rcl_service_t grip_service;
std_srvs__srv__SetBool_Request req;
std_srvs__srv__SetBool_Response resp;

// ------------------------------------------------------------------
void cmd_vel_callback(const void *msgin) {
  const geometry_msgs__msg__Twist *msg = (const geometry_msgs__msg__Twist *)msgin;
  target_linear_x = msg->linear.x;
  target_angular_z = msg->angular.z;
  last_cmd_time = millis();
}

void imu_timer_callback(rcl_timer_t *timer, int64_t last_call_time) {
  (void) last_call_time;
  update_imu();

  float roll  = mpu.getAngleX() * DEG_TO_RAD;
  float pitch = mpu.getAngleY() * DEG_TO_RAD;
  float yaw   = mpu.getAngleZ() * DEG_TO_RAD;
  euler_to_quat(roll, pitch, yaw, imu_msg.orientation.w_array);

  imu_msg.angular_velocity.x = mpu.getGyroX() * DEG_TO_RAD;
  imu_msg.angular_velocity.y = mpu.getGyroY() * DEG_TO_RAD;
  imu_msg.angular_velocity.z = mpu.getGyroZ() * DEG_TO_RAD;

  imu_msg.linear_acceleration.x = mpu.getAccX() * 9.80665f;
  imu_msg.linear_acceleration.y = mpu.getAccY() * 9.80665f;
  imu_msg.linear_acceleration.z = mpu.getAccZ() * 9.80665f;

  // Set covariance to unknown (-1)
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

// ------------------------------------------------------------------
void grip_service_callback(const void *req_in, void *resp_in) {
    const std_srvs__srv__SetBool_Request *req = (const std_srvs__srv__SetBool_Request *)req_in;
    std_srvs__srv__SetBool_Response *resp = (std_srvs__srv__SetBool_Response *)resp_in;
    bool grip = req->data;
    arm_trigger_grip(grip);
    resp->success = true;
    resp->message.data = (char*)"Command accepted";
    resp->message.size = strlen(resp->message.data);
    resp->message.capacity = resp->message.size + 1;
}

// ------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(1000);

  // Wi-Fi
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\nWiFi connected, IP: " + WiFi.localIP().toString());

  // Motors
  pinMode(MOTOR_L_IN1, OUTPUT); pinMode(MOTOR_L_IN2, OUTPUT); pinMode(MOTOR_L_EN, OUTPUT);
  pinMode(MOTOR_R_IN1, OUTPUT); pinMode(MOTOR_R_IN2, OUTPUT); pinMode(MOTOR_R_EN, OUTPUT);
  stop_motors();

  // IMU
  if (!init_imu()) {
    Serial.println("MPU6050 connection failed");
    while (1);
  }
  Serial.println("MPU6050 ready.");

  // micro-ROS
  IPAddress agent_ip(192, 168, 1, AGENT_IP);
  set_microros_wifi_transports(WIFI_SSID, WIFI_PASSWORD, agent_ip, AGENT_PORT);
  delay(2000);

  allocator = rcl_get_default_allocator();
  rclc_support_init(&support, 0, NULL, &allocator);
  rclc_node_init_default(&node, "esp32_differential_robot", "", &support);

  rclc_publisher_init_default(
    &imu_publisher,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu),
    "imu/data_raw");

  rclc_subscription_init_default(
    &cmd_vel_sub,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
    "cmd_vel");

  rclc_executor_init(&executor, &support.context, 3, &allocator);
  rclc_executor_add_subscription(
    &executor, &cmd_vel_sub, &cmd_vel_msg, &cmd_vel_callback, ON_NEW_DATA);

  rclc_timer_init_default(
    &imu_timer,
    &support,
    RCL_MS_TO_NS(20),
    imu_timer_callback);
  rclc_executor_add_timer(&executor, &imu_timer);

  imu_msg.header.frame_id.data = (char*)"imu_link";
  imu_msg.header.frame_id.size = strlen("imu_link");
  imu_msg.header.frame_id.capacity = 20;

  arm_init();
  rclc_service_init_default(
      &grip_service,
      &node,
      ROSIDL_GET_SRV_TYPE_SUPPORT(std_srvs, srv, SetBool),
      "/spirob/grip");
  rclc_executor_add_service(
      &executor,
      &grip_service,
      &req,
      &resp,
      grip_service_callback);
  Serial.println("micro-ROS node ready.");
}

void loop() {
  apply_cmd_vel();
  rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));
  arm_update();
}
