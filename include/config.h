#ifndef CONFIG_H
#define CONFIG_H

// Wi-Fi & micro-ROS
#define WIFI_SSID       "D-Link"
#define WIFI_PASSWORD   "12345678"
#define AGENT_IP        10  // last octet of agent IP, e.g. 10 for 192.168.1.10
#define AGENT_PORT      8888

// Motor pins (ESP32)
#define MOTOR_L_IN1     12
#define MOTOR_L_IN2     13
#define MOTOR_L_EN      14
#define MOTOR_R_IN1     26
#define MOTOR_R_IN2     27
#define MOTOR_R_EN      25

// Motor & kinematic limits
#define PWM_MAX             255
#define MAX_VEL_M           0.5f     // m/s max linear speed
#define WHEEL_RADIUS_M      0.032f
#define WHEEL_SEPARATION_M  0.150f

#define MAX_VEL_RAD_S   10.0f
#define MIN_DUTY_DEADBAND  50

// IMU (MPU6050 over I2C)
#define IMU_SDA   21
#define IMU_SCL   22
#define IMU_ADDR  0x69

#endif
