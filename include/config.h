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

// SpiRob Arm
#define BASE_SERVO_PIN      15      // Servo signal pin
#define BASE_ANGLE_REST     0       // degrees
#define BASE_ANGLE_GRIP     90      // degrees

// Stepper motors (28BYJ-48 with ULN2003)
// Left cable stepper
#define STEPPER_LEFT_PIN1   16
#define STEPPER_LEFT_PIN2   17
#define STEPPER_LEFT_PIN3   18
#define STEPPER_LEFT_PIN4   19
#define STEPPER_LEFT_STEPS  2048    // steps per revolution for 28BYJ-48

// Right cable stepper
#define STEPPER_RIGHT_PIN1  22
#define STEPPER_RIGHT_PIN2  23
#define STEPPER_RIGHT_PIN3  5
#define STEPPER_RIGHT_PIN4  4
#define STEPPER_RIGHT_STEPS 2048

#endif
