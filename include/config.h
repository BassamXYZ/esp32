#ifndef CONFIG_H
#define CONFIG_H

// Wi-Fi & micro-ROS
#define WIFI_SSID       "HUAWEI nova lite 3+"
#define WIFI_PASSWORD   "bassam1233"
#define AGENT_IP        254  // last octet of agent IP, e.g. 10 for 192.168.43.254
#define AGENT_PORT      8888

// Motor pins (ESP32)
#define MOTOR_L_IN1     32
#define MOTOR_L_IN2     33
#define MOTOR_L_EN      25
#define MOTOR_R_IN1     26
#define MOTOR_R_IN2     27
#define MOTOR_R_EN      14

// Motor & kinematic limits
#define PWM_MAX             255
#define MAX_VEL_M           0.6f     // m/s max linear speed
#define WHEEL_RADIUS_M      0.033f
#define WHEEL_SEPARATION_M  0.150f

// معاملات تصحيح سرعة المحركات (تتراوح بين 0 و 1)
#define MOTOR_LEFT_CORRECTION  0.85f   // مثلاً: المحرك الأيسر أسرع، نخفضه
#define MOTOR_RIGHT_CORRECTION 1.0f    // المحرك الأيمن مرجع

#define MAX_VEL_RAD_S   10.0f
#define MIN_DUTY_DEADBAND  50

// IMU (MPU6050 over I2C)
#define IMU_SDA   21
#define IMU_SCL   22
#define IMU_ADDR  0x69

// SpiRob Arm
#define BASE_SERVO_PIN      23      // Servo signal pin
#define BASE_ANGLE_REST     0       // degrees
#define BASE_ANGLE_GRIP     90      // degrees

// Stepper motors (28BYJ-48 with ULN2003)
// Left cable stepper
#define STEPPER_LEFT_PIN1   12
#define STEPPER_LEFT_PIN2   13
#define STEPPER_LEFT_PIN3   19
#define STEPPER_LEFT_PIN4   18
#define STEPPER_LEFT_STEPS  2048    // steps per revolution for 28BYJ-48

// Right cable stepper
#define STEPPER_RIGHT_PIN1  17
#define STEPPER_RIGHT_PIN2  16
#define STEPPER_RIGHT_PIN3  4
#define STEPPER_RIGHT_PIN4  2
#define STEPPER_RIGHT_STEPS 2048

#endif
