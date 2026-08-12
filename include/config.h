#pragma once
// =============================================================
//  config.h  —  Edit this file to match YOUR hardware
//  (No-encoder / open-loop version)
// =============================================================

// ── WiFi ──────────────────────────────────────────────────────
#define WIFI_SSID        "D-Link"
#define WIFI_PASSWORD    "12345678"

// micro-ROS agent runs on your laptop
#define AGENT_IP         "192.168.1.100"   // your laptop IP
#define AGENT_PORT       8888

// ── Robot physical parameters ─────────────────────────────────
#define WHEEL_RADIUS_M      0.050f   // metres
#define WHEEL_SEPARATION_M  0.270f   // centre-to-centre, metres

// ── Open-loop calibration ─────────────────────────────────────
// Maximum wheel speed your motors can do at full PWM (255).
// Measure this: put robot on blocks, command full speed, count
// wheel rotations for 5 seconds → (rotations * 2π) / 5 = MAX_VEL
#define MAX_VEL_RAD_S   12.0f    // rad/s at duty cycle 255

// Minimum PWM duty needed to overcome static friction (0-255)
// Increase if motors don't spin at very low commands
#define MIN_DUTY_DEADBAND  30

// ── Motor driver pins (L298N / L293D or similar H-bridge) ─────
//    Left motor
#define MOTOR_L_IN1   25
#define MOTOR_L_IN2   26
#define MOTOR_L_ENA   27    // PWM enable

//    Right motor
#define MOTOR_R_IN3   32
#define MOTOR_R_IN4   33
#define MOTOR_R_ENB   14    // PWM enable

//    PWM settings
#define PWM_FREQ       20000   // Hz  (above hearing range)
#define PWM_RESOLUTION     8   // bits → 0-255
#define PWM_CHANNEL_L      0
#define PWM_CHANNEL_R      1

// ── IMU (MPU6050 over I2C) ────────────────────────────────────
#define IMU_SDA   21
#define IMU_SCL   22
#define IMU_ADDR  0x69   // 0x68 if AD0 low, 0x69 if AD0 high

// ── Rates ─────────────────────────────────────────────────────
#define CONTROL_HZ     50    // main loop rate
#define IMU_PUB_HZ     50
#define CMD_TIMEOUT_MS 500   // stop motors if no cmd received

// ── Joint names (must match URDF / ros2_control YAML) ─────────
#define JOINT_LEFT  "left_wheel_joint"
#define JOINT_RIGHT "right_wheel_joint"

// ── Frame IDs ────────────────────────────────────────────────
#define FRAME_BASE  "base_link"
#define FRAME_IMU   "imu_link"
