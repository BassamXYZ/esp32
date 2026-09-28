#ifndef IMU_DRIVER_H
#define IMU_DRIVER_H

#include <Wire.h>
#include <MPU6050_light.h>
#include <sensor_msgs/msg/imu.h>

extern MPU6050 mpu;

bool init_imu();
void update_imu();
void fill_imu_message(sensor_msgs__msg__Imu &imu_msg);

inline bool init_imu() {
  Wire.begin(IMU_SDA, IMU_SCL);
  byte status = mpu.begin();
  if (status != 0) return false;
  
  delay(1000);
  // Keep robot completely stationary during startup calibration!
  mpu.calcOffsets(true, true);
  return true;
}

inline void update_imu() {
  mpu.update();
}

inline void euler_to_quat(float roll, float pitch, float yaw, geometry_msgs__msg__Quaternion &q) {
  float cy = cos(yaw * 0.5f);
  float sy = sin(yaw * 0.5f);
  float cp = cos(pitch * 0.5f);
  float sp = sin(pitch * 0.5f);
  float cr = cos(roll * 0.5f);
  float sr = sin(roll * 0.5f);

  q.w = cr * cp * cy + sr * sp * sy;
  q.x = sr * cp * cy - cr * sp * sy;
  q.y = cr * sp * cy + sr * cp * sy;
  q.z = cr * cp * sy - sr * sp * cy;
}

inline void fill_imu_message(sensor_msgs__msg__Imu &imu_msg) {
  update_imu();

  // 1. Convert Euler angles (Degrees) to Quaternion
  float roll  = mpu.getAngleX() * DEG_TO_RAD;
  float pitch = mpu.getAngleY() * DEG_TO_RAD;
  float yaw   = mpu.getAngleZ() * DEG_TO_RAD;
  euler_to_quat(roll, pitch, yaw, imu_msg.orientation);

  // 2. Angular Velocity (deg/s -> rad/s)
  imu_msg.angular_velocity.x = mpu.getGyroX() * DEG_TO_RAD;
  imu_msg.angular_velocity.y = mpu.getGyroY() * DEG_TO_RAD;
  imu_msg.angular_velocity.z = mpu.getGyroZ() * DEG_TO_RAD;

  // 3. Linear Acceleration (g -> m/s^2)
  imu_msg.linear_acceleration.x = mpu.getAccX() * 9.80665f;
  imu_msg.linear_acceleration.y = mpu.getAccY() * 9.80665f;
  imu_msg.linear_acceleration.z = mpu.getAccZ() * 9.80665f;

  // 4. Set valid Covariance Matrices for EKF (robot_localization)
  // Non-zero small values tell EKF that data IS valid and reliable.
  for (int i = 0; i < 9; i++) {
    imu_msg.orientation_covariance[i] = 0.0f;
    imu_msg.angular_velocity_covariance[i] = 0.0f;
    imu_msg.linear_acceleration_covariance[i] = 0.0f;
  }

  // Diagonal variance values (tune if needed)
  imu_msg.orientation_covariance[0] = 0.001f; // Roll
  imu_msg.orientation_covariance[4] = 0.001f; // Pitch
  imu_msg.orientation_covariance[8] = 0.005f; // Yaw

  imu_msg.angular_velocity_covariance[0] = 0.0025f;
  imu_msg.angular_velocity_covariance[4] = 0.0025f;
  imu_msg.angular_velocity_covariance[8] = 0.0025f;

  imu_msg.linear_acceleration_covariance[0] = 0.008f;
  imu_msg.linear_acceleration_covariance[4] = 0.008f;
  imu_msg.linear_acceleration_covariance[8] = 0.015f;
}

#endif
