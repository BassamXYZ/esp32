#ifndef IMU_DRIVER_H
#define IMU_DRIVER_H

#include <Wire.h>
#include <MPU6050_light.h>

extern MPU6050 mpu;

bool init_imu();
void update_imu();
void euler_to_quat(float roll, float pitch, float yaw, float *q);

// Inline implementations
inline bool init_imu() {
  Wire.begin(IMU_SDA, IMU_SCL);
  byte status = mpu.begin();
  if (status != 0) return false;
  delay(2000);
  mpu.calcOffsets(true, true);
  return true;
}

inline void update_imu() {
  mpu.update();
}

inline void euler_to_quat(float roll, float pitch, float yaw, float *q) {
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

#endif
