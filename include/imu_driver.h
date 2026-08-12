#pragma once

#include <Arduino.h>
#include <Wire.h>
#include <MPU9250.h>
#include "config.h"

constexpr float PI_F = 3.14159265358979323846f;
constexpr float DEG2RAD_F = PI_F / 180.0f;

struct ImuData {
    float ax, ay, az;
    float gx, gy, gz;
    float mx, my, mz;
    float temp;
    bool  mag_valid;
};

class ImuDriver {
public:
    ImuDriver() : _ready(false), _hasMag(false) {}

    bool begin() {
        Wire.begin(IMU_SDA, IMU_SCL);
        if (!_mpu.setup(IMU_ADDR)) return false;
        _hasMag = false;
        _ready = true;
        return true;
    }

    void calibrate() {
        if (!_ready) return;
        Serial.println("[IMU] Calibrating gyro+accel — keep robot still…");
        _mpu.calibrateAccelGyro();
        Serial.println("[IMU] Calibration done ✓");
    }

    bool read(ImuData& out) {
        if (!_ready || !_mpu.update()) return false;
        out.ax = _mpu.getAccX() * 9.80665f;
        out.ay = _mpu.getAccY() * 9.80665f;
        out.az = _mpu.getAccZ() * 9.80665f;
        out.gx = _mpu.getGyroX() * DEG2RAD_F;
        out.gy = _mpu.getGyroY() * DEG2RAD_F;
        out.gz = _mpu.getGyroZ() * DEG2RAD_F;
        out.mag_valid = false;
        out.mx = out.my = out.mz = 0.0f;
        out.temp = _mpu.getTemperature();
        return true;
    }

    bool isReady() const { return _ready; }
    bool hasMag()  const { return _hasMag; }

private:
    MPU9250 _mpu;
    bool _ready;
    bool _hasMag;
};
