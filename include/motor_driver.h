#pragma once
// =============================================================
//  motor_driver.h  —  H-bridge driver, open-loop velocity map
//
//  Without encoders we cannot close the velocity loop.
//  Strategy:
//    duty = (target_rad_s / MAX_VEL_RAD_S) * 255
//  with a deadband to overcome static friction.
// =============================================================
#include <Arduino.h>
#include "config.h"

class MotorDriver {
public:
    MotorDriver(uint8_t in1, uint8_t in2, uint8_t en,
                uint8_t pwmChannel, bool invert = false)
        : _in1(in1), _in2(in2), _en(en),
          _ch(pwmChannel), _invert(invert) {}

    void begin() {
        pinMode(_in1, OUTPUT);
        pinMode(_in2, OUTPUT);
        ledcSetup(_ch, PWM_FREQ, PWM_RESOLUTION);
        ledcAttachPin(_en, _ch);
        stop();
    }

    // Set velocity in rad/s — maps linearly to PWM duty cycle
    void setVelocity(float radPerSec) {
        if (_invert) radPerSec = -radPerSec;

        if (fabsf(radPerSec) < 0.01f) {
            stop();
            return;
        }

        // Linear map: rad/s → duty (0-255)
        float ratio = radPerSec / MAX_VEL_RAD_S;
        ratio = constrain(ratio, -1.0f, 1.0f);
        int16_t duty = (int16_t)(fabsf(ratio) * 255.0f);

        // Apply deadband so motor actually moves at low speeds
        if (duty > 0 && duty < MIN_DUTY_DEADBAND) {
            duty = MIN_DUTY_DEADBAND;
        }

        if (radPerSec > 0) {
            digitalWrite(_in1, HIGH);
            digitalWrite(_in2, LOW);
        } else {
            digitalWrite(_in1, LOW);
            digitalWrite(_in2, HIGH);
        }
        ledcWrite(_ch, (uint8_t)duty);
    }

    void stop() {
        digitalWrite(_in1, LOW);
        digitalWrite(_in2, LOW);
        ledcWrite(_ch, 0);
    }

private:
    uint8_t _in1, _in2, _en, _ch;
    bool    _invert;
};
