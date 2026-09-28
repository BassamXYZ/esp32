#ifndef MOTOR_DRIVER_H
#define MOTOR_DRIVER_H

#include <Arduino.h>
#include "config.h"

// تعريف الحد الأدنى المطلوب (يمكن وضعه في config.h)
#ifndef PWM_DEADBAND
#define PWM_DEADBAND 170   // مثلاً 100 من 255
#endif

extern float target_linear_x;
extern float target_angular_z;
extern unsigned long last_cmd_time;

void set_motor(int in1, int in2, int en, float speed);
void stop_motors();
void apply_cmd_vel();

inline void set_motor(int in1, int in2, int en, float speed) {
  bool forward = (speed >= 0);
  int pwm_val = constrain(abs(speed) * PWM_MAX, 0, PWM_MAX);
  
  // رفع القيمة إلى الحد الأدنى إذا كانت موجبة وأقل من الحد
  if (pwm_val > 0 && pwm_val < PWM_DEADBAND) {
    pwm_val = PWM_DEADBAND;
  }
  
  digitalWrite(in1, forward ? HIGH : LOW);
  digitalWrite(in2, forward ? LOW : HIGH);
  analogWrite(en, pwm_val);
}

inline void stop_motors() {
  set_motor(MOTOR_L_IN1, MOTOR_L_IN2, MOTOR_L_EN, 0);
  set_motor(MOTOR_R_IN1, MOTOR_R_IN2, MOTOR_R_EN, 0);
}

inline void apply_cmd_vel() {
  if (millis() - last_cmd_time > 1000) {
    target_linear_x = 0.0f;
    target_angular_z = 0.0f;
  }
  
  float left_speed = target_linear_x - target_angular_z * WHEEL_SEPARATION_M / 2.0f;
  float right_speed = target_linear_x + target_angular_z * WHEEL_SEPARATION_M / 2.0f;
  
  // تطبيق معاملات التصحيح
  left_speed *= MOTOR_LEFT_CORRECTION;
  right_speed *= MOTOR_RIGHT_CORRECTION;
  
  left_speed = constrain(left_speed / MAX_VEL_M, -1.0f, 1.0f);
  right_speed = constrain(right_speed / MAX_VEL_M, -1.0f, 1.0f);
  
  set_motor(MOTOR_L_IN1, MOTOR_L_IN2, MOTOR_L_EN, left_speed);
  set_motor(MOTOR_R_IN1, MOTOR_R_IN2, MOTOR_R_EN, right_speed);
}

#endif
