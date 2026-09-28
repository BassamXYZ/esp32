#include "arm_controller.h"
#include <Arduino.h>

Stepper stepper_left(STEPPER_LEFT_STEPS, STEPPER_LEFT_PIN1, STEPPER_LEFT_PIN3,
                     STEPPER_LEFT_PIN2, STEPPER_LEFT_PIN4);
Stepper stepper_right(STEPPER_RIGHT_STEPS, STEPPER_RIGHT_PIN1, STEPPER_RIGHT_PIN3,
                      STEPPER_RIGHT_PIN2, STEPPER_RIGHT_PIN4);
Servo base_servo;

ArmState arm_state = ARM_IDLE;
bool grip_requested = false;
bool arm_busy = false;

unsigned long last_step_left = 0;
unsigned long last_step_right = 0;
int step_delay = 3;

int left_target = 0, right_target = 0;
int left_current = 0, right_current = 0;

const int REV_STEPS = STEPPER_LEFT_STEPS;
const int PACK_STEPS = 2 * REV_STEPS;
const int REACH_STEPS = 3 * REV_STEPS;
const int WRAP_STEPS = (int)(0.5 * REV_STEPS);
const int GRASP_STEPS = (int)(0.8 * REV_STEPS);

// متغيرات لإدارة مراحل الإمساك والتحرير
static int grip_stage = 0;      // 0: move servo to 0, 1: unpack, 2: wrap, 3: grasp
static int ungrip_stage = 0;    // 0: move servo to 0, 1: release, 2: repack, 3: move servo to 90
static unsigned long stage_start_time = 0;
static const unsigned long SERVO_DELAY_MS = 200;  // وقت انتظار وصول السيرفو

bool move_stepper_nonblock(Stepper &stepper, int &current, int target, unsigned long &last_time) {
    if (current == target) return true;
    if (millis() - last_time >= step_delay) {
        int dir = (target > current) ? 1 : -1;
        stepper.step(dir);
        current += dir;
        last_time = millis();
    }
    return false;
}

void arm_init() {
    base_servo.attach(BASE_SERVO_PIN);
    base_servo.write(BASE_ANGLE_GRIP);  // 90° – الوضع الابتدائي

    stepper_left.setSpeed(16);
    stepper_right.setSpeed(16);

    left_current = PACK_STEPS;
    right_current = 0;
    left_target = PACK_STEPS;
    right_target = 0;
    last_step_left = 0;
    last_step_right = 0;

    // تأكد من أن الستيبرات في الوضع المطلوب (قد يكونان بالفعل هناك)
    while (left_current != left_target || right_current != right_target) {
        move_stepper_nonblock(stepper_left, left_current, left_target, last_step_left);
        move_stepper_nonblock(stepper_right, right_current, right_target, last_step_right);
        delay(1);
    }

    // تهيئة متغيرات المراحل
    grip_stage = 0;
    ungrip_stage = 0;
    stage_start_time = millis();
}

void arm_update() {
    // إذا كنا في فترة انتظار السيرفو، نمنع أي حركة للستيبرات
    if (millis() - stage_start_time < SERVO_DELAY_MS) {
        return;
    }

    if (arm_state == ARM_IDLE) {
        if (grip_requested) {
            arm_state = GRIPPING;
            grip_requested = false;
            arm_busy = true;
            grip_stage = 0;
            // المرحلة 0: تحريك السيرفو إلى 0°
            base_servo.write(0);
            stage_start_time = millis();  // بدء تأخير السيرفو
        }
    }
    else if (arm_state == GRIPPING) {
        switch (grip_stage) {
            case 0:
                // ننتظر حتى انتهاء تأخير السيرفو (تم التحقق في بداية الدالة)
                // بعد التأخير، ننتقل للمرحلة التالية
                grip_stage = 1;
                right_target = REACH_STEPS;
                stage_start_time = millis();  // لا حاجة لتأخير إضافي
                break;

            case 1: // Unpack
                if (right_current != REACH_STEPS) {
                    move_stepper_nonblock(stepper_right, right_current, right_target, last_step_right);
                } else {
                    grip_stage = 2;
                    left_target = PACK_STEPS - WRAP_STEPS;
                }
                break;

            case 2: // Wrap
                if (left_current != left_target) {
                    move_stepper_nonblock(stepper_left, left_current, left_target, last_step_left);
                } else {
                    grip_stage = 3;
                    right_target = REACH_STEPS + GRASP_STEPS;
                }
                break;

            case 3: // Grasp
                if (right_current != right_target) {
                    move_stepper_nonblock(stepper_right, right_current, right_target, last_step_right);
                } else {
                    // انتهى الإمساك، نحرك السيرفو إلى 90° وننتقل إلى GRIPPED
                    base_servo.write(90);
                    stage_start_time = millis();  // تأخير اختياري، لكن نضعه لضمان وصول السيرفو قبل أي أمر لاحق
                    arm_state = GRIPPED;
                    arm_busy = false;
                    grip_stage = 0;
                    // ننتظر حتى ينتهي تأخير السيرفو قبل قبول أي أمر جديد
                    // لكن يمكننا قبول أوامر ungrip فوراً بعد انتهاء التأخير
                }
                break;
        }
    }
    else if (arm_state == UNGRIPPING) {
        switch (ungrip_stage) {
            case 0: // تحريك السيرفو إلى 0°
                // تم بالفعل كتابة القيمة عند بدء ungrip، لكن نعيد التأكيد
                base_servo.write(0);
                stage_start_time = millis();
                ungrip_stage = 1;
                break;

            case 1: // Release
                if (right_current != REACH_STEPS) {
                    right_target = REACH_STEPS;
                    move_stepper_nonblock(stepper_right, right_current, right_target, last_step_right);
                } else {
                    ungrip_stage = 2;
                    left_target = PACK_STEPS;
                }
                break;

            case 2: // Repack
                if (left_current != PACK_STEPS) {
                    move_stepper_nonblock(stepper_left, left_current, left_target, last_step_left);
                } else {
                    // انتهى التحرير، نحرك السيرفو إلى 90° ونعود إلى IDLE
                    base_servo.write(90);
                    stage_start_time = millis();
                    arm_state = ARM_IDLE;
                    arm_busy = false;
                    grip_requested = false;
                    ungrip_stage = 0;
                }
                break;
        }
    }
}

void arm_trigger_grip(bool grip) {
    if (arm_busy) return;
    if (grip) {
        if (arm_state == ARM_IDLE) {
            grip_requested = true;
        }
    } else {
        if (arm_state == GRIPPED) {
            arm_state = UNGRIPPING;
            arm_busy = true;
            ungrip_stage = 0;
            // بدأنا بتحريك السيرفو إلى 0؛ سيتم تنفيذ الكتابة في المرحلة 0 من ungrip
        }
    }
}
