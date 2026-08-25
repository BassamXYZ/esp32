#include "arm_controller.h"
#include <Arduino.h>

// Pin definitions from config.h
Stepper stepper_left(STEPPER_LEFT_STEPS, STEPPER_LEFT_PIN1, STEPPER_LEFT_PIN2,
                     STEPPER_LEFT_PIN3, STEPPER_LEFT_PIN4);
Stepper stepper_right(STEPPER_RIGHT_STEPS, STEPPER_RIGHT_PIN1, STEPPER_RIGHT_PIN2,
                      STEPPER_RIGHT_PIN3, STEPPER_RIGHT_PIN4);
Servo base_servo;

ArmState arm_state = ARM_IDLE;
bool grip_requested = false;
bool arm_busy = false;

// Time‑based step control
unsigned long last_step_time = 0;
int step_delay = 2;          // ms between steps (speed)
int left_target = 0;         // absolute step position
int right_target = 0;
int left_current = 0;
int right_current = 0;

// Sequence parameters (tune these)
const int PACK_STEPS = 200;     // left stepper steps to curl
const int REACH_STEPS = 300;    // right stepper steps to uncurl
const int WRAP_STEPS = 50;      // left release steps after contact
const int GRASP_STEPS = 80;     // right extra steps to secure

void arm_init() {
    // Set stepper speed (RPM)
    stepper_left.setSpeed(15);   // adjust as needed
    stepper_right.setSpeed(15);
    // Attach servo
    base_servo.attach(BASE_SERVO_PIN);
    base_servo.write(BASE_ANGLE_REST);
    // Initial positions
    left_current = 0;
    right_current = 0;
    stepper_left.step(0);
    stepper_right.step(0);
}

// Helper: move stepper to target without blocking
bool move_stepper_nonblock(Stepper &stepper, int &current, int target, int &delay_counter) {
    if (current == target) return true;
    if (millis() - last_step_time >= step_delay) {
        int dir = (target > current) ? 1 : -1;
        stepper.step(dir);
        current += dir;
        last_step_time = millis();
    }
    return false;
}

void arm_update() {
    if (arm_state == ARM_IDLE) {
        // Check for new request
        if (grip_requested) {
            arm_state = GRIPPING;
            grip_requested = false;
            arm_busy = true;
            // Start grip sequence
            // 1. Rotate base to 90°
            base_servo.write(BASE_ANGLE_GRIP);
            delay(500); // allow servo to move
            // 2. Pack: move left stepper forward (positive direction)
            left_target = PACK_STEPS;
            // 3. Reach will follow after pack completes
        }
    }
    else if (arm_state == GRIPPING) {
        // Phase 1: Pack (move left)
        if (left_current != left_target) {
            if (move_stepper_nonblock(stepper_left, left_current, left_target, step_delay)) {
                // Pack done, start reach
                right_target = REACH_STEPS;
            }
        }
        // Phase 2: Reach (move right, left holds)
        else if (right_current != right_target) {
            if (move_stepper_nonblock(stepper_right, right_current, right_target, step_delay)) {
                // Reach done, start wrap (release left slightly)
                left_target = PACK_STEPS - WRAP_STEPS;
            }
        }
        // Phase 3: Wrap (move left back a bit)
        else if (left_current != left_target) {
            if (move_stepper_nonblock(stepper_left, left_current, left_target, step_delay)) {
                // Wrap done, start grasp (extra right)
                right_target = REACH_STEPS + GRASP_STEPS;
            }
        }
        // Phase 4: Grasp (move right extra)
        else if (right_current != right_target) {
            if (move_stepper_nonblock(stepper_right, right_current, right_target, step_delay)) {
                // Grip complete
                arm_state = GRIPPED;
                arm_busy = false;
            }
        }
        else {
            // Should not happen, but guard
            arm_state = GRIPPED;
            arm_busy = false;
        }
    }
    else if (arm_state == GRIPPED) {
        // Hold until ungrip requested
        if (grip_requested) {
            // Ungrip requested (grip_requested == false? we interpret: if false, ungrip)
            // We'll use grip_requested flag: true = grip, false = ungrip.
            // We'll handle ungrip in IDLE state? Better: when grip_requested becomes false.
        }
        // We'll check in loop for ungrip request separately.
    }
    else if (arm_state == UNGRIPPING) {
        // Reverse sequence:
        // 1. Release right (move back to REACH_STEPS)
        if (right_current != REACH_STEPS) {
            right_target = REACH_STEPS;
            if (move_stepper_nonblock(stepper_right, right_current, right_target, step_delay)) {
                // Done release right
            }
        }
        // 2. Release left (move back to 0)
        else if (left_current != 0) {
            left_target = 0;
            if (move_stepper_nonblock(stepper_left, left_current, left_target, step_delay)) {
                // Done release left
            }
        }
        // 3. Rotate base back
        else {
            base_servo.write(BASE_ANGLE_REST);
            arm_state = ARM_IDLE;
            arm_busy = false;
            grip_requested = false; // clear
        }
    }
}

void arm_trigger_grip(bool grip) {
    if (arm_busy) return; // ignore if busy
    if (grip) {
        // Only if currently idle
        if (arm_state == ARM_IDLE) {
            grip_requested = true;
        }
    } else {
        // Ungrip
        if (arm_state == GRIPPED) {
            arm_state = UNGRIPPING;
            arm_busy = true;
        }
    }
}
