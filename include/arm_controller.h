#ifndef ARM_CONTROLLER_H
#define ARM_CONTROLLER_H

#include <Arduino.h>
#include <Servo.h>
#include <Stepper.h>
#include "config.h"

// Stepper motor objects (two cables)
extern Stepper stepper_left;
extern Stepper stepper_right;
extern Servo base_servo;

// State machine
enum ArmState {
    ARM_IDLE,
    GRIPPING,
    GRIPPED,
    UNGRIPPING
};

extern ArmState arm_state;
extern bool grip_requested;    // true = grip, false = ungrip
extern bool arm_busy;

// Functions
void arm_init();
void arm_update();
void arm_trigger_grip(bool grip);

#endif
