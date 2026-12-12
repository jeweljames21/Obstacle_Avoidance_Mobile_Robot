#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include <Arduino.h>

// Initialize motor driver
void motorInit();

// Control individual motor speeds
// Range: -255 to +255
// Positive = Forward
// Negative = Reverse
// Zero = Stop

void motorSetSpeeds(int leftSpeed, int rightSpeed);

// Basic movement functions

void motorForward(int speed);
void motorBackward(int speed);

void motorTurnLeft(int speed);
void motorTurnRight(int speed);

// Stop both motors
void motorStop();

#endif
