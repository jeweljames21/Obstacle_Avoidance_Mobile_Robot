#ifndef SERVO_CONTROL_H
#define SERVO_CONTROL_H

#include <Arduino.h>

// Initialize servo
void servoInit();

// Move servo to a specific angle
void servoSetAngle(int angle);

// Position controls
void servoCenter();
void servoLeft();
void servoRight();

#endif
