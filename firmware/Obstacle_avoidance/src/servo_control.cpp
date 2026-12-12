#include "servo_control.h"

#include "config.h"
#include "pins.h"

#include <ESP32Servo.h>


// ==========================================
// SERVO OBJECT
// ==========================================

static Servo scanner;


// ==========================================
// SERVO INITIALIZATION
// ==========================================

void servoInit()
{
    // Allocate ESP32 PWM timer
    ESP32PWM::allocateTimer(0);

    // Configure servo frequency
    scanner.setPeriodHertz(50);

    // Attach servo to ESP32 GPIO
    scanner.attach(
        SERVO_PIN,
        500,
        2400
    );

    // Set initial position
    servoCenter();

    delay(SERVO_SCAN_DELAY);
}


// ==========================================
// MOVE SERVO TO SPECIFIC ANGLE
// ==========================================

void servoSetAngle(int angle)
{
    // Restrict angle to valid range
    angle = constrain(angle, 0, 180);

    scanner.write(angle);
}


// ==========================================
// CENTER POSITION
// ==========================================

void servoCenter()
{
    servoSetAngle(SERVO_CENTER);
}


// ==========================================
// LEFT POSITION
// ==========================================

void servoLeft()
{
    servoSetAngle(SERVO_LEFT);
}


// ==========================================
// RIGHT POSITION
// ==========================================

void servoRight()
{
    servoSetAngle(SERVO_RIGHT);
}
