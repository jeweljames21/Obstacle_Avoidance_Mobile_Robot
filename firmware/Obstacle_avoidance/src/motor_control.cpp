#include "motor_control.h"

#include "config.h"
#include "pins.h"


// ==========================================
// MOTOR DIRECTION CONFIGURATION
// ==========================================

// Change to true if a motor rotates backwards
// when given a forward command.

static const bool LEFT_MOTOR_INVERTED = false;
static const bool RIGHT_MOTOR_INVERTED = false;


// ==========================================
// INDIVIDUAL MOTOR CONTROL
// ==========================================

static void setSingleMotor(
    int in1,
    int in2,
    int enablePin,
    int speed,
    bool inverted
)
{
    // Restrict speed
    speed = constrain(speed, -255, 255);

    // Correct motor orientation
    if (inverted)
    {
        speed = -speed;
    }

    // Forward
    if (speed > 0)
    {
        digitalWrite(in1, HIGH);
        digitalWrite(in2, LOW);

        analogWrite(enablePin, speed);
    }

    // Reverse
    else if (speed < 0)
    {
        digitalWrite(in1, LOW);
        digitalWrite(in2, HIGH);

        analogWrite(enablePin, -speed);
    }

    // Stop
    else
    {
        analogWrite(enablePin, 0);

        digitalWrite(in1, LOW);
        digitalWrite(in2, LOW);
    }
}


// ==========================================
// INITIALIZE MOTOR DRIVER
// ==========================================

void motorInit()
{
    pinMode(LEFT_IN1, OUTPUT);
    pinMode(LEFT_IN2, OUTPUT);

    pinMode(RIGHT_IN1, OUTPUT);
    pinMode(RIGHT_IN2, OUTPUT);

    pinMode(LEFT_ENA, OUTPUT);
    pinMode(RIGHT_ENB, OUTPUT);

    // Ensure motors remain stopped at startup

    motorStop();
}


// ==========================================
// DIFFERENTIAL DRIVE CONTROL
// ==========================================

void motorSetSpeeds(int leftSpeed, int rightSpeed)
{
    setSingleMotor(
        LEFT_IN1,
        LEFT_IN2,
        LEFT_ENA,
        leftSpeed,
        LEFT_MOTOR_INVERTED
    );

    setSingleMotor(
        RIGHT_IN1,
        RIGHT_IN2,
        RIGHT_ENB,
        rightSpeed,
        RIGHT_MOTOR_INVERTED
    );
}


// ==========================================
// FORWARD MOVEMENT
// ==========================================

void motorForward(int speed)
{
    motorSetSpeeds(speed, speed);
}


// ==========================================
// BACKWARD MOVEMENT
// ==========================================

void motorBackward(int speed)
{
    motorSetSpeeds(-speed, -speed);
}


// ==========================================
// LEFT TURN
// ==========================================

void motorTurnLeft(int speed)
{
    motorSetSpeeds(-speed, speed);
}


// ==========================================
// RIGHT TURN
// ==========================================

void motorTurnRight(int speed)
{
    motorSetSpeeds(speed, -speed);
}


// ==========================================
// STOP MOTORS
// ==========================================

void motorStop()
{
    analogWrite(LEFT_ENA, 0);
    analogWrite(RIGHT_ENB, 0);

    digitalWrite(LEFT_IN1, LOW);
    digitalWrite(LEFT_IN2, LOW);

    digitalWrite(RIGHT_IN1, LOW);
    digitalWrite(RIGHT_IN2, LOW);
}
