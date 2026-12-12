#include "obstacle_avoidance.h"

#include "config.h"

#include "ultrasonic.h"
#include "mpu6050.h"
#include "servo_control.h"
#include "motor_control.h"

#include <Arduino.h>
#include <math.h>


// ==========================================
// ROBOT STATE VARIABLES
// ==========================================

static bool safetyStop = false;

static float currentDistanceCm = MAX_DISTANCE_CM;

static int32_t currentRobotStatus = ROBOT_IDLE;


// ==========================================
// SAFETY MONITORING
// ==========================================

static bool checkSafety()
{
    // Stop immediately if safety stop is latched

    if (safetyStop)
    {
        motorStop();
        return false;
    }

    // Update MPU6050 measurements

    mpu6050Update();

    // Check excessive roll or pitch

    if (mpu6050IsTilted())
    {
        motorStop();

        safetyStop = true;

        currentRobotStatus = ROBOT_TILT_STOP;

        Serial.println();
        Serial.println("==============================");
        Serial.println("SAFETY STOP!");
        Serial.println("Excessive robot tilt detected.");
        Serial.println("==============================");

        return false;
    }

    return true;
}


// ==========================================
// WAIT WHILE MONITORING MPU6050
// ==========================================

static bool waitWithIMU(unsigned long duration)
{
    unsigned long startTime = millis();

    while (millis() - startTime < duration)
    {
        if (!checkSafety())
        {
            return false;
        }

        delay(5);
    }

    return true;
}


// ==========================================
// SCAN LEFT
// ==========================================

static float scanLeft()
{
    servoLeft();

    if (!waitWithIMU(SERVO_SCAN_DELAY))
    {
        return 0.0f;
    }

    float distance = ultrasonicReadCm();

    return distance;
}


// ==========================================
// SCAN RIGHT
// ==========================================

static float scanRight()
{
    servoRight();

    if (!waitWithIMU(SERVO_SCAN_DELAY))
    {
        return 0.0f;
    }

    float distance = ultrasonicReadCm();

    return distance;
}


// ==========================================
// SCAN BOTH DIRECTIONS
// ==========================================

static bool scanBothSides(
    float &leftDistance,
    float &rightDistance
)
{
    currentRobotStatus = ROBOT_SCANNING;

    Serial.println();
    Serial.println("Scanning surroundings...");

    motorStop();

    // --------------------------------------
    // SCAN LEFT
    // --------------------------------------

    Serial.println("Scanning LEFT...");

    leftDistance = scanLeft();

    if (!checkSafety())
    {
        return false;
    }

    Serial.print("Left distance: ");

    Serial.print(leftDistance);

    Serial.println(" cm");


    // --------------------------------------
    // SCAN RIGHT
    // --------------------------------------

    Serial.println("Scanning RIGHT...");

    rightDistance = scanRight();

    if (!checkSafety())
    {
        return false;
    }

    Serial.print("Right distance: ");

    Serial.print(rightDistance);

    Serial.println(" cm");


    // --------------------------------------
    // RETURN SERVO TO CENTRE
    // --------------------------------------

    servoCenter();

    if (!waitWithIMU(SERVO_SCAN_DELAY))
    {
        return false;
    }

    return true;
}


// ==========================================
// REVERSE ROBOT
// ==========================================

static bool reverseRobot()
{
    Serial.println();
    Serial.println("Both sides blocked!");

    Serial.println("Reversing robot...");

    currentRobotStatus = ROBOT_REVERSING;

    // Move backward

    motorBackward(REVERSE_SPEED);

    // Monitor tilt during reversal

    bool safe = waitWithIMU(REVERSE_TIME);

    // Stop after reversing

    motorStop();

    if (!safe)
    {
        return false;
    }

    waitWithIMU(150);

    Serial.println("Reverse completed.");

    return !safetyStop;
}


// ==========================================
// GYROSCOPE CONTROLLED TURN
// ==========================================

static bool turnByAngle(
    bool turnLeft,
    float targetAngle
)
{
    if (safetyStop || targetAngle <= 0.0f)
    {
        motorStop();
        return false;
    }

    Serial.println();
    Serial.println("Starting turn...");

    Serial.print("Target angle: ");

    Serial.println(targetAngle);


    // --------------------------------------
    // RESET YAW REFERENCE
    // --------------------------------------

    mpu6050ResetYaw();


    // --------------------------------------
    // SET ROBOT STATE
    // --------------------------------------

    currentRobotStatus = turnLeft
        ? ROBOT_TURNING_LEFT
        : ROBOT_TURNING_RIGHT;


    // --------------------------------------
    // START TURNING
    // --------------------------------------

    if (turnLeft)
    {
        Serial.println("Turning LEFT...");

        motorTurnLeft(TURN_SPEED);
    }
    else
    {
        Serial.println("Turning RIGHT...");

        motorTurnRight(TURN_SPEED);
    }


    // --------------------------------------
    // MONITOR ROTATION
    // --------------------------------------

    unsigned long startTime = millis();

    while (millis() - startTime < 5000UL)
    {
        if (!checkSafety())
        {
            motorStop();
            return false;
        }

        float currentYaw = mpu6050GetYawDeg();

        bool angleReached = false;

        // Assumed MPU6050 orientation:
        // Left turn = positive yaw
        // Right turn = negative yaw

        if (turnLeft && currentYaw >= targetAngle)
        {
            angleReached = true;
        }

        if (!turnLeft && currentYaw <= -targetAngle)
        {
            angleReached = true;
        }

        if (angleReached)
        {
            Serial.println("Target angle reached.");

            motorStop();

            waitWithIMU(150);

            return !safetyStop;
        }

        delay(5);
    }


    // --------------------------------------
    // TURN TIMEOUT
    // --------------------------------------

    motorStop();

    currentRobotStatus = ROBOT_IDLE;

    Serial.println("WARNING: Turn timeout!");

    Serial.println("Robot stopped for safety.");

    return false;
}


// ==========================================
// OBSTACLE AVOIDANCE DECISION
// ==========================================

static void avoidObstacle()
{
    Serial.println();
    Serial.println("==============================");
    Serial.println("OBSTACLE DETECTED!");
    Serial.println("==============================");

    // Stop immediately

    motorStop();

    // --------------------------------------
    // SCAN BOTH SIDES
    // --------------------------------------

    float leftDistance = 0.0f;

    float rightDistance = 0.0f;

    if (!scanBothSides(
        leftDistance,
        rightDistance
    ))
    {
        motorStop();
        return;
    }


    // --------------------------------------
    // CHECK BOTH SIDES
    // --------------------------------------

    bool leftBlocked =
        leftDistance < SIDE_CLEARANCE_CM;

    bool rightBlocked =
        rightDistance < SIDE_CLEARANCE_CM;


    // --------------------------------------
    // BOTH SIDES BLOCKED
    // --------------------------------------

    bool reversed = false;

    if (leftBlocked && rightBlocked)
    {
        Serial.println();

        Serial.println("Both directions blocked.");

        // Reverse robot

        if (!reverseRobot())
        {
            motorStop();
            return;
        }

        reversed = true;

        // Scan again after reversing

        Serial.println();

        Serial.println("Rescanning after reversing...");

        if (!scanBothSides(
            leftDistance,
            rightDistance
        ))
        {
            motorStop();
            return;
        }

        // Check new clearances

        leftBlocked =
            leftDistance < SIDE_CLEARANCE_CM;

        rightBlocked =
            rightDistance < SIDE_CLEARANCE_CM;
    }


    // --------------------------------------
    // CHECK WHETHER A SAFE DIRECTION EXISTS
    // --------------------------------------

    if (leftBlocked && rightBlocked)
    {
        Serial.println();

        Serial.println("No clear direction found.");

        Serial.println("Robot remains stopped.");

        motorStop();

        currentRobotStatus = ROBOT_IDLE;

        return;
    }


    // --------------------------------------
    // SELECT SAFEST DIRECTION
    // --------------------------------------

    bool chooseLeft =
        leftDistance >= rightDistance;

    Serial.println();

    if (chooseLeft)
    {
        Serial.println("Selected direction: LEFT");
    }
    else
    {
        Serial.println("Selected direction: RIGHT");
    }


    // --------------------------------------
    // SELECT TURN ANGLE
    // --------------------------------------

    float targetAngle;

    if (reversed)
    {
        targetAngle = RECOVERY_TURN_ANGLE;
    }
    else
    {
        targetAngle = TURN_ANGLE;
    }


    // --------------------------------------
    // EXECUTE TURN
    // --------------------------------------

    bool turnSuccess = turnByAngle(
        chooseLeft,
        targetAngle
    );

    if (!turnSuccess)
    {
        motorStop();
        return;
    }


    // --------------------------------------
    // RETURN SENSOR TO FORWARD POSITION
    // --------------------------------------

    servoCenter();

    if (!waitWithIMU(150))
    {
        motorStop();
        return;
    }


    // --------------------------------------
    // CHECK NEW FORWARD DIRECTION
    // --------------------------------------

    Serial.println();

    Serial.println("Checking new forward direction...");

    currentDistanceCm = ultrasonicReadCm();

    Serial.print("Forward distance: ");

    Serial.print(currentDistanceCm);

    Serial.println(" cm");


    // --------------------------------------
    // CHECK WHETHER PATH IS CLEAR
    // --------------------------------------

    if (currentDistanceCm <= OBSTACLE_DISTANCE_CM)
    {
        Serial.println("Obstacle still detected.");

        motorStop();

        currentRobotStatus = ROBOT_IDLE;
    }
    else
    {
        Serial.println("Path is clear.");

        currentRobotStatus = ROBOT_FORWARD;
    }
}


// ==========================================
// INITIALIZE OBSTACLE AVOIDANCE
// ==========================================

void obstacleAvoidanceInit()
{
    Serial.println();

    Serial.println("Initializing navigation system...");

    safetyStop = false;

    currentDistanceCm = MAX_DISTANCE_CM;

    currentRobotStatus = ROBOT_IDLE;

    motorStop();

    servoCenter();

    Serial.println("Navigation system ready.");
}


// ==========================================
// MAIN NAVIGATION UPDATE
// ==========================================

void obstacleAvoidanceUpdate()
{
    // --------------------------------------
    // CHECK SAFETY
    // --------------------------------------

    if (!checkSafety())
    {
        motorStop();
        return;
    }


    // --------------------------------------
    // READ FORWARD DISTANCE
    // --------------------------------------

    servoCenter();

    currentDistanceCm = ultrasonicReadCm();


    // --------------------------------------
    // DISPLAY DISTANCE
    // --------------------------------------

    Serial.print("Forward distance: ");

    Serial.print(currentDistanceCm);

    Serial.println(" cm");


    // --------------------------------------
    // OBSTACLE DETECTION
    // --------------------------------------

    if (currentDistanceCm <= OBSTACLE_DISTANCE_CM)
    {
        motorStop();

        avoidObstacle();
    }

    // --------------------------------------
    // NORMAL FORWARD MOVEMENT
    // --------------------------------------

    else
    {
        currentRobotStatus = ROBOT_FORWARD;

        motorForward(FORWARD_SPEED);
    }
}


// ==========================================
// TELEMETRY GETTERS
// ==========================================

float obstacleAvoidanceGetDistanceCm()
{
    return currentDistanceCm;
}


int32_t obstacleAvoidanceGetStatus()
{
    return currentRobotStatus;
}
