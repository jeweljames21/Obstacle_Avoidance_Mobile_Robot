#ifndef OBSTACLE_AVOIDANCE_H
#define OBSTACLE_AVOIDANCE_H

#include <Arduino.h>

// Robot operating states
enum RobotStatus
{
    ROBOT_IDLE = 0,
    ROBOT_FORWARD = 1,
    ROBOT_SCANNING = 2,
    ROBOT_REVERSING = 3,
    ROBOT_TURNING_LEFT = 4,
    ROBOT_TURNING_RIGHT = 5,
    ROBOT_TILT_STOP = 6
};

// Navigation initialization
void obstacleAvoidanceInit();

// Main navigation function
void obstacleAvoidanceUpdate();

// Telemetry getters
float obstacleAvoidanceGetDistanceCm();

int32_t obstacleAvoidanceGetStatus();

#endif
