#ifndef MICRO_ROS_H
#define MICRO_ROS_H

#include <Arduino.h>

// Initialize Wi-Fi and micro-ROS
bool microRosInit();

// Check micro-ROS connection status
bool microRosIsReady();

// Publish robot sensor data and status
void microRosPublish(
    float distanceCm,
    float yawDeg,
    float rollDeg,
    float pitchDeg,
    int32_t robotStatus
);

#endif
