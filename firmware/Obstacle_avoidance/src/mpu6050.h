#ifndef MPU6050_H
#define MPU6050_H

#include <Arduino.h>

// Initialize MPU6050
bool mpu6050Init();

// Read and update sensor measurements
void mpu6050Update();

// Get orientation measurements
float mpu6050GetYawDeg();
float mpu6050GetRollDeg();
float mpu6050GetPitchDeg();

// Check excessive robot tilt
bool mpu6050IsTilted();

// Reset relative yaw angle
void mpu6050ResetYaw();

#endif
