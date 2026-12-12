#ifndef PINS_H
#define PINS_H


// =================================
// ESP32 DEVKIT V1
// =================================


// HC-SR04 ULTRASONIC SENSOR

#define TRIG_PIN 23
#define ECHO_PIN 19


// SG90 SERVO MOTOR

#define SERVO_PIN 18


// MPU6050

#define SDA_PIN 21
#define SCL_PIN 22


// MOTOR DRIVER
// Assumed L298N dual H-bridge


// Left motor

#define LEFT_IN1 25
#define LEFT_IN2 26

#define LEFT_ENA 32


// Right motor

#define RIGHT_IN1 27
#define RIGHT_IN2 14

#define RIGHT_ENB 33


#endif
