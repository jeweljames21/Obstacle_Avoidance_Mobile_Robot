#ifndef ULTRASONIC_H
#define ULTRASONIC_H

#include <Arduino.h>

// Initialize ultrasonic sensor
void ultrasonicInit();

// Read filtered distance in centimetres
float ultrasonicReadCm();

#endif
