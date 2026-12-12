#include "ultrasonic.h"
#include "pins.h"
#include "config.h"


// ======================================
// READ ONE DISTANCE MEASUREMENT
// ======================================

static float readSingleMeasurement()
{
    // Clear trigger
    digitalWrite(TRIG_PIN, LOW);
    delayMicroseconds(2);

    // Send 10 microsecond pulse
    digitalWrite(TRIG_PIN, HIGH);
    delayMicroseconds(10);
    digitalWrite(TRIG_PIN, LOW);

    // Measure echo duration
    unsigned long duration = pulseIn(
        ECHO_PIN,
        HIGH,
        ULTRASONIC_TIMEOUT
    );

    // No echo received
    if (duration == 0)
    {
        return MAX_DISTANCE_CM;
    }

    // Calculate distance
    float distance = duration * 0.0343f / 2.0f;

    // Limit measurement range
    if (distance < 2.0f)
    {
        distance = 2.0f;
    }

    if (distance > MAX_DISTANCE_CM)
    {
        distance = MAX_DISTANCE_CM;
    }

    return distance;
}


// ======================================
// INITIALIZE SENSOR
// ======================================

void ultrasonicInit()
{
    pinMode(TRIG_PIN, OUTPUT);

    pinMode(ECHO_PIN, INPUT);

    digitalWrite(TRIG_PIN, LOW);

    delay(100);
}


// ======================================
// MEDIAN FILTER
// ======================================

float ultrasonicReadCm()
{
    float readings[3];

    // Collect three measurements
    for (int i = 0; i < 3; i++)
    {
        readings[i] = readSingleMeasurement();

        if (i < 2)
        {
            delay(60);
        }
    }

    // Sort measurements
    for (int i = 0; i < 2; i++)
    {
        for (int j = i + 1; j < 3; j++)
        {
            if (readings[i] > readings[j])
            {
                float temp = readings[i];

                readings[i] = readings[j];

                readings[j] = temp;
            }
        }
    }

    // Return middle reading
    return readings[1];
}
