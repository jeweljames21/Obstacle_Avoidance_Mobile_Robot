#include "mpu6050.h"

#include "config.h"
#include "pins.h"

#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <math.h>


// ==========================================
// MPU6050 OBJECT
// ==========================================

static Adafruit_MPU6050 mpu;


// ==========================================
// SENSOR VARIABLES
// ==========================================

static float gyroBiasX = 0.0f;
static float gyroBiasY = 0.0f;
static float gyroBiasZ = 0.0f;

static float yawAngle = 0.0f;
static float rollAngle = 0.0f;
static float pitchAngle = 0.0f;

static bool attitudeInitialized = false;

static unsigned long lastUpdateTime = 0;


// ==========================================
// FILTER CONFIGURATION
// ==========================================

static const float RAD_TO_DEG_VALUE = 57.2957795f;

static const float COMPLEMENTARY_ALPHA = 0.98f;

// Change to -1 if the reported yaw direction
// is opposite to the robot's actual turning direction.

static const float YAW_DIRECTION = 1.0f;


// ==========================================
// GYROSCOPE CALIBRATION
// ==========================================

static void calibrateGyroscope()
{
    sensors_event_t accel;
    sensors_event_t gyro;
    sensors_event_t temperature;

    float sumX = 0.0f;
    float sumY = 0.0f;
    float sumZ = 0.0f;

    for (int i = 0; i < GYRO_CALIBRATION_SAMPLES; i++)
    {
        mpu.getEvent(
            &accel,
            &gyro,
            &temperature
        );

        sumX += gyro.gyro.x;
        sumY += gyro.gyro.y;
        sumZ += gyro.gyro.z;

        delay(5);
    }

    gyroBiasX = sumX / GYRO_CALIBRATION_SAMPLES;
    gyroBiasY = sumY / GYRO_CALIBRATION_SAMPLES;
    gyroBiasZ = sumZ / GYRO_CALIBRATION_SAMPLES;

    yawAngle = 0.0f;
}


// ==========================================
// INITIALIZATION
// ==========================================

bool mpu6050Init()
{
    // Initialize I2C

    Wire.begin(SDA_PIN, SCL_PIN);

    Wire.setClock(400000);

    // Initialize MPU6050

    if (!mpu.begin(MPU6050_ADDRESS, &Wire))
    {
        return false;
    }

    // Accelerometer configuration

    mpu.setAccelerometerRange(
        MPU6050_RANGE_4_G
    );

    // Gyroscope configuration

    mpu.setGyroRange(
        MPU6050_RANGE_500_DEG
    );

    // Digital filter

    mpu.setFilterBandwidth(
        MPU6050_BAND_21_HZ
    );

    delay(200);

    // Calibrate gyroscope.
    // Robot must remain stationary and level.

    calibrateGyroscope();

    lastUpdateTime = micros();

    attitudeInitialized = false;

    return true;
}


// ==========================================
// UPDATE SENSOR DATA
// ==========================================

void mpu6050Update()
{
    sensors_event_t accel;
    sensors_event_t gyro;
    sensors_event_t temperature;

    if (!mpu.getEvent(
        &accel,
        &gyro,
        &temperature
    ))
    {
        return;
    }

    // Calculate elapsed time

    unsigned long currentTime = micros();

    float dt =
        (currentTime - lastUpdateTime) / 1000000.0f;

    lastUpdateTime = currentTime;

    // Calculate accelerometer angles

    float accelRoll =
        atan2f(
            accel.acceleration.y,
            accel.acceleration.z
        ) * RAD_TO_DEG_VALUE;

    float accelPitch =
        atan2f(
            -accel.acceleration.x,
            sqrtf(
                accel.acceleration.y *
                accel.acceleration.y +

                accel.acceleration.z *
                accel.acceleration.z
            )
        ) * RAD_TO_DEG_VALUE;

    // Initialize orientation

    if (!attitudeInitialized)
    {
        rollAngle = accelRoll;

        pitchAngle = accelPitch;

        yawAngle = 0.0f;

        attitudeInitialized = true;

        return;
    }

    // Reject unusually long integration intervals

    if (dt <= 0.0f || dt > 0.1f)
    {
        return;
    }

    // Gyroscope bias compensation

    float gyroX =
        gyro.gyro.x - gyroBiasX;

    float gyroY =
        gyro.gyro.y - gyroBiasY;

    float gyroZ =
        gyro.gyro.z - gyroBiasZ;


    // Convert angular velocity to degrees/second

    gyroX *= RAD_TO_DEG_VALUE;

    gyroY *= RAD_TO_DEG_VALUE;

    gyroZ *= RAD_TO_DEG_VALUE;


    // ======================================
    // COMPLEMENTARY FILTER
    // ======================================

    rollAngle =
        COMPLEMENTARY_ALPHA *
        (rollAngle + gyroX * dt)

        +

        (1.0f - COMPLEMENTARY_ALPHA) *
        accelRoll;


    pitchAngle =
        COMPLEMENTARY_ALPHA *
        (pitchAngle + gyroY * dt)

        +

        (1.0f - COMPLEMENTARY_ALPHA) *
        accelPitch;


    // ======================================
    // YAW INTEGRATION
    // ======================================

    yawAngle +=
        gyroZ * dt * YAW_DIRECTION;
}


// ==========================================
// GET YAW
// ==========================================

float mpu6050GetYawDeg()
{
    return yawAngle;
}


// ==========================================
// GET ROLL
// ==========================================

float mpu6050GetRollDeg()
{
    return rollAngle;
}


// ==========================================
// GET PITCH
// ==========================================

float mpu6050GetPitchDeg()
{
    return pitchAngle;
}


// ==========================================
// TILT DETECTION
// ==========================================

bool mpu6050IsTilted()
{
    if (
        fabsf(rollAngle) > MAX_TILT_ANGLE ||

        fabsf(pitchAngle) > MAX_TILT_ANGLE
    )
    {
        return true;
    }

    return false;
}


// ==========================================
// RESET YAW
// ==========================================

void mpu6050ResetYaw()
{
    yawAngle = 0.0f;
}
