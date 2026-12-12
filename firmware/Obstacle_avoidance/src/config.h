#ifndef CONFIG_H
#define CONFIG_H

// =================================
// WIFI CONFIGURATION
// =================================

#define WIFI_SSID "YOUR_WIFI_NAME"
#define WIFI_PASSWORD "YOUR_WIFI_PASSWORD"

// Ubuntu laptop IP address
#define AGENT_IP "192.168.1.100"
#define AGENT_PORT 8888


// =================================
// OBSTACLE DETECTION
// =================================

#define OBSTACLE_DISTANCE_CM 25.0f
#define SIDE_CLEARANCE_CM 35.0f
#define MAX_DISTANCE_CM 250.0f

#define ULTRASONIC_TIMEOUT 28000UL


// =================================
// SERVO CONFIGURATION
// =================================

#define SERVO_CENTER 90
#define SERVO_LEFT 150
#define SERVO_RIGHT 30

#define SERVO_SCAN_DELAY 350


// =================================
// MOTOR CONFIGURATION
// =================================

#define FORWARD_SPEED 150
#define TURN_SPEED 160
#define REVERSE_SPEED 150

#define MOTOR_PWM_MAX 255


// =================================
// NAVIGATION CONFIGURATION
// =================================

#define TURN_ANGLE 90.0f
#define RECOVERY_TURN_ANGLE 150.0f

#define REVERSE_TIME 500

#define MAX_TILT_ANGLE 30.0f


// =================================
// MPU6050 CONFIGURATION
// =================================

#define MPU6050_ADDRESS 0x68

#define GYRO_CALIBRATION_SAMPLES 400


// =================================
// MICRO-ROS CONFIGURATION
// =================================

#define ROS_PUBLISH_INTERVAL 100

#endif
