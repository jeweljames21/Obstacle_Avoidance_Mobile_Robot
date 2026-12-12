#include "micro_ros.h"

#include "config.h"

#include <WiFi.h>
#include <micro_ros_arduino.h>

#include <rcl/rcl.h>
#include <rclc/rclc.h>

#include <std_msgs/msg/float32.h>
#include <std_msgs/msg/int32.h>


// ==========================================
// MICRO-ROS OBJECTS
// ==========================================

static rcl_allocator_t allocator;

static rclc_support_t support;

static rcl_node_t node;

static rcl_publisher_t distancePublisher;
static rcl_publisher_t yawPublisher;
static rcl_publisher_t rollPublisher;
static rcl_publisher_t pitchPublisher;
static rcl_publisher_t statusPublisher;


// ==========================================
// ROS MESSAGE VARIABLES
// ==========================================

static std_msgs__msg__Float32 distanceMsg;
static std_msgs__msg__Float32 yawMsg;
static std_msgs__msg__Float32 rollMsg;
static std_msgs__msg__Float32 pitchMsg;

static std_msgs__msg__Int32 statusMsg;


// ==========================================
// CONNECTION VARIABLES
// ==========================================

static bool rosReady = false;

static unsigned long lastPublishTime = 0;


// ==========================================
// WIFI INITIALIZATION
// ==========================================

static bool connectToWiFi()
{
    Serial.println();
    Serial.println("Connecting to Wi-Fi...");

    char ssid[] = WIFI_SSID;
    char password[] = WIFI_PASSWORD;

    WiFi.mode(WIFI_STA);

    WiFi.begin(ssid, password);

    unsigned long startTime = millis();

    const unsigned long WIFI_TIMEOUT = 15000;

    while (
        WiFi.status() != WL_CONNECTED &&
        millis() - startTime < WIFI_TIMEOUT
    )
    {
        Serial.print(".");
        delay(300);
    }

    if (WiFi.status() != WL_CONNECTED)
    {
        Serial.println();
        Serial.println("Wi-Fi connection failed.");

        return false;
    }

    Serial.println();
    Serial.println("Wi-Fi connected!");

    Serial.print("ESP32 IP address: ");

    Serial.println(WiFi.localIP());

    return true;
}


// ==========================================
// MICRO-ROS INITIALIZATION
// ==========================================

bool microRosInit()
{
    rosReady = false;

    // Connect to Wi-Fi first.
    // This has a timeout, so the robot does
    // not wait forever for a Wi-Fi connection.

    if (!connectToWiFi())
    {
        return false;
    }

    // Copy credentials into mutable arrays
    // required by micro_ros_arduino.

    char ssid[] = WIFI_SSID;
    char password[] = WIFI_PASSWORD;
    char agentIp[] = AGENT_IP;

    // Validate Agent IP address.

    IPAddress parsedAgentIP;

    if (!parsedAgentIP.fromString(agentIp))
    {
        Serial.println("Invalid micro-ROS Agent IP.");

        return false;
    }

    Serial.println("Configuring micro-ROS UDP transport...");

    // Configure Wi-Fi UDP transport.

    set_microros_wifi_transports(
        ssid,
        password,
        agentIp,
        AGENT_PORT
    );

    delay(500);

    // Check whether the Agent is available.

    Serial.println("Checking micro-ROS Agent...");

    if (rmw_uros_ping_agent(100, 5) != RMW_RET_OK)
    {
        Serial.println("micro-ROS Agent not detected.");

        return false;
    }

    Serial.println("micro-ROS Agent detected!");

    // ======================================
    // INITIALIZE ROS SUPPORT
    // ======================================

    allocator = rcl_get_default_allocator();

    if (
        rclc_support_init(
            &support,
            0,
            NULL,
            &allocator
        ) != RCL_RET_OK
    )
    {
        Serial.println("ROS support initialization failed.");

        return false;
    }

    // ======================================
    // CREATE ROS NODE
    // ======================================

    if (
        rclc_node_init_default(
            &node,
            "obstacle_avoidance_esp32",
            "",
            &support
        ) != RCL_RET_OK
    )
    {
        Serial.println("ROS node creation failed.");

        return false;
    }

    // ======================================
    // DISTANCE PUBLISHER
    // ======================================

    if (
        rclc_publisher_init_default(
            &distancePublisher,
            &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(
                std_msgs,
                msg,
                Float32
            ),
            "/robot/distance_cm"
        ) != RCL_RET_OK
    )
    {
        Serial.println("Distance publisher failed.");

        return false;
    }

    // ======================================
    // YAW PUBLISHER
    // ======================================

    if (
        rclc_publisher_init_default(
            &yawPublisher,
            &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(
                std_msgs,
                msg,
                Float32
            ),
            "/robot/yaw_deg"
        ) != RCL_RET_OK
    )
    {
        Serial.println("Yaw publisher failed.");

        return false;
    }

    // ======================================
    // ROLL PUBLISHER
    // ======================================

    if (
        rclc_publisher_init_default(
            &rollPublisher,
            &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(
                std_msgs,
                msg,
                Float32
            ),
            "/robot/roll_deg"
        ) != RCL_RET_OK
    )
    {
        Serial.println("Roll publisher failed.");

        return false;
    }

    // ======================================
    // PITCH PUBLISHER
    // ======================================

    if (
        rclc_publisher_init_default(
            &pitchPublisher,
            &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(
                std_msgs,
                msg,
                Float32
            ),
            "/robot/pitch_deg"
        ) != RCL_RET_OK
    )
    {
        Serial.println("Pitch publisher failed.");

        return false;
    }

    // ======================================
    // ROBOT STATUS PUBLISHER
    // ======================================

    if (
        rclc_publisher_init_default(
            &statusPublisher,
            &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(
                std_msgs,
                msg,
                Int32
            ),
            "/robot/status"
        ) != RCL_RET_OK
    )
    {
        Serial.println("Status publisher failed.");

        return false;
    }

    // All publishers initialized

    rosReady = true;

    Serial.println();
    Serial.println("================================");
    Serial.println("micro-ROS initialized!");
    Serial.println("Node: obstacle_avoidance_esp32");
    Serial.println("Transport: Wi-Fi UDP");
    Serial.println("================================");

    return true;
}


// ==========================================
// CHECK CONNECTION STATUS
// ==========================================

bool microRosIsReady()
{
    return rosReady;
}


// ==========================================
// PUBLISH ROBOT DATA
// ==========================================

void microRosPublish(
    float distanceCm,
    float yawDeg,
    float rollDeg,
    float pitchDeg,
    int32_t robotStatus
)
{
    if (!rosReady)
    {
        return;
    }

    // Control publishing frequency

    if (
        millis() - lastPublishTime <
        ROS_PUBLISH_INTERVAL
    )
    {
        return;
    }

    lastPublishTime = millis();

    // Assign sensor values

    distanceMsg.data = distanceCm;

    yawMsg.data = yawDeg;

    rollMsg.data = rollDeg;

    pitchMsg.data = pitchDeg;

    statusMsg.data = robotStatus;


    // Publish messages

    bool publishSuccess = true;

    if (
        rcl_publish(
            &distancePublisher,
            &distanceMsg,
            NULL
        ) != RCL_RET_OK
    )
    {
        publishSuccess = false;
    }

    if (
        rcl_publish(
            &yawPublisher,
            &yawMsg,
            NULL
        ) != RCL_RET_OK
    )
    {
        publishSuccess = false;
    }

    if (
        rcl_publish(
            &rollPublisher,
            &rollMsg,
            NULL
        ) != RCL_RET_OK
    )
    {
        publishSuccess = false;
    }

    if (
        rcl_publish(
            &pitchPublisher,
            &pitchMsg,
            NULL
        ) != RCL_RET_OK
    )
    {
        publishSuccess = false;
    }

    if (
        rcl_publish(
            &statusPublisher,
            &statusMsg,
            NULL
        ) != RCL_RET_OK
    )
    {
        publishSuccess = false;
    }

    if (!publishSuccess)
    {
        Serial.println("micro-ROS publishing error.");

        // Disable publishing but leave local
        // obstacle avoidance operational.

        rosReady = false;
    }
}
