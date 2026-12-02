/**
 * @file    micro_ros_task.c
 * @brief   Connectivity test of the micro_ros component: Wi-Fi station + micro-ROS over UDP.
 *
 * @details The task connects the robot to the Wi-Fi network, waits for a micro-ROS agent
 *          and then publishes two topics at 20 Hz:
 *            - `/odom`     (nav_msgs/msg/Odometry)
 *            - `/imu/data` (sensor_msgs/msg/Imu)
 *
 *          The data is SIMULATED (a robot spinning in place at 1 rad/s). No motor, encoder
 *          or IMU is touched: the goal is to validate the network path ESP32 -> agent -> ROS 2
 *          before real sensor data is plugged in.
 *
 *          Wi-Fi credentials and the agent address come from Kconfig
 *          (idf.py menuconfig -> "Juca micro-ROS & Wi-Fi Configuration"), never from this file.
 *
 * @date    Nov 2026
 * @author  Matheus
 */

#include <string.h>
#include <math.h>
#include <inttypes.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rmw_microros/rmw_microros.h>

#include <nav_msgs/msg/odometry.h>
#include <sensor_msgs/msg/imu.h>

#include "micro_ros_link.h"
#include "micro_ros_task.h"

/* ============================================================================
 *                          TEST PARAMETERS
 * ==========================================================================*/

/** @brief Name of the ROS 2 node created by the robot. */
#define MICRO_ROS_NODE_NAME             "juca_esp32_node"
/** @brief Publishing period, in milliseconds (50 ms = 20 Hz). */
#define MICRO_ROS_PUBLISH_PERIOD_MS     50
/** @brief Angular speed of the simulated spin, in rad/s. */
#define MICRO_ROS_SIM_SPIN_SPEED        1.0f

static const char *TAG = "MICRO_ROS";

/** @brief Aborts the task when a mandatory rcl/rclc call fails. */
#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if (temp_rc != RCL_RET_OK) { ESP_LOGE(TAG, "Failed status on line %d: %d. Aborting.", __LINE__, (int)temp_rc); vTaskDelete(NULL); } }

/* ============================================================================
 *                          MESSAGES
 * ==========================================================================*/

/** @brief Points a ROS string at a static buffer (micro-ROS messages own no memory by default). */
static void set_static_string(rosidl_runtime_c__String *str, char *storage, size_t capacity)
{
    str->data = storage;
    str->size = strlen(storage);
    str->capacity = capacity;
}

/** @brief Fills the constant fields of both messages: frame ids and covariance matrices. */
void micro_ros_telemetry_init_messages(nav_msgs__msg__Odometry *odom, sensor_msgs__msg__Imu *imu)
{
    static char odom_frame_id[16] = "odom";
    static char odom_child_frame_id[16] = "base_link";
    static char imu_frame_id[16] = "base_link";

    memset(odom, 0, sizeof(*odom));
    memset(imu, 0, sizeof(*imu));

    set_static_string(&odom->header.frame_id, odom_frame_id, sizeof(odom_frame_id));
    set_static_string(&odom->child_frame_id, odom_child_frame_id, sizeof(odom_child_frame_id));
    set_static_string(&imu->header.frame_id, imu_frame_id, sizeof(imu_frame_id));

    /* Row-major 6x6 (x, y, z, roll, pitch, yaw): only x, y and yaw are meaningful. */
    odom->pose.covariance[0] = 0.01;
    odom->pose.covariance[7] = 0.01;
    odom->pose.covariance[35] = 0.02418;
    odom->twist.covariance[0] = 0.1;
    odom->twist.covariance[35] = 0.05;

    /* Row-major 3x3: a huge variance on roll/pitch tells the consumer to ignore them. */
    imu->orientation_covariance[0] = 99999.0;
    imu->orientation_covariance[4] = 99999.0;
    imu->orientation_covariance[8] = 0.0001998;
    imu->angular_velocity_covariance[0] = 99999.0;
    imu->angular_velocity_covariance[4] = 99999.0;
    imu->angular_velocity_covariance[8] = 0.0001998;
}

/* ============================================================================
 *                          TASK
 * ==========================================================================*/

portTASK_FUNCTION(micro_ros_task, arg)
{
    (void)arg;

    /* Wi-Fi, agent, session, node and clock (shared by all micro-ROS examples). */
    micro_ros_link_t link;
    if (!micro_ros_link_open(&link, MICRO_ROS_NODE_NAME)) {
        vTaskDelete(NULL);
    }

    /* Reliable publishers: only reliable streams can fragment a message larger than the MTU
     * of the precompiled library (1400 bytes). */
    rcl_publisher_t odom_pub = rcl_get_zero_initialized_publisher();
    rcl_publisher_t imu_pub = rcl_get_zero_initialized_publisher();
    RCCHECK(rclc_publisher_init_default(&odom_pub, &link.node, ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry), "odom"));
    RCCHECK(rclc_publisher_init_default(&imu_pub, &link.node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu), "imu/data"));

    /* static: keeps ~900 bytes of messages out of the task stack. */
    static nav_msgs__msg__Odometry odom_msg;
    static sensor_msgs__msg__Imu imu_msg;
    micro_ros_telemetry_init_messages(&odom_msg, &imu_msg);

    ESP_LOGI(TAG, "Publishing simulated /odom and /imu/data at %d Hz", 1000 / MICRO_ROS_PUBLISH_PERIOD_MS);

    TickType_t last_wake_time = xTaskGetTickCount();
    const float dt = MICRO_ROS_PUBLISH_PERIOD_MS / 1000.0f;
    float yaw = 0.0f;
    uint32_t published = 0;
    uint32_t failed = 0;

    for (;;) {
        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(MICRO_ROS_PUBLISH_PERIOD_MS));

        /* Simulated motion: spin in place. A pure yaw rotation is the quaternion (0, 0, sin(yaw/2), cos(yaw/2)). */
        yaw += MICRO_ROS_SIM_SPIN_SPEED * dt;
        if (yaw > 2.0f * (float)M_PI) {
            yaw -= 2.0f * (float)M_PI;
        }
        float qz = sinf(yaw * 0.5f);
        float qw = cosf(yaw * 0.5f);

        int64_t time_ns = rmw_uros_epoch_nanos();
        int32_t sec = (int32_t)(time_ns / 1000000000LL);
        uint32_t nanosec = (uint32_t)(time_ns % 1000000000LL);

        odom_msg.header.stamp.sec = sec;
        odom_msg.header.stamp.nanosec = nanosec;
        odom_msg.pose.pose.orientation.z = qz;
        odom_msg.pose.pose.orientation.w = qw;
        odom_msg.twist.twist.angular.z = MICRO_ROS_SIM_SPIN_SPEED;

        imu_msg.header.stamp.sec = sec;
        imu_msg.header.stamp.nanosec = nanosec;
        imu_msg.orientation.z = qz;
        imu_msg.orientation.w = qw;
        imu_msg.angular_velocity.z = MICRO_ROS_SIM_SPIN_SPEED;
        imu_msg.linear_acceleration.z = 9.81;

        if (rcl_publish(&odom_pub, &odom_msg, NULL) != RCL_RET_OK) {
            failed++;
        }
        if (rcl_publish(&imu_pub, &imu_msg, NULL) != RCL_RET_OK) {
            failed++;
        }
        published += 2;

        /* One status line every 5 s instead of one error line per lost message. */
        if (published % (2 * 5 * (1000 / MICRO_ROS_PUBLISH_PERIOD_MS)) == 0) {
            ESP_LOGI(TAG, "yaw = %.2f rad | messages sent: %" PRIu32 " | failed: %" PRIu32, yaw, published, failed);
        }
    }
}
