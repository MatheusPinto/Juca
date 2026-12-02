/**
 * @file    micro_ros_cmd_task.c
 * @brief   Receive test of the micro_ros component: commands and text sent from the PC.
 *
 * @details The task subscribes to two topics and logs everything it receives:
 *            - `/cmd_vel`      (geometry_msgs/msg/Twist): `linear.x` in m/s and `angular.z` in
 *                              rad/s, the same convention as diff_drive_twist_t;
 *            - `/juca/message` (std_msgs/msg/String): free text, to test arbitrary payloads.
 *
 *          `/cmd_vel` has a WATCHDOG: if no command arrives for MICRO_ROS_CMD_TIMEOUT_MS the
 *          stored command goes back to zero and a warning is logged. A robot that kept the last
 *          command after losing Wi-Fi would drive away, so any real use of this data must keep
 *          this behaviour.
 *
 *          The motors are NOT driven by this example, so it is safe to run on the bench. To
 *          drive the robot, convert the stored command to a diff_drive_twist_t and call
 *          diff_drive_set_twist() (see components/diff_drive) where marked below.
 *
 *          All rcl calls, including the callbacks, run in this one task: rcl is not thread-safe,
 *          so other tasks must receive the commands through a queue, not call rcl themselves.
 *
 * @date    Nov 2026
 * @author  Matheus
 */

#include <string.h>
#include <inttypes.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>

#include <geometry_msgs/msg/twist.h>
#include <std_msgs/msg/string.h>

#include "micro_ros_link.h"
#include "micro_ros_cmd_task.h"

/* ============================================================================
 *                          TEST PARAMETERS
 * ==========================================================================*/

/** @brief Name of the ROS 2 node created by the robot. */
#define MICRO_ROS_CMD_NODE_NAME         "juca_cmd_node"
/** @brief Topic of the velocity command. */
#define MICRO_ROS_CMD_VEL_TOPIC         "cmd_vel"
/** @brief Topic of the free text. */
#define MICRO_ROS_CMD_TEXT_TOPIC        "juca/message"
/** @brief Without a new /cmd_vel for this long, the command goes back to zero (ms). */
#define MICRO_ROS_CMD_TIMEOUT_MS        500
/** @brief Longest text accepted on /juca/message, including the terminator (a longer one is dropped). */
#define MICRO_ROS_CMD_TEXT_CAPACITY     64
/** @brief How long each executor cycle waits for incoming data (ms). */
#define MICRO_ROS_CMD_SPIN_MS           10
/** @brief Time between two status lines (ms). */
#define MICRO_ROS_CMD_STATUS_PERIOD_MS  5000
/** @brief Number of callbacks the executor handles (cmd_vel + text). */
#define MICRO_ROS_CMD_HANDLES           2

static const char *TAG = "MICRO_ROS_CMD";

/** @brief Aborts the task when a mandatory rcl/rclc call fails. */
#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if (temp_rc != RCL_RET_OK) { ESP_LOGE(TAG, "Failed status on line %d: %d. Aborting.", __LINE__, (int)temp_rc); vTaskDelete(NULL); } }

/* ============================================================================
 *                          RECEIVED DATA
 * ==========================================================================*/

/* Written by the callbacks and read by the loop. Both run in this task, so no lock is needed. */
static geometry_msgs__msg__Twist cmd_vel_msg;
static std_msgs__msg__String text_msg;
static char text_storage[MICRO_ROS_CMD_TEXT_CAPACITY];

static float cmd_linear_x;          /**< Command in force, m/s. Zero after a timeout. */
static float cmd_angular_z;         /**< Command in force, rad/s. Zero after a timeout. */
static bool cmd_active;             /**< true from the first /cmd_vel until the timeout. */
static TickType_t cmd_last_tick;    /**< When the last /cmd_vel arrived. */
static uint32_t cmd_vel_count;      /**< /cmd_vel messages received. */
static uint32_t text_count;         /**< /juca/message messages received. */

/* Raw copy of the last Twist, filled by the callback and converted by the task loop. */
static double cmd_raw_linear_x;             /**< Copied as-is from the message (m/s). */
static double cmd_raw_angular_z;            /**< Copied as-is from the message (rad/s). */
static volatile bool cmd_vel_pending;       /**< Raised by the callback, cleared by the loop. */

/** @brief Called by the executor for every /cmd_vel received.
 *  No floating point here (the ESP32 FPU is not safe in this context): it only copies the
 *  raw bytes and raises a flag. The task loop does the conversion and the logging. */
static void cmd_vel_callback(const void *msgin)
{
    const geometry_msgs__msg__Twist *twist = (const geometry_msgs__msg__Twist *)msgin;

    memcpy(&cmd_raw_linear_x, &twist->linear.x, sizeof(cmd_raw_linear_x));
    memcpy(&cmd_raw_angular_z, &twist->angular.z, sizeof(cmd_raw_angular_z));
    cmd_last_tick = xTaskGetTickCount();
    cmd_vel_pending = true;
}

/** @brief Called by the executor for every /juca/message received. */
static void text_callback(const void *msgin)
{
    const std_msgs__msg__String *text = (const std_msgs__msg__String *)msgin;

    text_count++;
    ESP_LOGI(TAG, "/%s #%" PRIu32 ": \"%.*s\" (%u bytes)", MICRO_ROS_CMD_TEXT_TOPIC, text_count,
             (int)text->data.size, text->data.data, (unsigned)text->data.size);
}

/* ============================================================================
 *                          TASK
 * ==========================================================================*/

portTASK_FUNCTION(micro_ros_cmd_task, arg)
{
    (void)arg;

    /* Wi-Fi, agent, session, node and clock (shared by all micro-ROS examples). */
    micro_ros_link_t link;
    if (!micro_ros_link_open(&link, MICRO_ROS_CMD_NODE_NAME)) {
        vTaskDelete(NULL);
    }

    /* Subscriptions. Default QoS is reliable, which matches `ros2 topic pub`. */
    rcl_subscription_t cmd_vel_sub = rcl_get_zero_initialized_subscription();
    rcl_subscription_t text_sub = rcl_get_zero_initialized_subscription();
    RCCHECK(rclc_subscription_init_default(&cmd_vel_sub, &link.node,
                                           ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
                                           MICRO_ROS_CMD_VEL_TOPIC));
    RCCHECK(rclc_subscription_init_default(&text_sub, &link.node,
                                           ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String),
                                           MICRO_ROS_CMD_TEXT_TOPIC));

    /* A received string is written into storage that WE provide: a longer text does not fit
     * and the message is dropped. */
    memset(&cmd_vel_msg, 0, sizeof(cmd_vel_msg));
    memset(&text_msg, 0, sizeof(text_msg));
    text_msg.data.data = text_storage;
    text_msg.data.size = 0;
    text_msg.data.capacity = sizeof(text_storage);

    /* The executor calls the callbacks when data arrives. */
    rclc_executor_t executor = rclc_executor_get_zero_initialized_executor();
    RCCHECK(rclc_executor_init(&executor, &link.support.context, MICRO_ROS_CMD_HANDLES, &link.allocator));
    RCCHECK(rclc_executor_add_subscription(&executor, &cmd_vel_sub, &cmd_vel_msg, &cmd_vel_callback, ON_NEW_DATA));
    RCCHECK(rclc_executor_add_subscription(&executor, &text_sub, &text_msg, &text_callback, ON_NEW_DATA));

    ESP_LOGI(TAG, "Listening on /%s and /%s (command timeout %d ms)",
             MICRO_ROS_CMD_VEL_TOPIC, MICRO_ROS_CMD_TEXT_TOPIC, MICRO_ROS_CMD_TIMEOUT_MS);

    TickType_t last_status_tick = xTaskGetTickCount();

    for (;;) {
        /* Waits up to MICRO_ROS_CMD_SPIN_MS for data and runs the callbacks. Nothing to
         * receive is not an error (it may report a timeout). */
        rcl_ret_t ret = rclc_executor_spin_some(&executor, RCL_MS_TO_NS(MICRO_ROS_CMD_SPIN_MS));
        if (ret != RCL_RET_OK && ret != RCL_RET_TIMEOUT) {
            ESP_LOGW(TAG, "Executor error %d: %s", (int)ret, rcl_get_error_string().str);
            rcl_reset_error();
        }

        /* Deal with the copied command here, where floating point is safe. */
        if (cmd_vel_pending) {
            cmd_vel_pending = false;
            cmd_linear_x = (float)cmd_raw_linear_x;
            cmd_angular_z = (float)cmd_raw_angular_z;
            cmd_active = true;
            cmd_vel_count++;

            ESP_LOGI(TAG, "/cmd_vel #%" PRIu32 ": linear_x = %.3f m/s, angular_z = %.3f rad/s",
                     cmd_vel_count, (double)cmd_linear_x, (double)cmd_angular_z);

            /* To drive the robot (not done here, so the example is safe on the bench):
             *     diff_drive_twist_t cmd = { .linear_x = cmd_linear_x, .angular_z = cmd_angular_z };
             *     diff_drive_set_twist(&cmd);
             * The watchdog below must then also call it with zeros. */
        }

        /* Watchdog: no command for too long means the link may be lost. */
        if (cmd_active && (xTaskGetTickCount() - cmd_last_tick) > pdMS_TO_TICKS(MICRO_ROS_CMD_TIMEOUT_MS)) {
            cmd_active = false;
            cmd_linear_x = 0.0f;
            cmd_angular_z = 0.0f;
            ESP_LOGW(TAG, "Command timeout: no /%s for %d ms. Command set to zero.",
                     MICRO_ROS_CMD_VEL_TOPIC, MICRO_ROS_CMD_TIMEOUT_MS);
            /* To drive the robot: diff_drive_set_twist() with zeros, here. */
        }

        if ((xTaskGetTickCount() - last_status_tick) >= pdMS_TO_TICKS(MICRO_ROS_CMD_STATUS_PERIOD_MS)) {
            last_status_tick = xTaskGetTickCount();
            ESP_LOGI(TAG, "received: %" PRIu32 " /cmd_vel, %" PRIu32 " text | command: %s (linear_x = %.3f, angular_z = %.3f)",
                     cmd_vel_count, text_count, cmd_active ? "active" : "none",
                     (double)cmd_linear_x, (double)cmd_angular_z);
        }

        /* Guarantees the idle task runs even if the executor returns at once. */
        vTaskDelay(1);
    }
}
