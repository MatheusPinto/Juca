/**
 * @file    micro_ros_full_task.c
 * @brief   Combined test of the micro_ros component: telemetry, image and commands in one node.
 *
 * @details This is the three other examples (micro_ros_task, micro_ros_image_task,
 *          micro_ros_cmd_task) running together, with a link between them:
 *
 *            PC  --/cmd_vel-->  simulated robot  --/odom, /imu/data-->  PC
 *            PC  --/juca/message-->  robot  --/juca/echo-->  PC
 *            robot --/image/compressed (JPEG from flash)--> PC
 *
 *          The simulated robot integrates the velocity received on /cmd_vel (x, y and yaw), so a
 *          command sent from the PC can be seen in /odom. Without a command, or after the
 *          timeout, it stands still. No motor, encoder or IMU is touched.
 *
 *          WHY ONE TASK: the precompiled library supports one session and rcl is not
 *          thread-safe. Everything, including the callbacks, therefore runs in this single loop.
 *          The consequence is that a slow call delays everything else: publishing the image
 *          (a reliable publish waits for the agent's acknowledgements) holds back the 20 Hz
 *          telemetry and the reception of commands for as long as it takes. The status line
 *          reports the worst delay of the telemetry, which is what to read in this test.
 *
 *          Entities used, against the limits of the library: 4 of 4 publishers, 2 of 2
 *          subscriptions, 6 of 6 topics. Nothing can be added without rebuilding the library.
 *
 * @date    Nov 2026
 * @author  Matheus
 */

#include <stdio.h>
#include <string.h>
#include <math.h>
#include <inttypes.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>

#include <nav_msgs/msg/odometry.h>
#include <sensor_msgs/msg/imu.h>
#include <sensor_msgs/msg/compressed_image.h>
#include <geometry_msgs/msg/twist.h>
#include <std_msgs/msg/string.h>

#include "micro_ros_link.h"
#include "micro_ros_task.h"
#include "micro_ros_full_task.h"

/* ============================================================================
 *                          TEST PARAMETERS
 * ==========================================================================*/

/** @brief Name of the ROS 2 node created by the robot. */
#define FULL_NODE_NAME                  "juca_full_node"
/** @brief Time between two /odom and /imu/data publications, in milliseconds (50 = 20 Hz). */
#define FULL_TELEMETRY_PERIOD_MS        50
/** @brief Time between two images, in milliseconds. Each one blocks the loop while it is sent. */
#define FULL_IMAGE_PERIOD_MS            2000
/** @brief Without a new /cmd_vel for this long, the command goes back to zero (ms). */
#define FULL_CMD_TIMEOUT_MS             500
/** @brief Longest text accepted on /juca/message, including the terminator (a longer one is dropped). */
#define FULL_TEXT_CAPACITY              64
/** @brief 1 = while no /cmd_vel is active, the simulated robot drives a wavy path by itself (0 = stands still). */
#define FULL_DEMO_MOTION                1
/** @brief Demo forward speed (m/s). */
#define FULL_DEMO_LINEAR                0.20f
/** @brief Demo turn rate amplitude (rad/s); the turn rate swings sinusoidally between +/- this value. */
#define FULL_DEMO_ANGULAR               0.80f
/** @brief Period of the demo turn-rate swing (s). */
#define FULL_DEMO_PERIOD_S              12.0f
/** @brief How long each executor cycle waits for incoming data (ms). */
#define FULL_SPIN_MS                    5
/** @brief Time between two status lines (ms). */
#define FULL_STATUS_PERIOD_MS           5000
/** @brief Number of callbacks the executor handles (cmd_vel + text). */
#define FULL_HANDLES                    2
/** @brief Bytes of an image sent in each message. Must stay below the ~22,400 bytes of the library's output buffer. */
#define FULL_IMAGE_CHUNK_BYTES          16000
/** @brief Capacity of the `format` string that describes each chunk. */
#define FULL_IMAGE_FORMAT_CAPACITY      48

static const char *TAG = "MICRO_ROS_FULL";

/* The JPEGs, embedded by EMBED_FILES in main/CMakeLists.txt. They are sent alternately: the
 * small one fits in one chunk, the big one needs several. */
extern const uint8_t test_pattern_jpg_start[] asm("_binary_test_pattern_jpg_start");
extern const uint8_t test_pattern_jpg_end[]   asm("_binary_test_pattern_jpg_end");
extern const uint8_t big_pattern_jpg_start[]  asm("_binary_big_pattern_jpg_start");
extern const uint8_t big_pattern_jpg_end[]    asm("_binary_big_pattern_jpg_end");

/** @brief Aborts the task when a mandatory rcl/rclc call fails. */
#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if (temp_rc != RCL_RET_OK) { ESP_LOGE(TAG, "Failed status on line %d: %d. Aborting.", __LINE__, (int)temp_rc); vTaskDelete(NULL); } }

/* ============================================================================
 *                          RECEIVED DATA
 * ==========================================================================*/

/* Written by the callbacks and read by the loop. Both run in this task, so no lock is needed. */
static geometry_msgs__msg__Twist cmd_vel_msg;
static std_msgs__msg__String text_msg;
static char text_storage[FULL_TEXT_CAPACITY];

static float cmd_linear_x;          /**< Command in force, m/s. Zero after a timeout. */
static float cmd_angular_z;         /**< Command in force, rad/s. Zero after a timeout. */
static bool cmd_active;             /**< true from the first /cmd_vel until the timeout. */
static TickType_t cmd_last_tick;    /**< When the last /cmd_vel arrived. */
static uint32_t cmd_vel_count;      /**< /cmd_vel messages received. */

static std_msgs__msg__String echo_msg;
static char echo_storage[FULL_TEXT_CAPACITY];
static bool echo_pending;           /**< A text was received and still has to be echoed. */
static uint32_t text_count;         /**< /juca/message messages received. */

/* Raw copy of the last Twist, filled by the callback and converted by the task loop. */
static double cmd_raw_linear_x;             /**< Copied as-is from the message (m/s). */
static double cmd_raw_angular_z;            /**< Copied as-is from the message (rad/s). */
static volatile bool cmd_vel_pending;       /**< Raised by the callback, cleared by the loop. */

/** @brief Called by the executor for every /cmd_vel received.
 *  No floating point here (the ESP32 FPU is not safe in this context): it only copies the
 *  raw bytes and raises a flag. The task loop does the conversion. */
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
    ESP_LOGI(TAG, "/juca/message #%" PRIu32 ": \"%.*s\" (%u bytes)", text_count,
             (int)text->data.size, text->data.data, (unsigned)text->data.size);

    /* The next message overwrites text_storage, so keep a copy until the loop echoes it. */
    size_t length = text->data.size;
    if (length > sizeof(echo_storage) - 1) {
        length = sizeof(echo_storage) - 1;
    }
    memcpy(echo_storage, text->data.data, length);
    echo_storage[length] = '\0';    /* serialization may measure the string with strlen() */
    echo_msg.data.size = length;
    echo_pending = true;
}

/* ============================================================================
 *                          SIMULATED ROBOT
 * ==========================================================================*/

/** @brief Pose of the simulated robot in the odom frame. */
typedef struct {
    float x;    /**< m */
    float y;    /**< m */
    float yaw;  /**< rad, wrapped to [-pi, pi] */
} sim_pose_t;

/** @brief Advances the pose by dt seconds following the command in force. */
static void sim_step(sim_pose_t *pose, float dt)
{
    pose->x += cmd_linear_x * cosf(pose->yaw) * dt;
    pose->y += cmd_linear_x * sinf(pose->yaw) * dt;
    pose->yaw += cmd_angular_z * dt;
    if (pose->yaw > (float)M_PI) {
        pose->yaw -= 2.0f * (float)M_PI;
    } else if (pose->yaw < -(float)M_PI) {
        pose->yaw += 2.0f * (float)M_PI;
    }
}

/* ============================================================================
 *                          HELPERS
 * ==========================================================================*/

/** @brief true when `now` has reached `deadline`, correct across the tick counter wrap-around. */
static bool is_due(TickType_t now, TickType_t deadline)
{
    return (int32_t)(now - deadline) >= 0;
}

/**
 * @brief Publishes a JPEG as chunks of up to FULL_IMAGE_CHUNK_BYTES, one CompressedImage each.
 *
 * All chunks share the stamp already set in `msg`, and `format` carries the position
 * ("jpeg;chunk=<i>/<n>;total=<bytes>"), the same protocol as micro_ros_image_task. An image that
 * fits in one chunk is sent as "chunk=1/1". Stops at the first failed chunk.
 *
 * @param[out] chunks_sent Chunks published successfully.
 * @return RCL_RET_OK when every chunk was published, else the error of the failed one.
 */
static rcl_ret_t publish_image_chunks(rcl_publisher_t *pub, sensor_msgs__msg__CompressedImage *msg,
                                      const uint8_t *image, size_t size, unsigned *chunks_sent)
{
    const unsigned chunk_count = (unsigned)((size + FULL_IMAGE_CHUNK_BYTES - 1) / FULL_IMAGE_CHUNK_BYTES);
    rcl_ret_t ret = RCL_RET_OK;
    *chunks_sent = 0;

    for (size_t offset = 0; offset < size && ret == RCL_RET_OK; offset += FULL_IMAGE_CHUNK_BYTES) {
        size_t length = size - offset;
        if (length > FULL_IMAGE_CHUNK_BYTES) {
            length = FULL_IMAGE_CHUNK_BYTES;
        }
        int format_length = snprintf(msg->format.data, msg->format.capacity, "jpeg;chunk=%u/%u;total=%u",
                                     *chunks_sent + 1, chunk_count, (unsigned)size);
        msg->format.size = (size_t)format_length;
        /* The cast drops const: serialization only reads, so pointing at flash is safe. */
        msg->data.data = (uint8_t *)(image + offset);
        msg->data.size = length;
        msg->data.capacity = length;

        ret = rcl_publish(pub, msg, NULL);
        if (ret == RCL_RET_OK) {
            (*chunks_sent)++;
        }
    }
    return ret;
}

/** @brief Counts a failed publication and clears the error so the next one is reported fresh. */
static void count_failure(uint32_t *failed_counter)
{
    (*failed_counter)++;
    rcl_reset_error();
}

/* ============================================================================
 *                          TASK
 * ==========================================================================*/

portTASK_FUNCTION(micro_ros_full_task, arg)
{
    (void)arg;

    /* Wi-Fi, agent, session, node and clock (shared by all micro-ROS examples). */
    micro_ros_link_t link;
    if (!micro_ros_link_open(&link, FULL_NODE_NAME)) {
        vTaskDelete(NULL);
    }

    /* Publishers. Default QoS is reliable, the only one that can fragment the image. */
    rcl_publisher_t odom_pub = rcl_get_zero_initialized_publisher();
    rcl_publisher_t imu_pub = rcl_get_zero_initialized_publisher();
    rcl_publisher_t image_pub = rcl_get_zero_initialized_publisher();
    rcl_publisher_t echo_pub = rcl_get_zero_initialized_publisher();
    RCCHECK(rclc_publisher_init_default(&odom_pub, &link.node, ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry), "odom"));
    RCCHECK(rclc_publisher_init_default(&imu_pub, &link.node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu), "imu/data"));
    RCCHECK(rclc_publisher_init_default(&image_pub, &link.node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, CompressedImage), "image/compressed"));
    RCCHECK(rclc_publisher_init_default(&echo_pub, &link.node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String), "juca/echo"));

    /* Subscriptions. */
    rcl_subscription_t cmd_vel_sub = rcl_get_zero_initialized_subscription();
    rcl_subscription_t text_sub = rcl_get_zero_initialized_subscription();
    RCCHECK(rclc_subscription_init_default(&cmd_vel_sub, &link.node, ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "cmd_vel"));
    RCCHECK(rclc_subscription_init_default(&text_sub, &link.node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String), "juca/message"));

    /* Messages. A ROS string or sequence only POINTS at its storage, it owns no memory. */
    static nav_msgs__msg__Odometry odom_msg;
    static sensor_msgs__msg__Imu imu_msg;
    micro_ros_telemetry_init_messages(&odom_msg, &imu_msg);

    static char image_frame_id[] = "camera";
    static char image_format[FULL_IMAGE_FORMAT_CAPACITY];
    static sensor_msgs__msg__CompressedImage image_msg;
    memset(&image_msg, 0, sizeof(image_msg));
    image_msg.header.frame_id.data = image_frame_id;
    image_msg.header.frame_id.size = strlen(image_frame_id);
    image_msg.header.frame_id.capacity = sizeof(image_frame_id);
    image_msg.format.data = image_format;
    image_msg.format.capacity = sizeof(image_format);   /* size and data are set per chunk */
    const size_t small_size = (size_t)(test_pattern_jpg_end - test_pattern_jpg_start);
    const size_t big_size = (size_t)(big_pattern_jpg_end - big_pattern_jpg_start);
    bool next_image_big = false;            /* alternates: small, big, small, ... */

    /* Received messages are written into storage that WE provide: a longer text does not fit
     * and the message is dropped. */
    memset(&cmd_vel_msg, 0, sizeof(cmd_vel_msg));
    memset(&text_msg, 0, sizeof(text_msg));
    text_msg.data.data = text_storage;
    text_msg.data.size = 0;
    text_msg.data.capacity = sizeof(text_storage);
    memset(&echo_msg, 0, sizeof(echo_msg));
    echo_msg.data.data = echo_storage;
    echo_msg.data.size = 0;
    echo_msg.data.capacity = sizeof(echo_storage);

    /* The executor calls the callbacks when data arrives. */
    rclc_executor_t executor = rclc_executor_get_zero_initialized_executor();
    RCCHECK(rclc_executor_init(&executor, &link.support.context, FULL_HANDLES, &link.allocator));
    RCCHECK(rclc_executor_add_subscription(&executor, &cmd_vel_sub, &cmd_vel_msg, &cmd_vel_callback, ON_NEW_DATA));
    RCCHECK(rclc_executor_add_subscription(&executor, &text_sub, &text_msg, &text_callback, ON_NEW_DATA));

    ESP_LOGI(TAG, "Running: /odom + /imu/data every %d ms, %u / %u byte images alternating every %d ms, listening on /cmd_vel and /juca/message",
             FULL_TELEMETRY_PERIOD_MS, (unsigned)small_size, (unsigned)big_size, FULL_IMAGE_PERIOD_MS);

    sim_pose_t pose = {0};
    TickType_t now = xTaskGetTickCount();
    TickType_t next_telemetry = now + pdMS_TO_TICKS(FULL_TELEMETRY_PERIOD_MS);
    TickType_t next_image = now + pdMS_TO_TICKS(FULL_IMAGE_PERIOD_MS);
    TickType_t next_status = now + pdMS_TO_TICKS(FULL_STATUS_PERIOD_MS);
    int64_t last_step_us = esp_timer_get_time();

    uint32_t telemetry_sent = 0, telemetry_failed = 0;
    uint32_t image_sent = 0, image_failed = 0;
    uint32_t echo_sent = 0, echo_failed = 0;
    int32_t telemetry_max_late_ms = 0;      /* worst delay of a telemetry publication since the last status line */
    int64_t image_last_us = 0;              /* duration of the last image publication */
    size_t image_last_size = 0;             /* size of the last image published */

    for (;;) {
        /* 1. Receive: waits up to FULL_SPIN_MS for data and runs the callbacks. Nothing to
         *    receive is not an error (it may report a timeout). */
        rcl_ret_t ret = rclc_executor_spin_some(&executor, RCL_MS_TO_NS(FULL_SPIN_MS));
        if (ret != RCL_RET_OK && ret != RCL_RET_TIMEOUT) {
            ESP_LOGW(TAG, "Executor error %d: %s", (int)ret, rcl_get_error_string().str);
            rcl_reset_error();
        }
        now = xTaskGetTickCount();

        /* 1b. Convert the command copied by the callback (floating point is safe here). */
        if (cmd_vel_pending) {
            cmd_vel_pending = false;
            cmd_linear_x = (float)cmd_raw_linear_x;
            cmd_angular_z = (float)cmd_raw_angular_z;
            cmd_active = true;
            cmd_vel_count++;
        }

        /* 2. Watchdog: no command for too long means the link may be lost. */
        if (cmd_active && is_due(now, cmd_last_tick + pdMS_TO_TICKS(FULL_CMD_TIMEOUT_MS) + 1)) {
            cmd_active = false;
            cmd_linear_x = 0.0f;
            cmd_angular_z = 0.0f;
            ESP_LOGW(TAG, "Command timeout: no /cmd_vel for %d ms. Robot stopped.", FULL_CMD_TIMEOUT_MS);
        }

        /* 3. Telemetry: advance the simulated robot and publish it. */
        if (is_due(now, next_telemetry)) {
            int32_t late_ms = (int32_t)(now - next_telemetry) * (int32_t)portTICK_PERIOD_MS;
            if (late_ms > telemetry_max_late_ms) {
                telemetry_max_late_ms = late_ms;
            }
            next_telemetry += pdMS_TO_TICKS(FULL_TELEMETRY_PERIOD_MS);
            if (is_due(now, next_telemetry)) {
                /* Fell several periods behind (an image was being sent): skip them instead of
                 * publishing a burst. The pose uses the real elapsed time, so it stays right. */
                next_telemetry = now + pdMS_TO_TICKS(FULL_TELEMETRY_PERIOD_MS);
            }

            int64_t step_us = esp_timer_get_time();
#if FULL_DEMO_MOTION
            if (!cmd_active) {
                float t = (float)step_us / 1e6f;
                cmd_linear_x = FULL_DEMO_LINEAR;
                cmd_angular_z = FULL_DEMO_ANGULAR * sinf(2.0f * (float)M_PI * t / FULL_DEMO_PERIOD_S);
            }
#endif
            sim_step(&pose, (float)(step_us - last_step_us) / 1e6f);
            last_step_us = step_us;

            float qz = sinf(pose.yaw * 0.5f);
            float qw = cosf(pose.yaw * 0.5f);
            int64_t time_ns = rmw_uros_epoch_nanos();
            int32_t sec = (int32_t)(time_ns / 1000000000LL);
            uint32_t nanosec = (uint32_t)(time_ns % 1000000000LL);

            odom_msg.header.stamp.sec = sec;
            odom_msg.header.stamp.nanosec = nanosec;
            odom_msg.pose.pose.position.x = pose.x;
            odom_msg.pose.pose.position.y = pose.y;
            odom_msg.pose.pose.orientation.z = qz;
            odom_msg.pose.pose.orientation.w = qw;
            odom_msg.twist.twist.linear.x = cmd_linear_x;
            odom_msg.twist.twist.angular.z = cmd_angular_z;

            imu_msg.header.stamp.sec = sec;
            imu_msg.header.stamp.nanosec = nanosec;
            imu_msg.orientation.z = qz;
            imu_msg.orientation.w = qw;
            imu_msg.angular_velocity.z = cmd_angular_z;
            imu_msg.linear_acceleration.z = 9.81;

            if (rcl_publish(&odom_pub, &odom_msg, NULL) != RCL_RET_OK) {
                count_failure(&telemetry_failed);
            }
            if (rcl_publish(&imu_pub, &imu_msg, NULL) != RCL_RET_OK) {
                count_failure(&telemetry_failed);
            }
            telemetry_sent += 2;
        }

        /* 4. Echo of the last text received (before the image, to keep the round trip short). */
        if (echo_pending) {
            echo_pending = false;
            if (rcl_publish(&echo_pub, &echo_msg, NULL) == RCL_RET_OK) {
                echo_sent++;
            } else {
                count_failure(&echo_failed);
            }
        }

        /* 5. Image: the slow one. A reliable publish returns after the agent acknowledged
         *    every fragment, and nothing else runs meanwhile. */
        if (is_due(now, next_image)) {
            next_image += pdMS_TO_TICKS(FULL_IMAGE_PERIOD_MS);
            if (is_due(now, next_image)) {
                next_image = now + pdMS_TO_TICKS(FULL_IMAGE_PERIOD_MS);
            }

            int64_t time_ns = rmw_uros_epoch_nanos();
            image_msg.header.stamp.sec = (int32_t)(time_ns / 1000000000LL);
            image_msg.header.stamp.nanosec = (uint32_t)(time_ns % 1000000000LL);

            const uint8_t *image = next_image_big ? big_pattern_jpg_start : test_pattern_jpg_start;
            const size_t image_size = next_image_big ? big_size : small_size;
            next_image_big = !next_image_big;

            unsigned chunks_sent = 0;
            int64_t start_us = esp_timer_get_time();
            rcl_ret_t image_ret = publish_image_chunks(&image_pub, &image_msg, image, image_size, &chunks_sent);
            image_last_us = esp_timer_get_time() - start_us;
            image_last_size = image_size;
            if (image_ret == RCL_RET_OK) {
                image_sent++;
            } else {
                ESP_LOGW(TAG, "image publish FAILED (%u byte image, chunk %u, rc = %d, %s) after %" PRId64 " ms",
                         (unsigned)image_size, chunks_sent + 1, (int)image_ret, rcl_get_error_string().str,
                         image_last_us / 1000);
                count_failure(&image_failed);
            }
        }

        /* 6. Status. */
        if (is_due(now, next_status)) {
            next_status = now + pdMS_TO_TICKS(FULL_STATUS_PERIOD_MS);
            ESP_LOGI(TAG, "pose (%.2f, %.2f) yaw %.2f | cmd %s (%.2f m/s, %.2f rad/s) | rx: %" PRIu32 " cmd_vel, %" PRIu32 " text",
                     (double)pose.x, (double)pose.y, (double)pose.yaw, cmd_active ? "active" : "none",
                     (double)cmd_linear_x, (double)cmd_angular_z, cmd_vel_count, text_count);
            ESP_LOGI(TAG, "tx: telemetry %" PRIu32 " ok/%" PRIu32 " failed (worst delay %d ms) | image %" PRIu32 " ok/%" PRIu32 " failed (last %u bytes in %" PRId64 " ms) | echo %" PRIu32 " ok/%" PRIu32 " failed",
                     telemetry_sent - telemetry_failed, telemetry_failed, (int)telemetry_max_late_ms,
                     image_sent, image_failed, (unsigned)image_last_size, image_last_us / 1000, echo_sent, echo_failed);
            telemetry_max_late_ms = 0;
        }

        /* Guarantees the idle task runs even if everything above returned at once. */
        vTaskDelay(1);
    }
}
