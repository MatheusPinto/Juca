/**
 * @file    micro_ros_image_task.c
 * @brief   Large-message test of the micro_ros component: publishes a prebuilt JPEG.
 *
 * @details There is no camera. A JPEG file stored in flash (assets/big_pattern.jpg, embedded
 *          with EMBED_FILES in main/CMakeLists.txt) is published once per second as
 *          `sensor_msgs/msg/CompressedImage` on `/image/compressed`. For every image the task
 *          logs the size, how long the publication took and the resulting throughput, so it
 *          shows how much data the Wi-Fi + agent path really carries.
 *
 *          The image is never copied to RAM: the message points at the flash copy, and the
 *          micro-ROS stream copies it into its output buffer while serializing.
 *
 *          CHUNKING: the largest message the precompiled library can send is limited by its
 *          output buffer (MTU 1400 x history 16 = 22,400 bytes, a little less in practice). The
 *          image here (assets/big_pattern.jpg, 1280x960) is several times that, so the task
 *          splits it into chunks of MICRO_ROS_IMAGE_CHUNK_BYTES and publishes each one as its
 *          own CompressedImage on the same topic, one after the other. All chunks of one image
 *          share the same header.stamp, and `format` carries the position:
 *
 *              format = "jpeg;chunk=<i>/<n>;total=<bytes>"      (i from 1 to n)
 *
 *          The PC joins them back with tools/micro_ros_image_reassemble.py. A plain
 *          `ros2 topic echo` shows the chunks, but an image viewer will not decode them until
 *          they are reassembled. If a chunk fails, the rest of that image is skipped.
 *
 *          To test another image, replace assets/big_pattern.jpg (any baseline JPEG). Flash
 *          is the limit then: the app partition is 1 MB, see the README.
 *
 * @date    Nov 2026
 * @author  Matheus
 */

#include <stdio.h>
#include <string.h>
#include <inttypes.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rmw_microros/rmw_microros.h>

#include <sensor_msgs/msg/compressed_image.h>

#include "micro_ros_link.h"
#include "micro_ros_image_task.h"

/* ============================================================================
 *                          TEST PARAMETERS
 * ==========================================================================*/

/** @brief Name of the ROS 2 node created by the robot. */
#define MICRO_ROS_IMAGE_NODE_NAME       "juca_image_node"
/** @brief Topic the image is published on. */
#define MICRO_ROS_IMAGE_TOPIC           "image/compressed"
/** @brief Time between two publications, in milliseconds. */
#define MICRO_ROS_IMAGE_PERIOD_MS       1000
/** @brief Bytes of the image sent in each message. Must stay below the ~22,400 bytes of the library's output buffer. */
#define MICRO_ROS_IMAGE_CHUNK_BYTES     16000
/** @brief Capacity of the `format` string that describes each chunk. */
#define MICRO_ROS_IMAGE_FORMAT_CAPACITY 48

static const char *TAG = "MICRO_ROS_IMG";

/* The JPEG, embedded by EMBED_FILES "example_tasks/assets/big_pattern.jpg". */
extern const uint8_t big_pattern_jpg_start[] asm("_binary_big_pattern_jpg_start");
extern const uint8_t big_pattern_jpg_end[]   asm("_binary_big_pattern_jpg_end");

/** @brief Aborts the task when a mandatory rcl/rclc call fails. */
#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if (temp_rc != RCL_RET_OK) { ESP_LOGE(TAG, "Failed status on line %d: %d. Aborting.", __LINE__, (int)temp_rc); vTaskDelete(NULL); } }

portTASK_FUNCTION(micro_ros_image_task, arg)
{
    (void)arg;

    /* Wi-Fi, agent, session, node and clock (shared by all micro-ROS examples). */
    micro_ros_link_t link;
    if (!micro_ros_link_open(&link, MICRO_ROS_IMAGE_NODE_NAME)) {
        vTaskDelete(NULL);
    }

    /* Reliable publisher: only reliable streams can fragment a message larger than the MTU. */
    rcl_publisher_t image_pub = rcl_get_zero_initialized_publisher();
    RCCHECK(rclc_publisher_init_default(&image_pub, &link.node,
                                        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, CompressedImage),
                                        MICRO_ROS_IMAGE_TOPIC));

    /* Message: a ROS string or sequence only POINTS at its storage, it owns no memory. */
    static char frame_id[] = "camera";
    static char format[MICRO_ROS_IMAGE_FORMAT_CAPACITY];
    static sensor_msgs__msg__CompressedImage image_msg;
    memset(&image_msg, 0, sizeof(image_msg));

    image_msg.header.frame_id.data = frame_id;
    image_msg.header.frame_id.size = strlen(frame_id);
    image_msg.header.frame_id.capacity = sizeof(frame_id);
    image_msg.format.data = format;
    image_msg.format.capacity = sizeof(format);

    const uint8_t *image = big_pattern_jpg_start;
    const size_t image_size = (size_t)(big_pattern_jpg_end - big_pattern_jpg_start);
    const unsigned chunk_count = (unsigned)((image_size + MICRO_ROS_IMAGE_CHUNK_BYTES - 1) / MICRO_ROS_IMAGE_CHUNK_BYTES);

    ESP_LOGI(TAG, "Publishing %u byte JPEG on /%s every %d ms, in %u chunks of up to %d bytes",
             (unsigned)image_size, MICRO_ROS_IMAGE_TOPIC, MICRO_ROS_IMAGE_PERIOD_MS,
             chunk_count, MICRO_ROS_IMAGE_CHUNK_BYTES);

    TickType_t last_wake_time = xTaskGetTickCount();
    uint32_t sent = 0;
    uint32_t failed = 0;

    for (;;) {
        vTaskDelayUntil(&last_wake_time, pdMS_TO_TICKS(MICRO_ROS_IMAGE_PERIOD_MS));

        /* One stamp for the whole image: the PC groups the chunks by it. */
        int64_t time_ns = rmw_uros_epoch_nanos();
        image_msg.header.stamp.sec = (int32_t)(time_ns / 1000000000LL);
        image_msg.header.stamp.nanosec = (uint32_t)(time_ns % 1000000000LL);

        int64_t start_us = esp_timer_get_time();
        rcl_ret_t ret = RCL_RET_OK;
        unsigned chunk_done = 0;

        for (size_t offset = 0; offset < image_size && ret == RCL_RET_OK; offset += MICRO_ROS_IMAGE_CHUNK_BYTES) {
            size_t length = image_size - offset;
            if (length > MICRO_ROS_IMAGE_CHUNK_BYTES) {
                length = MICRO_ROS_IMAGE_CHUNK_BYTES;
            }
            int format_length = snprintf(format, sizeof(format), "jpeg;chunk=%u/%u;total=%u",
                                         chunk_done + 1, chunk_count, (unsigned)image_size);
            image_msg.format.size = (size_t)format_length;
            /* The cast drops const: serialization only reads, so pointing at flash is safe. */
            image_msg.data.data = (uint8_t *)(image + offset);
            image_msg.data.size = length;
            image_msg.data.capacity = length;

            /* Reliable publish: returns after the agent acknowledged every fragment (or timed out). */
            ret = rcl_publish(&image_pub, &image_msg, NULL);
            if (ret == RCL_RET_OK) {
                chunk_done++;
            }
        }
        int64_t elapsed_us = esp_timer_get_time() - start_us;

        if (ret == RCL_RET_OK) {
            sent++;
            ESP_LOGI(TAG, "image #%" PRIu32 ": %u bytes in %u chunks, %" PRId64 " ms (%.1f KB/s) | ok: %" PRIu32 " failed: %" PRIu32,
                     sent + failed, (unsigned)image_size, chunk_done, elapsed_us / 1000,
                     (double)image_size / 1024.0 / ((double)elapsed_us / 1e6), sent, failed);
        } else {
            failed++;
            ESP_LOGW(TAG, "image #%" PRIu32 ": chunk %u/%u FAILED (rc = %d, %s) after %" PRId64 " ms | ok: %" PRIu32 " failed: %" PRIu32,
                     sent + failed, chunk_done + 1, chunk_count, (int)ret, rcl_get_error_string().str,
                     elapsed_us / 1000, sent, failed);
            /* An error left set would be reported again, stale, by the next failure. */
            rcl_reset_error();
        }
    }
}
