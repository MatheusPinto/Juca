/**
 * @file    micro_ros_image_task.h
 * @brief   FreeRTOS task that tests sending large messages over micro-ROS (a prebuilt JPEG).
 *
 * @date    Nov 2026
 * @author  Matheus
 */

#ifndef MICRO_ROS_IMAGE_TASK_H_
#define MICRO_ROS_IMAGE_TASK_H_

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "micro_ros_link.h"

/**
 * @brief FreeRTOS task entry point of the image publishing test.
 *
 * @details Connects to Wi-Fi and the micro-ROS agent, then publishes a JPEG stored in flash as
 *          `sensor_msgs/msg/CompressedImage` on `/image/compressed`, logging how long each
 *          publication takes.
 *
 * @param[in] arg Task entry arguments (unused).
 */
portTASK_FUNCTION(micro_ros_image_task, arg);

#endif /* MICRO_ROS_IMAGE_TASK_H_ */
