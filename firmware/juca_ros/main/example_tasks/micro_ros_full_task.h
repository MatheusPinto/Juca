/**
 * @file    micro_ros_full_task.h
 * @brief   FreeRTOS task that publishes telemetry and an image AND receives commands, in one micro-ROS node.
 *
 * @date    Nov 2026
 * @author  Matheus
 */

#ifndef MICRO_ROS_FULL_TASK_H_
#define MICRO_ROS_FULL_TASK_H_

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "micro_ros_link.h"

/**
 * @brief FreeRTOS task entry point of the combined micro-ROS test.
 *
 * @details Publishes (all simulated, no hardware is touched):
 *            - `/odom`             (nav_msgs/msg/Odometry) and `/imu/data` (sensor_msgs/msg/Imu), 20 Hz;
 *            - `/image/compressed` (sensor_msgs/msg/CompressedImage), a JPEG stored in flash, every 2 s;
 *            - `/juca/echo`        (std_msgs/msg/String), a copy of every text received.
 *          Receives:
 *            - `/cmd_vel`      (geometry_msgs/msg/Twist): the simulated robot follows it, with a timeout;
 *            - `/juca/message` (std_msgs/msg/String): free text, echoed back on `/juca/echo`.
 *
 * @param[in] arg Task entry arguments (unused).
 */
portTASK_FUNCTION(micro_ros_full_task, arg);

#endif /* MICRO_ROS_FULL_TASK_H_ */
