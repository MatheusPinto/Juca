/**
 * @file    micro_ros_task.h
 * @brief   FreeRTOS task that tests the micro_ros component (Wi-Fi + micro-ROS over UDP).
 *
 * @date    Nov 2026
 * @author  Matheus
 */

#ifndef MICRO_ROS_TASK_H_
#define MICRO_ROS_TASK_H_

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "micro_ros_link.h"

#include <nav_msgs/msg/odometry.h>
#include <sensor_msgs/msg/imu.h>

/**
 * @brief FreeRTOS task entry point of the micro-ROS connectivity test.
 *
 * @details Connects to Wi-Fi, waits for the micro-ROS agent and publishes simulated
 *          `/odom` (nav_msgs/Odometry) and `/imu/data` (sensor_msgs/Imu) at 20 Hz.
 *
 * @param[in] arg Task entry arguments (unused).
 */
portTASK_FUNCTION(micro_ros_task, arg);

/**
 * @brief Fills the constant fields of the odometry and IMU messages: frame ids and covariances.
 *
 * @details Zeroes both messages first. The strings point at static storage, so the messages
 *          can be published for as long as the program runs. Shared with micro_ros_full_task.
 *
 * @param[out] odom Odometry message to initialize.
 * @param[out] imu  IMU message to initialize.
 */
void micro_ros_telemetry_init_messages(nav_msgs__msg__Odometry *odom, sensor_msgs__msg__Imu *imu);

#endif /* MICRO_ROS_TASK_H_ */
