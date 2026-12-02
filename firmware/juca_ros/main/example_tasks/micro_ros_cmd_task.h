/**
 * @file    micro_ros_cmd_task.h
 * @brief   FreeRTOS task that tests receiving data from the PC over micro-ROS.
 *
 * @date    Nov 2026
 * @author  Matheus
 */

#ifndef MICRO_ROS_CMD_TASK_H_
#define MICRO_ROS_CMD_TASK_H_

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "micro_ros_link.h"

/**
 * @brief FreeRTOS task entry point of the receive test.
 *
 * @details Connects to Wi-Fi and the micro-ROS agent, then listens to:
 *            - `/cmd_vel`      (geometry_msgs/msg/Twist): velocity command, with a timeout;
 *            - `/juca/message` (std_msgs/msg/String): free text, to test arbitrary data.
 *          Everything received is logged. The motors are not touched.
 *
 * @param[in] arg Task entry arguments (unused).
 */
portTASK_FUNCTION(micro_ros_cmd_task, arg);

#endif /* MICRO_ROS_CMD_TASK_H_ */
