/*
 * SPDX-FileCopyrightText: 2021-2022 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Unlicense OR CC0-1.0
 */

#include "diff_drive_task.h"
#include "driver/gpio.h"
#include "driver/mcpwm_cap.h"
#include "driver/pulse_cnt.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_log.h"
#include "esp_private/esp_clk.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/projdefs.h"
#include "freertos/task.h"
#include "hal/gpio_types.h"
#include "imu_task.h"
#include "ir_line_task.h"
#include "micro_ros_cmd_task.h"
#include "micro_ros_full_task.h"
#include "micro_ros_image_task.h"
#include "micro_ros_task.h"
#include "threeeyes_task.h"
#include "wheel.h"
#include "wheel_task.h"
#include <inttypes.h>

// #define THREE_EYES_TASK
// #define IMU_TASK
// #define WHEEL_CTRL_TASK
// #define IR_LINE_TASK
// #define DIFF_DRIVE_TASK
// #define MICRO_ROS_TASK
// #define MICRO_ROS_IMAGE_TASK
// #define MICRO_ROS_CMD_TASK
#define MICRO_ROS_FULL_TASK

// The micro-ROS library supports a single session and node: enable at most ONE
// of the four above.
#if (defined(MICRO_ROS_TASK) + defined(MICRO_ROS_IMAGE_TASK) +                 \
     defined(MICRO_ROS_CMD_TASK) + defined(MICRO_ROS_FULL_TASK)) > 1
#error                                                                         \
    "Enable only one micro-ROS task (MICRO_ROS_TASK, MICRO_ROS_IMAGE_TASK, MICRO_ROS_CMD_TASK, MICRO_ROS_FULL_TASK): the library supports a single session."
#endif

void app_main(void) {

#ifdef THREE_EYES_TASK
    xTaskCreate(threeeyes_task,
                "threeeyes",
                configMINIMAL_STACK_SIZE*3,
                NULL,
                5,
                NULL);
#endif

#ifdef DIFF_DRIVE_TASK
  xTaskCreate(diff_drive_ctrl_task, "diff_drive", configMINIMAL_STACK_SIZE * 3,
              NULL, 5, NULL);
#endif

#ifdef IMU_TASK
    xTaskCreate(imu_task,
                "imu",
                configMINIMAL_STACK_SIZE*3,
                NULL,
                5,
                NULL);
#endif

#ifdef WHEEL_CTRL_TASK
  xTaskCreate(wheel_ctrl_task, "wheel", configMINIMAL_STACK_SIZE * 3, NULL, 5,
              NULL);
#endif

#ifdef IR_LINE_TASK
    xTaskCreate(ir_line_task,
                "line",
                configMINIMAL_STACK_SIZE*3,
                NULL,
                5,
                NULL);
#endif

#ifdef MICRO_ROS_TASK
  xTaskCreate(micro_ros_task, "micro_ros", MICRO_ROS_TASK_STACK_SIZE, NULL, 5,
              NULL);
#endif

#ifdef MICRO_ROS_IMAGE_TASK
  xTaskCreate(micro_ros_image_task, "micro_ros_img", MICRO_ROS_TASK_STACK_SIZE,
              NULL, 5, NULL);
#endif

#ifdef MICRO_ROS_CMD_TASK
  xTaskCreate(micro_ros_cmd_task, "micro_ros_cmd", MICRO_ROS_TASK_STACK_SIZE,
              NULL, 5, NULL);
#endif

#ifdef MICRO_ROS_FULL_TASK
  xTaskCreate(micro_ros_full_task, "micro_ros_full", MICRO_ROS_TASK_STACK_SIZE,
              NULL, 5, NULL);
#endif

  for (;;) {
    vTaskSuspend(NULL);
  }
}