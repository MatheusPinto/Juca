idf_component_register(SRCS "main.c" "example_tasks/ir_line_task" "example_tasks/threeeyes_task.c" "example_tasks/imu_task.c" "example_tasks/wheel_task.c" "example_tasks/diff_drive_task.c" "example_tasks/micro_ros_task.c" "example_tasks/micro_ros_link.c" "example_tasks/micro_ros_image_task.c" "example_tasks/micro_ros_cmd_task.c" "example_tasks/micro_ros_full_task.c"
                    INCLUDE_DIRS "." "./example_tasks"
                    EMBED_FILES "example_tasks/assets/test_pattern.jpg" "example_tasks/assets/big_pattern.jpg"
                    REQUIRES bdc_motor driver esp_adc esp_timer wheel diff_drive threeeyes mpu6050 micro_ros esp_wifi esp_event esp_netif nvs_flash ir_line)
