/**
 * @file    micro_ros_link.c
 * @brief   Shared start-up of the micro-ROS example tasks. See micro_ros_link.h.
 *
 * @details Wi-Fi credentials and the agent address come from Kconfig
 *          (idf.py menuconfig -> "Juca micro-ROS & Wi-Fi Configuration"), never from this file.
 *
 * @date    Nov 2026
 * @author  Matheus
 */

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "nvs_flash.h"

#include <rmw_microros/rmw_microros.h>

#include "micro_ros_link.h"

/** @brief Timeout of each ping to the agent, in milliseconds. */
#define MICRO_ROS_AGENT_PING_TIMEOUT_MS 1000
/** @brief Timeout of the clock synchronization with the agent, in milliseconds. */
#define MICRO_ROS_TIME_SYNC_TIMEOUT_MS  1000

static const char *TAG = "MICRO_ROS_LINK";

#define WIFI_CONNECTED_BIT BIT0
static EventGroupHandle_t wifi_event_group;

/** @brief Aborts @ref micro_ros_link_open when a mandatory rcl/rclc call fails. */
#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if (temp_rc != RCL_RET_OK) { ESP_LOGE(TAG, "Failed status on line %d: %d.", __LINE__, (int)temp_rc); return false; } }

/* ============================================================================
 *                          WI-FI (station mode)
 * ==========================================================================*/

static void wifi_event_handler(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data)
{
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        wifi_event_sta_disconnected_t *d = (wifi_event_sta_disconnected_t *)event_data;
        ESP_LOGW(TAG, "Wi-Fi disconnected (reason %d, rssi %d). Reconnecting...",
                 d->reason, d->rssi);
        xEventGroupClearBits(wifi_event_group, WIFI_CONNECTED_BIT);
        esp_wifi_connect();
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        ESP_LOGI(TAG, "Connected to AP. IP: " IPSTR, IP2STR(&event->ip_info.ip));
        xEventGroupSetBits(wifi_event_group, WIFI_CONNECTED_BIT);
    }
}

/** @brief Starts the Wi-Fi station and blocks until the robot gets an IP address. */
static void wifi_init_sta(void)
{
    /* The Wi-Fi driver stores its calibration data in NVS. */
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    wifi_event_group = xEventGroupCreate();
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, NULL));

    wifi_config_t wifi_config = {
        .sta = {
            .ssid = CONFIG_ESP_WIFI_SSID,
            .password = CONFIG_ESP_WIFI_PASSWORD,
            .threshold.authmode = WIFI_AUTH_WPA2_PSK,
        },
    };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());

    ESP_LOGI(TAG, "Waiting for Wi-Fi connection to \"%s\"...", CONFIG_ESP_WIFI_SSID);
    xEventGroupWaitBits(wifi_event_group, WIFI_CONNECTED_BIT, pdFALSE, pdFALSE, portMAX_DELAY);
}

/* ============================================================================
 *                          SESSION AND NODE
 * ==========================================================================*/

bool micro_ros_link_open(micro_ros_link_t *link, const char *node_name)
{
    /* 1. Network: nothing below works without an IP address. */
    wifi_init_sta();

    /* 2. Tell the middleware where the agent is (UDP, IPv4). */
    link->allocator = rcl_get_default_allocator();
    rcl_init_options_t init_options = rcl_get_zero_initialized_init_options();
    RCCHECK(rcl_init_options_init(&init_options, link->allocator));

    rmw_init_options_t *rmw_options = rcl_init_options_get_rmw_init_options(&init_options);
    RCCHECK(rmw_uros_options_set_udp_address(CONFIG_MICRO_ROS_AGENT_IP, CONFIG_MICRO_ROS_AGENT_PORT, rmw_options));

    /* 3. Wait for the agent BEFORE creating the session: rclc_support_init_with_options()
     *    fails right away when nobody answers. */
    while (rmw_uros_ping_agent_options(MICRO_ROS_AGENT_PING_TIMEOUT_MS, 1, rmw_options) != RMW_RET_OK) {
        ESP_LOGW(TAG, "Waiting for micro-ROS agent at %s:%s...", CONFIG_MICRO_ROS_AGENT_IP, CONFIG_MICRO_ROS_AGENT_PORT);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    ESP_LOGI(TAG, "Agent found. Creating node \"%s\"...", node_name);

    /* 4. Session and node. */
    RCCHECK(rclc_support_init_with_options(&link->support, 0, NULL, &init_options, &link->allocator));
    link->node = rcl_get_zero_initialized_node();
    RCCHECK(rclc_node_init_default(&link->node, node_name, "", &link->support));

    /* 5. Clock: the ESP32 has no wall time, so the stamps come from the agent's clock.
     *    A failure only makes the stamps wrong, so it is not fatal. */
    if (rmw_uros_sync_session(MICRO_ROS_TIME_SYNC_TIMEOUT_MS) != RMW_RET_OK) {
        ESP_LOGW(TAG, "Clock synchronization with the agent failed; time stamps will be wrong.");
    }

    return true;
}
