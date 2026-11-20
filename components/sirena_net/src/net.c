#include <stdio.h>

#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "net_private.h"
#include "sirena_profile.h"

static const char *TAG = "sirena_net";

static char s_device_name[32];
static bool s_start_attempted;

const char *sirena_net_device_name(void)
{
    return s_device_name;
}

sirena_net_mode_t sirena_net_mode(void)
{
    sirena_net_status_t status;
    return sirena_net_get_status(&status) == ESP_OK ? status.mode : SIRENA_NET_MODE_SA;
}

static void ble_start_task(void *arg)
{
    (void)arg;
    esp_err_t ble = net_ble_start(s_device_name);
    if (ble != ESP_OK) {
        /* Wi-Fi control still works; only network setup needs BLE. */
        ESP_LOGE(TAG, "BLE setup unavailable: %s", esp_err_to_name(ble));
    }
    vTaskDelete(NULL);
}

esp_err_t sirena_net_start(void)
{
    if (s_start_attempted) return ESP_ERR_INVALID_STATE;
    s_start_attempted = true;
    snprintf(s_device_name, sizeof(s_device_name), "Sirena-%s-%s",
             sirena_profile_type_name(), sirena_profile_short_id());
    ESP_LOGI(TAG, "starting as %s", s_device_name);

    ESP_RETURN_ON_ERROR(net_wifi_init(), TAG, "Wi-Fi init failed");
    net_wifi_log_coprocessor();

    ESP_RETURN_ON_ERROR(net_manager_start(s_device_name), TAG, "manager failed");
    /* Its own task: a C6 that does not answer must not hold up robot control. */
    if (xTaskCreate(ble_start_task, "net_ble_start", 6144, NULL, 4, NULL) != pdPASS) {
        ESP_LOGE(TAG, "BLE setup unavailable: no task");
    }
    return ESP_OK;
}
