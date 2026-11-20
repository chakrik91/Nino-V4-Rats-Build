/*
 * Sirena ESP32-P4 robot firmware: entry point for Nino.
 *
 * Brings the board up, starts the network shared with Perro and Twist
 * (sirena_net: BLE setup, SA hotspot or home Wi-Fi), then the robot: the body,
 * the Sirena Link control channel, media and voice (nino_behaviours).
 */
#include <inttypes.h>

#include "esp_app_desc.h"
#include "esp_chip_info.h"
#include "esp_err.h"
#include "esp_flash.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_psram.h"
#include "nvs_flash.h"
#include "sirena_net.h"

static const char *TAG = "sirena";

/* nino_behaviours overrides this to start the body, Sirena Link, media and voice. */
__attribute__((weak)) esp_err_t sirena_robot_start(void)
{
    return ESP_OK;
}

static void init_nvs(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "NVS partition was truncated or reformatted, erasing");
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);
}

static void report_board(void)
{
    const esp_app_desc_t *app = esp_app_get_description();
    esp_chip_info_t chip;
    esp_chip_info(&chip);
    uint32_t flash_size = 0;
    esp_flash_get_size(NULL, &flash_size);
    const esp_partition_t *running = esp_ota_get_running_partition();

    ESP_LOGI(TAG, "%s %s (IDF %s)", app->project_name, app->version, app->idf_ver);
    ESP_LOGI(TAG, "chip rev v%d.%d, %d cores, flash %" PRIu32 " MB",
             chip.revision / 100, chip.revision % 100, chip.cores, flash_size / (1024 * 1024));
    ESP_LOGI(TAG, "PSRAM %u MB, running from %s",
             (unsigned)(esp_psram_get_size() / (1024 * 1024)), running->label);
    ESP_LOGI(TAG, "free heap: internal %u KB, PSRAM %u KB",
             (unsigned)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024),
             (unsigned)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024));
}

void app_main(void)
{
    init_nvs();
    report_board();

    /* Boot got this far, so keep this image. Later phases move this after a full self-check. */
    esp_ota_mark_app_valid_cancel_rollback();

    /* Wi-Fi and BLE come from the C6. A C6 that does not answer leaves the
     * robot without a network, but the body and the USB console still work. */
    esp_err_t err = sirena_net_start();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "network start failed: %s", esp_err_to_name(err));
    }

    err = sirena_robot_start();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "robot start failed: %s", esp_err_to_name(err));
    }
}
