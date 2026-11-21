#include "nino_eye.h"
#include "nino_eye_idle.h"
#include "ssd1351.h"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "nino_eye";
static bool s_started;

static void eye_task(void *arg)
{
    (void)arg;
    nino_eye_idle_run(NULL);
    vTaskDelete(NULL);
}

esp_err_t nino_eye_start(void)
{
    if (s_started) {
        return ESP_OK;
    }
    if (ssd1351_init() != ESP_OK) {
        ESP_LOGE(TAG, "ST7735 did not start");
        return ESP_FAIL;
    }
    if (xTaskCreatePinnedToCore(eye_task, "nino_eye", 8192, NULL, 4, NULL, 0) != pdPASS) {
        ESP_LOGE(TAG, "eye task was not created");
        return ESP_FAIL;
    }
    s_started = true;
    ESP_LOGI(TAG, "idle eye ST7735  SCK=%d SDA=%d A0=%d RST=%d CS=%d LED=%d",
             OLED_PIN_SCLK, OLED_PIN_MOSI, OLED_PIN_DC, OLED_PIN_RST, OLED_PIN_CS0, OLED_PIN_BL);
    return ESP_OK;
}
