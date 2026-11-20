#include <stddef.h>
#include <stdint.h>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nino_mww.h"

extern "C" {
#include "nino_net.h"
#include "nino_speaker.h"
#include "nino_wake.h"
}

static const char *TAG = "nino_wake";

extern const uint8_t ok_nino_tflite_start[] asm("_binary_ok_nino_large_v7_fp16_tflite_start");
extern const uint8_t ok_nino_tflite_end[] asm("_binary_ok_nino_large_v7_fp16_tflite_end");

static void wake_task(void *arg)
{
    (void)arg;
    const size_t chunk = 512;
    int16_t *buf = static_cast<int16_t *>(
        heap_caps_malloc(chunk * sizeof(int16_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    if (buf == nullptr) {
        ESP_LOGE(TAG, "wake buffer was not created");
        vTaskDelete(nullptr);
        return;
    }

    bool held = true;
    bool arm_logged = false;
    int64_t ignore_until_us = 0;
    int64_t quiet_since_us = 0;
    int64_t idle_log_us = 0;
    ESP_LOGI(TAG, "listening for Ok Nino");

    while (true) {
        const bool session = nino_server_voice_active();
        const bool playing = nino_net_audio_active() || nino_speaker_busy();
        if (session || playing || !nino_mww_is_running()) {
            held = true;
            quiet_since_us = 0;
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }
        if (held) {
            held = false;
            nino_mww_set_paused(false);
            nino_mww_rearm();
            /* The farewell has already finished. One second drops the room
             * tail. The previous 8 s started only after the socket was closed. */
            ignore_until_us = esp_timer_get_time() + 1000000LL;
            quiet_since_us = 0;
            arm_logged = false;
        }

        const int64_t now_us = esp_timer_get_time();
        if (now_us < ignore_until_us) {
            size_t dropped = 0;
            (void)nino_speaker_read_pcm(buf, chunk * sizeof(int16_t), &dropped);
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
        if (!arm_logged) {
            arm_logged = true;
            nino_voice_rearm_tick();
            ESP_LOGI(TAG, "Ok Nino ready");
        }
        if (idle_log_us == 0 || now_us - idle_log_us >= 1000000LL) {
            nino_voice_idle_tick();
            idle_log_us = now_us;
        }

        size_t got = 0;
        if (nino_speaker_read_pcm(buf, chunk * sizeof(int16_t), &got) != ESP_OK || got < sizeof(int16_t)) {
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
        const size_t samples = got / sizeof(int16_t);
        uint32_t abs_sum = 0;
        for (size_t i = 0; i < samples; i++) {
            abs_sum += static_cast<uint32_t>(buf[i] < 0 ? -buf[i] : buf[i]);
        }
        const uint32_t mean_abs = abs_sum / static_cast<uint32_t>(samples);
        if (mean_abs >= 1500U) {
            quiet_since_us = 0;
        } else if (quiet_since_us == 0) {
            quiet_since_us = now_us;
        } else if ((now_us - quiet_since_us) > 12000000LL) {
            nino_mww_quiesce();
            quiet_since_us = now_us;
        }

        if (nino_mww_feed_pcm(buf, samples) == ESP_OK && nino_mww_take_detected()) {
            ESP_LOGI(TAG, "Ok Nino, opening the server conversation");
            nino_mww_set_paused(true);
            nino_voice_on_wake();
            held = true;
        }
        /* One tick for the idle task. A tight model loop trips the watchdog. */
        vTaskDelay(1);
    }
}

void nino_wake_start(void)
{
    const size_t model_bytes = static_cast<size_t>(ok_nino_tflite_end - ok_nino_tflite_start);
    if (model_bytes < 100) {
        ESP_LOGE(TAG, "ok_nino_large_v7_fp16.tflite is missing from the build");
        return;
    }
    /* Same cutoff, window, step, and arena the demo uses for this fp16 model. */
    esp_err_t err = nino_mww_start(ok_nino_tflite_start, model_bytes, 0.50f, 8, 10, 2600000);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Ok Nino wake did not start");
        return;
    }
    if (xTaskCreatePinnedToCore(wake_task, "nino_wake", 16384, nullptr, 4, nullptr, 0) != pdPASS) {
        ESP_LOGE(TAG, "wake task was not created");
        nino_mww_stop();
        return;
    }
    ESP_LOGI(TAG, "On-device Ok Nino wake ready");
}
