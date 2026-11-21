/*
 * ES8311 speaker on the Waveshare ESP32-P4-Module-DEV-KIT.
 * Call only from the task that owns the I2C bus.
 */
#pragma once

#include "driver/i2c_master.h"
#include "esp_err.h"

typedef enum {
    NINO_CLIP_BOOT = 0,
    NINO_CLIP_HELLO,
    NINO_CLIP_DONT_TOUCH,
    NINO_CLIP_OBSTACLE,
    NINO_CLIP_BATTERY,
    NINO_CLIP_OOPS_GETUP,
} nino_clip_t;

esp_err_t nino_speaker_init(i2c_master_bus_handle_t bus);
esp_err_t nino_speaker_play(nino_clip_t clip);

/* Store a level from 0 to 100. Safe to call from the CLI task. */
esp_err_t nino_speaker_set_volume(int volume);

/* Last level stored with nino_speaker_set_volume. */
int nino_speaker_get_volume(void);

/* Write the stored level to the codec. Call only from the I2C task. */
void nino_speaker_apply(void);

/* PCM output for app audio. Call only from the I2C task. */
esp_err_t nino_speaker_open_pcm(uint32_t rate_hz);
esp_err_t nino_speaker_write_pcm(const void *stereo_pcm, size_t bytes);
void nino_speaker_close_pcm(void);

/* Read 16 kHz mono 16-bit PCM from the ES8311 mic. bytes is the buffer size. */
esp_err_t nino_speaker_read_pcm(void *mono_pcm, size_t bytes, size_t *got);

/* True while a local clip is using the codec. */
bool nino_speaker_busy(void);
