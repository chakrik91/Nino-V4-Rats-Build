/*
 * LAN side of the robot: BLE provisioning, Wi-Fi, and the app HTTP API.
 *
 * Audio bytes are queued here. The body task calls nino_net_pump(), which is
 * the only path that opens or writes the speaker.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>

#include "esp_err.h"

typedef struct {
    esp_err_t (*set_volume)(int volume);
    int (*get_volume)(void);
    esp_err_t (*open_pcm)(uint32_t rate_hz);
    esp_err_t (*write_pcm)(const void *stereo_pcm, size_t bytes);
    void (*close_pcm)(void);
} nino_net_audio_ops_t;

/* Register the speaker hooks. Call from the body task before nino_net_start(). */
void nino_net_bind_audio(const nino_net_audio_ops_t *ops);

/* Load saved Wi-Fi credentials and start BLE plus STA. Returns immediately. */
void nino_net_start(void);

/* Play queued app audio. Call only from the body task. */
bool nino_net_pump(void);

/* Hold app audio while a local clip uses the speaker. */
void nino_net_preempt(bool hold);

/* True while an app clip or PCM session still owns the speaker. */
bool nino_net_audio_active(void);
