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

/* Extra port-80 routes. Registered when the HTTP server starts. Bind before nino_net_start(). */
void nino_net_bind_http(esp_err_t (*attach)(void *server));

/* 12 lowercase hex digits, no colons. Zeros until the STA MAC is readable. */
void nino_wifi_sta_mac_hex(char out[13]);

/* True once the STA has an IP. Fills the MAC when out is not NULL. */
bool nino_wifi_sta_ready(char mac_hex[13]);

typedef struct {
    esp_err_t (*read_pcm)(void *mono_pcm, size_t bytes, size_t *got);
} nino_server_mic_ops_t;

/* Mic used by the voice socket. Call before nino_server_link_start(). */
void nino_server_bind_mic(const nino_server_mic_ops_t *ops);

/* Open the control socket to the NiNO server and keep it up. */
void nino_server_link_start(const char *device_id);

/* Open /voice-query. Safe from the console, the wake word, or a control "listen" command. */
void nino_server_link_open_voice(void);

/* True while a voice session owns the microphone. */
bool nino_server_voice_active(void);

/* Save the local URL (wifi_cfg/voice_ws). Reconnects only while mode is local. */
esp_err_t nino_server_set_local_url(const char *url);

/* Save the remote URL (nino_net/remote_ws). Reconnects only while mode is remote. */
esp_err_t nino_server_set_remote_url(const char *url);

/* A private host is stored as local and ignored in remote mode. A public host is stored as remote. */
esp_err_t nino_server_set_voice_url(const char *url);

/* Persist nino_net/mode and open the URL for that mode. Missing mode boots as remote. */
esp_err_t nino_server_set_mode(bool local);

/* True when the saved mode is local. */
bool nino_server_mode_is_local(void);

/* Active voice URL, /ws/device up, and the saved mode (not inferred from the IP). */
void nino_server_link_status(char *url, size_t url_len, bool *control_up, bool *mode_local);

/* After the current queued WAV finishes, open the voice socket. */
void nino_server_note_prompt_ack(void);

/* Play queued app audio. Call only from the body task. */
bool nino_net_pump(void);

/* Hold app audio while a local clip uses the speaker. */
void nino_net_preempt(bool hold);

/* True while an app clip or PCM session still owns the speaker. */
bool nino_net_audio_active(void);
