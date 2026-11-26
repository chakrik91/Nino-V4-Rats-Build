/*
 * LAN side of the robot: BLE provisioning, Wi-Fi, and the app HTTP API.
 *
 * Audio bytes are queued here. The body task calls nino_net_pump(), which is
 * the only path that opens or writes the speaker.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

typedef struct {
    int16_t raw;
    int16_t raw_span;
    int32_t adc_mv;
    int32_t battery_mv;
    uint8_t percent;
} nino_battery_sample_t;

/* Pack voltage on GPIO 20. Implemented in nino_behaviours. */
esp_err_t nino_battery_adc_read(nino_battery_sample_t *out);

/* NULL when the divider reading looks like a connected pack. */
const char *nino_battery_absent_reason(const nino_battery_sample_t *sample);

/* Actions the app may list and play. "walk front" is last. */
size_t nino_action_app_count(void);
const char *nino_action_app_name(size_t index);

/* Queue one action for the motion console. "walk front" renews a 1 s lease. */
esp_err_t nino_action_app_play(const char *name);

/* Drop a queued action and end walk front. A pose already playing runs out. */
esp_err_t nino_action_app_stop(void);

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

/* Current radio mode, AP address, STA address, saved SSID, and whether the STA has an IP. */
void nino_wifi_link_status(char *mode, size_t mode_len, char *ap_ip, size_t ap_len,
                           char *sta_ip, size_t sta_len, char *ssid, size_t ssid_len,
                           bool *sta_connected);

/* Save the station name and password, then join. An open network uses an empty password. */
esp_err_t nino_wifi_connect(const char *ssid, const char *password);

/* ap, sta, or both. The softAP name is ESP32_P4_CAM. */
esp_err_t nino_wifi_set_mode(const char *mode);

/* Leave the station. The saved name is kept. */
esp_err_t nino_wifi_disconnect(void);

/* Clear the saved station, boot the softAP, and restart. */
esp_err_t nino_wifi_setup(void);

typedef struct {
    esp_err_t (*read_pcm)(void *mono_pcm, size_t bytes, size_t *got);
    /* Drop queued samples when a listen opens. NULL when the mic has no queue. */
    void (*flush)(void);
    /* Mean-absolute floor for one 20 ms frame. NULL keeps the codec floor. */
    int (*speech_floor)(void);
    /* Divide the frame by this before ESP-SR VAD. NULL or 1 leaves it. */
    int (*vad_divisor)(void);
    /* Scale tick rejection with the capture gain. NULL means 1. */
    int (*level_boost)(void);
} nino_server_mic_ops_t;

/* Mic used by the voice socket. Call before nino_server_link_start(). */
void nino_server_bind_mic(const nino_server_mic_ops_t *ops);

/* Open the control socket to the NiNO server and keep it up. */
void nino_server_link_start(const char *device_id);

/* Open /voice-query. Safe from the console, the wake word, or a control "listen" command. */
void nino_server_link_open_voice(void);

/* Wake word hit: count the turn and open the voice socket. */
void nino_voice_on_wake(void);

/* Once a second while Ok Nino is armed and a voice URL is configured. */
void nino_voice_idle_tick(void);

/* After a session, when the wake word may be scored again. */
void nino_voice_rearm_tick(void);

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
