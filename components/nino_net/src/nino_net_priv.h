#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "esp_http_server.h"
#include "nino_net.h"

#define NINO_WIFI_IDLE 0
#define NINO_WIFI_CONNECTING 1
#define NINO_WIFI_CONNECTED 2
#define NINO_WIFI_FAILED 3

typedef struct {
    char name[49];
    char ssid[33];
    char ip[16];
    char mdns_host[48];
    char firmware[32];
    int volume;
    int wifi_state;
    bool connected;
} nino_bot_info_t;

void nino_bot_info(nino_bot_info_t *out);
esp_err_t nino_wifi_apply(const char *ssid, const char *password);
esp_err_t nino_device_name_set(const char *name);
esp_err_t nino_volume_set(int volume);

esp_err_t nino_http_start(void);

/* Media identity (nino_media_key.c): made once, kept in NVS, given to the app over BLE. */
esp_err_t nino_media_key_start(void);
void nino_media_key_cert(const uint8_t **der, size_t *len);
void nino_media_key_private(const uint8_t **der, size_t *len);
bool nino_media_key_allows(httpd_req_t *req);
void nino_http_ws_audio_send(const char *json);

void nino_stream_prepare(void);
void nino_stream_bind(const nino_net_audio_ops_t *ops);
esp_err_t nino_stream_set_volume(int volume);
int nino_stream_get_volume(void);
bool nino_stream_ready(void);

esp_err_t nino_wav_enqueue(const uint8_t *wav, size_t len, bool gapless);
void nino_stream_pause(void);
void nino_stream_resume(void);
void nino_wav_stop(void);
void nino_wav_status(bool *playing, bool *paused, bool *suspended, int *queued);

esp_err_t nino_ws_start(uint32_t rate, int channels, int bits);
esp_err_t nino_ws_feed(const uint8_t *pcm, size_t len);
void nino_ws_stop(void);
void nino_ws_finish(void);
void nino_ws_status_json(char *out, size_t out_len);
