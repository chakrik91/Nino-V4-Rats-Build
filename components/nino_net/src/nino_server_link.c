/*
 * Outbound NiNO server link. Two WebSocket clients on HP0:
 *   /ws/device  stays up (hello, heartbeat, JPEG up, play_wav / music / OTA down)
 *   /voice-query opens for one conversation (ready, one WAV per utterance, TTS back)
 * Speaker bytes are only queued. The body task is the one that writes the codec.
 */
#include "nino_net_priv.h"

#include <stdarg.h>
#include <inttypes.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "lwip/inet.h"
#include "lwip/sockets.h"

#include "sdkconfig.h"

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "cam_stream.h"
#include "esp_app_desc.h"
#include "esp_crt_bundle.h"
#include "esp_heap_caps.h"
#include "esp_netif.h"
#include "esp_http_client.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_random.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_vad.h"
#include "esp_websocket_client.h"
#include "nvs.h"
#include "psa/crypto.h"

static const char *TAG = "nino_link";

#define WAV_MAX          (384 * 1024)
#define JPEG_MAX         (512 * 1024)
#define UTT_MAX_PCM      (16000 * 10 * 2)
#define UTT_MIN_PCM      1600
#define FRAME_SAMPLES    320
#define FRAME_MS         20
/* Same listen rules as the demo. A click is not a question. */
#define SPEECH_START_FRAMES 10
#define STRONG_MULT      3
#define SILENCE_SETS     3
#define EOU_DEFAULT_MS   750
#define EOU_MIN_MS       500
#define EOU_MAX_MS       1500
#define EOU_MARGIN_MS    350
#define PREROLL_FRAMES   20
/* Ungained floor, clamped like the demo (1–220). The USB mic replaces this. */
#define SPEECH_FLOOR     120
#define ENERGY_MIN       1
#define ENERGY_MAX       220
#define VOICED_NEED_MS   200
#define SPEECH_MAX_MS    10000
#define WAIT_SPEECH_US   30000000LL
#define GREET_DISCARD_MS 1200
#define REPLY_DISCARD_MS 500
/* Inside the server's 90 s LAN / 300 s remote idle limit. */
#define HEARTBEAT_US     15000000LL
#define LINK_STACK       20480
#define MIC_STACK        8192
#define DISCOVERY_STACK  5120
#define URL_MAX          160

#ifndef CONFIG_NINO_REMOTE_HOST
#define CONFIG_NINO_REMOTE_HOST ""
#endif
#ifndef CONFIG_NINO_REMOTE_PORT
#define CONFIG_NINO_REMOTE_PORT 8000
#endif
#ifndef CONFIG_NINO_LOCAL_PORT
#define CONFIG_NINO_LOCAL_PORT 8000
#endif

enum {
    CAP_IDLE = 0,
    CAP_LISTEN = 1,
};

static SemaphoreHandle_t s_mu;
static SemaphoreHandle_t s_voice_mu;
static nino_server_mic_ops_t s_mic;
static bool s_started;

static char s_mac[13];
static char s_local_url[URL_MAX];
static char s_remote_url[URL_MAX];
static char s_stored[URL_MAX];
static int s_url_gen;
static int s_applied_gen;
static char s_scheme[8];
static char s_host[128];
static int s_port;
static bool s_mode_local;
static char s_session[16];
static uint32_t s_voice_turn;
static volatile bool s_rearm_pending;
static bool s_await_greet;
static int s_log_end;
static int s_log_stream;
static char s_log_eye[32];
static int s_slice_n;
static unsigned s_slice_ms;
static int s_discard_ms;

static esp_websocket_client_handle_t s_dev;
static volatile bool s_dev_up;
static volatile bool s_dev_dead;
static int64_t s_dev_dead_us;
static int64_t s_dev_started_us;
static int64_t s_dev_retry_us;
static int64_t s_dev_pause_us;
static volatile bool s_hello_pending;
static int64_t s_last_hb_us;
static int64_t s_last_jpeg_us;
static uint8_t *s_jpeg;
static size_t s_jpeg_len;
static uint32_t s_jpeg_seq;
static bool s_jpeg_pending;
static int s_jpeg_sent;
static bool s_cam_logged;

static esp_websocket_client_handle_t s_voice;
static volatile bool s_voice_up;
static volatile bool s_voice_dead;
static int64_t s_voice_dead_us;
static int64_t s_voice_started_us;
static int64_t s_voice_retry_us;
static int64_t s_voice_pause_us;
static volatile bool s_want_voice;
static volatile int s_voice_req;
static int s_voice_req_seen;
static volatile bool s_send_ready;

static volatile int s_cap_mode;
static volatile bool s_barge_arm;
static volatile bool s_goodbye;
static int64_t s_goodbye_us;
static bool s_goodbye_saw;
/* True only after the farewell WAV itself is queued, not a clip already playing. */
static bool s_farewell_have;
static int64_t s_farewell_play_us;
static volatile bool s_end_session;
/* Play the farewell, then drop the voice socket and wait for Ok Nino. */
static volatile bool s_farewell;
static volatile bool s_tts_end;
static volatile bool s_arm_listen;
static int64_t s_arm_listen_us;
static volatile bool s_reply_audio;
static volatile bool s_listen_when_idle;
static volatile bool s_no_relisten;

static uint8_t *s_wav;
static int s_wav_size;
static int s_wav_got;
static bool s_wav_on;
static bool s_wav_gapless;
static bool s_wav_ack;
static char s_dev_text[1280];
static int s_dev_text_len;
static uint8_t s_dev_op;

static uint8_t *s_reply;
static int s_reply_got;
static bool s_reply_gapless;
static char s_voice_text[1280];
static int s_voice_text_len;
static uint8_t s_voice_op;

static volatile bool s_prompt_ack;
static volatile bool s_prompt_saw;
static int64_t s_prompt_us;

static volatile bool s_vol_report;
static int s_vol_percent;
static volatile bool s_battery_req;
static volatile bool s_nack;

static volatile int s_wake_energy = SPEECH_FLOOR;
static int64_t s_discard_until_us;
static bool s_greet_listen = true;
static vad_handle_t s_vad;
static volatile int s_continue_energy = SPEECH_FLOOR;

static int clamp_energy(int energy)
{
    if (energy < ENERGY_MIN) {
        return ENERGY_MIN;
    }
    if (energy > ENERGY_MAX) {
        return ENERGY_MAX;
    }
    return energy;
}

static int wav_bytes_owed(void);

static void voice_log(uint32_t turn, const char *stage, const char *fmt, ...)
{
    char detail[220];
    detail[0] = '\0';
    if (fmt != NULL && fmt[0] != '\0') {
        va_list ap;
        va_start(ap, fmt);
        vsnprintf(detail, sizeof detail, fmt, ap);
        va_end(ap);
    }
    if (detail[0] != '\0') {
        ESP_LOG_LEVEL(ESP_LOG_INFO, "voice_ast", "NINO VOICE | turn=%" PRIu32 " | %-8s | %s",
                      turn, stage, detail);
    } else {
        ESP_LOG_LEVEL(ESP_LOG_INFO, "voice_ast", "NINO VOICE | turn=%" PRIu32 " | %-8s |",
                      turn, stage);
    }
}

static volatile bool s_music_run;
static volatile bool s_music_abort;
static int s_music_gen;
static char s_music_url[256];

static volatile bool s_ota_run;
static char s_ota_url[256];
static char s_ota_sha[80];
static int s_ota_size;

static void lock(void)
{
    if (s_mu != NULL) {
        xSemaphoreTake(s_mu, portMAX_DELAY);
    }
}

static void unlock(void)
{
    if (s_mu != NULL) {
        xSemaphoreGive(s_mu);
    }
}

static int voice_send_text(const char *text)
{
    if (s_voice_mu == NULL || text == NULL) {
        return -1;
    }
    xSemaphoreTake(s_voice_mu, portMAX_DELAY);
    esp_websocket_client_handle_t client = s_voice;
    int n = -1;
    if (client != NULL && esp_websocket_client_is_connected(client)) {
        n = esp_websocket_client_send_text(client, text, (int)strlen(text), pdMS_TO_TICKS(4000));
    }
    xSemaphoreGive(s_voice_mu);
    return n;
}

static int voice_send_bin(const uint8_t *data, size_t len)
{
    if (s_voice_mu == NULL || data == NULL || len == 0) {
        return -1;
    }
    xSemaphoreTake(s_voice_mu, portMAX_DELAY);
    esp_websocket_client_handle_t client = s_voice;
    int n = -1;
    if (client != NULL && esp_websocket_client_is_connected(client)) {
        n = esp_websocket_client_send_bin(client, (const char *)data, (int)len, pdMS_TO_TICKS(10000));
    }
    xSemaphoreGive(s_voice_mu);
    return n;
}

static int dev_send_text(const char *text)
{
    if (s_dev == NULL || !esp_websocket_client_is_connected(s_dev) || text == NULL) {
        return -1;
    }
    return esp_websocket_client_send_text(s_dev, text, (int)strlen(text), pdMS_TO_TICKS(4000));
}

static bool playback_busy(void)
{
    bool playing = false;
    bool paused = false;
    int queued = 0;
    nino_wav_status(&playing, &paused, NULL, &queued);
    return playing || paused || queued > 0;
}

static void wr16(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xff);
    p[1] = (uint8_t)((v >> 8) & 0xff);
}

static void wr32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xff);
    p[1] = (uint8_t)((v >> 8) & 0xff);
    p[2] = (uint8_t)((v >> 16) & 0xff);
    p[3] = (uint8_t)((v >> 24) & 0xff);
}

static uint16_t rd16(const uint8_t *p)
{
    return (uint16_t)(p[0] | (p[1] << 8));
}

static uint32_t rd32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void write_wav_header(uint8_t *h, uint32_t pcm_bytes, uint32_t rate, uint16_t channels)
{
    uint16_t bits = 16;
    uint32_t byte_rate = rate * channels * (bits / 8);
    uint16_t block = (uint16_t)(channels * (bits / 8));
    memcpy(h, "RIFF", 4);
    wr32(h + 4, 36 + pcm_bytes);
    memcpy(h + 8, "WAVE", 4);
    memcpy(h + 12, "fmt ", 4);
    wr32(h + 16, 16);
    wr16(h + 20, 1);
    wr16(h + 22, channels);
    wr32(h + 24, rate);
    wr32(h + 28, byte_rate);
    wr16(h + 32, block);
    wr16(h + 34, bits);
    memcpy(h + 36, "data", 4);
    wr32(h + 40, pcm_bytes);
}

static const char *json_value(const char *json, const char *key)
{
    char pat[48];
    snprintf(pat, sizeof pat, "\"%s\"", key);
    const char *p = strstr(json, pat);
    if (p == NULL) {
        return NULL;
    }
    p += strlen(pat);
    while (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r') {
        p++;
    }
    if (*p != ':') {
        return NULL;
    }
    p++;
    while (*p == ' ' || *p == '\t' || *p == '\n' || *p == '\r') {
        p++;
    }
    return p;
}

static bool json_str(const char *json, const char *key, char *out, size_t out_len)
{
    const char *p = json_value(json, key);
    if (p == NULL || *p != '"' || out_len == 0) {
        return false;
    }
    p++;
    size_t n = 0;
    while (*p != '\0' && *p != '"') {
        if (*p == '\\' && p[1] != '\0') {
            p++;
        }
        if (n + 1 >= out_len) {
            return false;
        }
        out[n++] = *p++;
    }
    out[n] = '\0';
    return *p == '"';
}

static bool json_int(const char *json, const char *key, int *out)
{
    const char *p = json_value(json, key);
    if (p == NULL) {
        return false;
    }
    char *end = NULL;
    long v = strtol(p, &end, 10);
    if (end == p) {
        return false;
    }
    *out = (int)v;
    return true;
}

static bool json_bool(const char *json, const char *key, bool *out)
{
    const char *p = json_value(json, key);
    if (p == NULL) {
        return false;
    }
    if (strncmp(p, "true", 4) == 0) {
        *out = true;
        return true;
    }
    if (strncmp(p, "false", 5) == 0) {
        *out = false;
        return true;
    }
    return false;
}

static bool type_is(const char *json, const char *name)
{
    char got[32];
    if (!json_str(json, "type", got, sizeof got)) {
        return false;
    }
    return strcmp(got, name) == 0;
}

static bool mac_ok(const char *mac)
{
    if (mac == NULL) {
        return false;
    }
    bool nonzero = false;
    for (int i = 0; i < 12; i++) {
        char c = mac[i];
        if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'))) {
            return false;
        }
        if (c != '0') {
            nonzero = true;
        }
    }
    return mac[12] == '\0' && nonzero;
}

static bool host_is_private(const char *host)
{
    if (strcmp(host, "localhost") == 0) {
        return true;
    }
    unsigned a = 0;
    unsigned b = 0;
    unsigned c = 0;
    unsigned d = 0;
    char tail = 0;
    if (sscanf(host, "%u.%u.%u.%u%c", &a, &b, &c, &d, &tail) != 4) {
        return false;
    }
    if (a > 255 || b > 255 || c > 255 || d > 255) {
        return false;
    }
    if (a == 10 || a == 127) {
        return true;
    }
    if (a == 192 && b == 168) {
        return true;
    }
    if (a == 172 && b >= 16 && b <= 31) {
        return true;
    }
    return false;
}

static bool parse_base(const char *in)
{
    s_scheme[0] = '\0';
    s_host[0] = '\0';
    s_port = CONFIG_NINO_SERVER_PORT;
    if (in == NULL || in[0] == '\0') {
        return false;
    }
    const char *p = in;
    snprintf(s_scheme, sizeof s_scheme, "ws");
    if (strncmp(p, "wss://", 6) == 0) {
        snprintf(s_scheme, sizeof s_scheme, "wss");
        s_port = 443;
        p += 6;
    } else if (strncmp(p, "ws://", 5) == 0) {
        p += 5;
    } else if (strncmp(p, "https://", 8) == 0) {
        snprintf(s_scheme, sizeof s_scheme, "wss");
        s_port = 443;
        p += 8;
    } else if (strncmp(p, "http://", 7) == 0) {
        p += 7;
    }
    size_t n = 0;
    while (*p != '\0' && *p != ':' && *p != '/' && *p != '?' && n + 1 < sizeof s_host) {
        s_host[n++] = *p++;
    }
    s_host[n] = '\0';
    if (*p == ':') {
        s_port = atoi(p + 1);
    }
    if (s_host[0] == '\0' || s_port < 1 || s_port > 65535) {
        s_host[0] = '\0';
        return false;
    }
    return true;
}

static void strip_query(char *url)
{
    char *query = strchr(url, '?');
    if (query != NULL) {
        *query = '\0';
    }
}

static bool copy_url(const char *url, char *dst, size_t dst_len)
{
    if (url == NULL || dst == NULL || dst_len < 8) {
        return false;
    }
    while (*url == ' ' || *url == '\t') {
        url++;
    }
    size_t n = strlen(url);
    if (n == 0 || n >= dst_len) {
        return false;
    }
    for (size_t i = 0; i < n; i++) {
        if ((unsigned char)url[i] <= ' ') {
            return false;
        }
    }
    memcpy(dst, url, n + 1);
    strip_query(dst);
    return dst[0] != '\0';
}

static bool url_host(const char *url, char *host, size_t host_len)
{
    if (url == NULL || host == NULL || host_len == 0) {
        return false;
    }
    const char *p = url;
    const char *sep = strstr(url, "://");
    if (sep != NULL) {
        p = sep + 3;
    }
    size_t n = 0;
    while (*p != '\0' && *p != ':' && *p != '/' && *p != '?' && n + 1 < host_len) {
        host[n++] = *p++;
    }
    host[n] = '\0';
    return n > 0;
}

static bool url_host_is_private(const char *url)
{
    char host[128];
    if (!url_host(url, host, sizeof host)) {
        return false;
    }
    return host_is_private(host);
}

static esp_err_t nvs_write(const char *ns, const char *key, const char *value)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open(ns, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        return err;
    }
    err = nvs_set_str(handle, key, value != NULL ? value : "");
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);
    return err;
}

static void nvs_read(const char *ns, const char *key, char *dst, size_t dst_len)
{
    dst[0] = '\0';
    nvs_handle_t handle;
    if (nvs_open(ns, NVS_READONLY, &handle) != ESP_OK) {
        return;
    }
    size_t len = dst_len;
    if (nvs_get_str(handle, key, dst, &len) != ESP_OK) {
        dst[0] = '\0';
    }
    nvs_close(handle);
    if (dst_len > 0) {
        dst[dst_len - 1] = '\0';
    }
}

/* Caller holds the link lock. */
static void fill_active(char *dst, size_t dst_len)
{
    dst[0] = '\0';
    if (s_mode_local) {
        snprintf(dst, dst_len, "%s", s_local_url);
        return;
    }
    if (s_remote_url[0] != '\0') {
        snprintf(dst, dst_len, "%s", s_remote_url);
        return;
    }
    if (CONFIG_NINO_REMOTE_HOST[0] == '\0') {
        return;
    }
    if (CONFIG_NINO_REMOTE_PORT == 80) {
        snprintf(dst, dst_len, "ws://%s/voice-query", CONFIG_NINO_REMOTE_HOST);
    } else {
        snprintf(dst, dst_len, "ws://%s:%d/voice-query",
                 CONFIG_NINO_REMOTE_HOST, CONFIG_NINO_REMOTE_PORT);
    }
}

static void publish_active(void)
{
    char next[URL_MAX];
    lock();
    fill_active(next, sizeof next);
    if (strcmp(s_stored, next) != 0) {
        snprintf(s_stored, sizeof s_stored, "%s", next);
        s_url_gen++;
    }
    unlock();
}

static void load_stored_url(void)
{
    char local[URL_MAX];
    char remote[URL_MAX];
    char mode[12];
    nvs_read("wifi_cfg", "voice_ws", local, sizeof local);
    if (local[0] == '\0') {
        nvs_read("nino_net", "voice_ws", local, sizeof local);
        if (local[0] != '\0') {
            nvs_write("wifi_cfg", "voice_ws", local);
        }
    }
    nvs_read("nino_net", "remote_ws", remote, sizeof remote);
    nvs_read("nino_net", "mode", mode, sizeof mode);
    lock();
    snprintf(s_local_url, sizeof s_local_url, "%s", local);
    snprintf(s_remote_url, sizeof s_remote_url, "%s", remote);
    s_mode_local = strcmp(mode, "local") == 0;
    fill_active(s_stored, sizeof s_stored);
    if (s_url_gen == 0) {
        s_url_gen = 1;
    }
    unlock();
    ESP_LOGI(TAG, "server mode %s local %s remote %s active %s",
             s_mode_local ? "local" : "remote",
             s_local_url[0] != '\0' ? s_local_url : "(none)",
             s_remote_url[0] != '\0' ? s_remote_url : "(none)",
             s_stored[0] != '\0' ? s_stored : "(none)");
}

static void destroy_dev(void);
static void destroy_voice(void);
static void discovery_task(void *arg);

static bool apply_url(void)
{
    char copy[sizeof s_stored];
    int gen = 0;
    lock();
    gen = s_url_gen;
    snprintf(copy, sizeof copy, "%s", s_stored);
    unlock();
    if (gen == s_applied_gen && s_host[0] != '\0') {
        return true;
    }
    if (gen != s_applied_gen) {
        s_music_abort = true;
        destroy_voice();
        destroy_dev();
        s_applied_gen = gen;
    }
    return parse_base(copy);
}

static void on_ws(void *arg, esp_event_base_t base, int32_t id, void *event_data);

static esp_websocket_client_handle_t open_ws(const char *url, void *kind)
{
    bool voice = (intptr_t)kind == 2;
    esp_websocket_client_config_t cfg = {
        .uri = url,
        .disable_auto_reconnect = true,
        .disable_pingpong_discon = true,
        .reconnect_timeout_ms = 10000,
        .buffer_size = voice ? 65536 : 24576,
        .ping_interval_sec = voice ? 30 : 20,
        .network_timeout_ms = voice ? 300000 : 30000,
        .task_stack = voice ? 12288 : 8192,
        .task_prio = 5,
        .task_core_id_set = true,
        .task_core_id = 0,
    };
    if (strncmp(url, "wss://", 6) == 0) {
        cfg.crt_bundle_attach = esp_crt_bundle_attach;
    }
    esp_websocket_client_handle_t client = esp_websocket_client_init(&cfg);
    if (client == NULL) {
        return NULL;
    }
    esp_websocket_register_events(client, WEBSOCKET_EVENT_ANY, on_ws, kind);
    if (esp_websocket_client_start(client) != ESP_OK) {
        esp_websocket_client_destroy(client);
        return NULL;
    }
    return client;
}

static void destroy_dev(void)
{
    esp_websocket_client_handle_t client = s_dev;
    s_dev = NULL;
    s_dev_up = false;
    s_hello_pending = false;
    if (client != NULL) {
        esp_websocket_client_stop(client);
        esp_websocket_client_destroy(client);
    }
    free(s_wav);
    s_wav = NULL;
    s_wav_on = false;
}

static void destroy_voice(void)
{
    esp_websocket_client_handle_t client = NULL;
    if (s_voice_mu != NULL) {
        xSemaphoreTake(s_voice_mu, portMAX_DELAY);
        client = s_voice;
        s_voice = NULL;
        s_voice_up = false;
        xSemaphoreGive(s_voice_mu);
    }
    s_cap_mode = CAP_IDLE;
    s_barge_arm = false;
    s_send_ready = false;
    s_reply_got = 0;
    if (client != NULL) {
        esp_websocket_client_stop(client);
        esp_websocket_client_destroy(client);
    }
}

static void close_voice(void)
{
    int req = s_voice_req;
    s_want_voice = false;
    s_goodbye = false;
    s_goodbye_us = 0;
    s_goodbye_saw = false;
    s_farewell_have = false;
    s_farewell_play_us = 0;
    s_end_session = false;
    s_farewell = false;
    s_tts_end = false;
    s_arm_listen = false;
    s_greet_listen = true;
    s_listen_when_idle = false;
    s_no_relisten = false;
    s_reply_audio = false;
    s_rearm_pending = s_voice_turn > 0;
    s_jpeg_pending = false;
    s_cam_logged = false;
    cam_stream_set_session_active(false);
    destroy_voice();
    if (s_voice_req != req) {
        s_want_voice = true;
    }
    ESP_LOGI(TAG, "voice socket closed");
}

static void ensure_device(void)
{
    int64_t now = esp_timer_get_time();
    if (s_dev_pause_us != 0 && now < s_dev_pause_us) {
        return;
    }
    if (s_dev == NULL) {
        if (s_dev_retry_us != 0 && now - s_dev_retry_us < 3000000) {
            return;
        }
        char url[320];
        snprintf(url, sizeof url, "%s://%s:%d/ws/device?device_id=%s&mode=%s",
                 s_scheme, s_host, s_port, s_mac, s_mode_local ? "local" : "remote");
        ESP_LOGI(TAG, "control %s", url);
        s_dev_dead = false;
        s_dev_started_us = now;
        s_dev = open_ws(url, (void *)1);
        if (s_dev == NULL) {
            s_dev_retry_us = now;
            ESP_LOGW(TAG, "control socket did not start");
        }
        return;
    }
    if (!s_dev_up) {
        if (!s_dev_dead || s_dev_dead_us == 0 || now - s_dev_dead_us < 8000000) {
            return;
        }
        ESP_LOGW(TAG, "control socket down, reconnecting");
        destroy_dev();
        s_dev_retry_us = 0;
    }
}

static void begin_farewell(const char *why)
{
    bool first = !s_farewell;
    s_farewell = true;
    s_end_session = true;
    s_no_relisten = true;
    s_cap_mode = CAP_IDLE;
    s_arm_listen = false;
    s_listen_when_idle = false;
    s_tts_end = false;
    /* A clip already in the speaker is the previous answer. Wait for the
     * farewell WAV that follows this message, then play it, then close. */
    if (first) {
        s_goodbye_us = esp_timer_get_time();
        s_goodbye_saw = false;
        s_farewell_have = false;
        s_farewell_play_us = 0;
    }
    ESP_LOGI(TAG, "session ending (%s)", why);
}

/* The farewell clip may still be queued after the server drops the voice socket. */
static void service_farewell(void)
{
    bool busy = playback_busy();
    int64_t now = esp_timer_get_time();
    if (s_goodbye_us == 0) {
        s_goodbye_us = now;
    }
    if (!s_farewell_have) {
        /* The clip follows the goodbye JSON at once. Still assembling means
         * another piece is on the way. Otherwise do not sit for 15 s. */
        int64_t wait_us = wav_bytes_owed() > 0 ? 8000000LL : 2500000LL;
        if (now - s_goodbye_us > wait_us) {
            ESP_LOGI(TAG, "farewell finished without audio, waiting for Ok Nino");
            close_voice();
        }
        return;
    }
    if (s_reply_gapless && !s_tts_end) {
        if (busy) {
            s_goodbye_saw = true;
        }
        return;
    }
    if (busy) {
        s_goodbye_saw = true;
        return;
    }
    /* Queued, and the speaker has since gone idle. If that clip never showed
     * as busy, still leave after a few seconds so wake can start again. */
    if (s_goodbye_saw || (s_farewell_play_us != 0 && now - s_farewell_play_us > 3000000)) {
        voice_log(s_voice_turn, "SESSION", "ended after TTS id=%s", s_session);
        ESP_LOGI(TAG, "farewell finished, waiting for Ok Nino");
        close_voice();
    }
}

static void ensure_voice(void)
{
    if (s_farewell || !s_want_voice || !s_dev_up) {
        return;
    }
    int64_t now = esp_timer_get_time();
    if (s_voice_pause_us != 0 && now < s_voice_pause_us) {
        return;
    }
    if (s_voice == NULL) {
        if (s_voice_retry_us != 0 && now - s_voice_retry_us < 3000000) {
            return;
        }
        if (s_voice_req != s_voice_req_seen || s_session[0] == '\0') {
            snprintf(s_session, sizeof s_session, "%08lx", (unsigned long)esp_random());
            s_voice_req_seen = s_voice_req;
            s_goodbye = false;
            s_goodbye_us = 0;
            s_goodbye_saw = false;
            s_farewell_have = false;
            s_farewell_play_us = 0;
            s_end_session = false;
            s_farewell = false;
            s_tts_end = false;
            s_arm_listen = false;
            s_greet_listen = true;
            s_listen_when_idle = false;
            s_no_relisten = false;
            s_reply_audio = false;
            s_cap_mode = CAP_IDLE;
        }
        char url[512];
        snprintf(url, sizeof url,
                 "%s://%s:%d/voice-query?device_id=%s&stream=1&session_id=%s&turn=1"
                 "&device_wake=1&local_vad=1&tts_stream=1",
                 s_scheme, s_host, s_port, s_mac, s_session);
        ESP_LOGI(TAG, "voice %s", url);
        ESP_LOGI("nino_vws", "connecting %s", url);
        s_voice_dead = false;
        s_voice_started_us = now;
        esp_websocket_client_handle_t client = open_ws(url, (void *)2);
        if (client == NULL) {
            s_voice_retry_us = now;
            ESP_LOGW(TAG, "voice socket did not start");
            voice_log(s_voice_turn, "FAIL", "stage=ws_open err=no_client");
            return;
        }
        xSemaphoreTake(s_voice_mu, portMAX_DELAY);
        s_voice = client;
        xSemaphoreGive(s_voice_mu);
        return;
    }
    if (!s_voice_up) {
        if (!s_voice_dead || s_voice_dead_us == 0 || now - s_voice_dead_us < 8000000) {
            return;
        }
        ESP_LOGW(TAG, "voice socket down, reconnecting");
        destroy_voice();
        s_voice_retry_us = 0;
    }
}

static bool begin_listen(void)
{
    if (voice_send_text("{\"type\":\"listen\"}") <= 0) {
        return false;
    }
    s_cap_mode = CAP_LISTEN;
    s_barge_arm = false;
    int drop_ms = s_greet_listen ? GREET_DISCARD_MS : REPLY_DISCARD_MS;
    s_greet_listen = false;
    s_discard_ms = drop_ms;
    s_discard_until_us = esp_timer_get_time() + (int64_t)drop_ms * 1000;
    voice_log(s_voice_turn, "MIC", "server mic_open — blue listen");
    ESP_LOGI(TAG, "mic open, dropping %d ms of speaker tail", drop_ms);
    return true;
}

static void service_device_io(void)
{
    if (s_dev == NULL || !s_dev_up) {
        return;
    }
    int64_t now = esp_timer_get_time();
    if (s_hello_pending) {
        int volume = nino_stream_get_volume();
        if (volume < 0) {
            volume = 70;
        }
        const esp_app_desc_t *app = esp_app_get_description();
        const char *fw = (app != NULL && app->version[0] != '\0') ? app->version : "0";
        char msg[220];
        snprintf(msg, sizeof msg,
                 "{\"type\":\"hello\",\"device_id\":\"%s\",\"mode\":\"%s\",\"fw\":\"%s\",\"volume\":%d,\"wake_energy\":%d}",
                 s_mac, s_mode_local ? "local" : "remote", fw, volume, (int)s_wake_energy);
        if (dev_send_text(msg) > 0) {
            s_hello_pending = false;
            s_last_hb_us = now;
            ESP_LOGI(TAG, "hello %s mode %s", s_mac, s_mode_local ? "local" : "remote");
        }
    }
    if (s_last_hb_us != 0 && now - s_last_hb_us >= HEARTBEAT_US) {
        nino_battery_sample_t sample = {0};
        bool batt_ok = nino_battery_adc_read(&sample) == ESP_OK;
        char hb[192];
        int n = snprintf(hb, sizeof hb,
                         "{\"type\":\"heartbeat\",\"battery_status\":{\"ok\":%s,\"percent\":%u,"
                         "\"battery_mv\":%ld,\"mv\":%ld,\"raw\":%d}}",
                         batt_ok ? "true" : "false",
                         batt_ok ? (unsigned)sample.percent : 0,
                         batt_ok ? (long)sample.battery_mv : 0,
                         batt_ok ? (long)sample.battery_mv : 0,
                         batt_ok ? (int)sample.raw : 0);
        if (n > 0 && n < (int)sizeof hb && dev_send_text(hb) > 0) {
            s_last_hb_us = now;
        }
    }
    if (s_vol_report) {
        char msg[64];
        snprintf(msg, sizeof msg, "{\"type\":\"volume_status\",\"percent\":%d}", s_vol_percent);
        if (dev_send_text(msg) > 0) {
            s_vol_report = false;
        }
    }
    if (s_battery_req) {
        nino_battery_sample_t sample = {0};
        bool ok = nino_battery_adc_read(&sample) == ESP_OK;
        char msg[160];
        snprintf(msg, sizeof msg,
                 "{\"type\":\"battery_status\",\"ok\":%s,\"percent\":%u,"
                 "\"battery_mv\":%ld,\"mv\":%ld,\"raw\":%d}",
                 ok ? "true" : "false",
                 ok ? (unsigned)sample.percent : 0,
                 ok ? (long)sample.battery_mv : 0,
                 ok ? (long)sample.battery_mv : 0,
                 ok ? (int)sample.raw : 0);
        if (dev_send_text(msg) > 0) {
            s_battery_req = false;
        }
    }
    if (s_nack) {
        if (dev_send_text("{\"type\":\"play_wav_nack\",\"error\":\"size\"}") > 0) {
            s_nack = false;
        }
    }
    if (!cam_stream_session_is_active() || !cam_stream_is_streaming()) {
        return;
    }
    if (s_last_jpeg_us != 0 && now - s_last_jpeg_us < 500000) {
        return;
    }
    s_last_jpeg_us = now;
    if (s_jpeg == NULL) {
        s_jpeg = heap_caps_malloc(JPEG_MAX, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    }
    if (s_jpeg == NULL) {
        return;
    }
    if (!s_jpeg_pending) {
        size_t len = 0;
        if (!cam_stream_copy_latest(s_jpeg, JPEG_MAX, &len, &s_jpeg_seq)) {
            return;
        }
        s_jpeg_len = len;
        s_jpeg_pending = true;
    }
    if (s_jpeg_len < 4 || s_jpeg[0] != 0xff || s_jpeg[1] != 0xd8 ||
        s_jpeg[s_jpeg_len - 2] != 0xff || s_jpeg[s_jpeg_len - 1] != 0xd9) {
        s_jpeg_pending = false;
        return;
    }
    int n = esp_websocket_client_send_bin(s_dev, (const char *)s_jpeg, (int)s_jpeg_len, pdMS_TO_TICKS(2000));
    if (n > 0) {
        s_jpeg_pending = false;
        s_jpeg_sent++;
        bool first = !s_cam_logged;
        if (first) {
            s_cam_logged = true;
            voice_log(s_voice_turn, "CAMERA", "streaming");
        }
        if (first || (s_jpeg_sent % 20) == 0) {
            ESP_LOGI(TAG, "jpeg %u bytes", (unsigned)s_jpeg_len);
        }
    }
}

static void service_prompt(void)
{
    if (!s_prompt_ack) {
        return;
    }
    bool busy = playback_busy();
    int64_t now = esp_timer_get_time();
    if (busy) {
        s_prompt_saw = true;
    }
    if (s_prompt_saw && !busy) {
        s_prompt_ack = false;
        s_want_voice = true;
        s_voice_req++;
        ESP_LOGI(TAG, "prompt finished, opening voice");
        return;
    }
    if (!s_prompt_saw && s_prompt_us != 0 && now - s_prompt_us > 2000000) {
        s_prompt_ack = false;
        s_want_voice = true;
        s_voice_req++;
    }
}

static void service_voice_state(void)
{
    if (s_farewell) {
        service_farewell();
        return;
    }
    if (s_voice == NULL || !s_voice_up) {
        return;
    }
    if (s_send_ready) {
        cam_stream_set_session_active(true);
        if (voice_send_text("{\"type\":\"ready\"}") > 0) {
            s_send_ready = false;
            s_await_greet = true;
            voice_log(s_voice_turn, "READY", "center hold — waiting GREET");
            ESP_LOGI(TAG, "voice ready");
        }
    }
    bool busy = playback_busy();
    int64_t now = esp_timer_get_time();
    if (s_goodbye) {
        if (s_goodbye_us == 0) {
            s_goodbye_us = now;
        }
        if (busy) {
            s_goodbye_saw = true;
        }
        if ((s_goodbye_saw && !busy) || (!busy && now - s_goodbye_us > 20000000)) {
            close_voice();
        }
        return;
    }
    if (s_arm_listen && s_reply_audio && !busy) {
        if (s_end_session || s_no_relisten) {
            s_arm_listen = false;
            s_reply_audio = false;
            close_voice();
        } else if (begin_listen()) {
            s_arm_listen = false;
            s_reply_audio = false;
        }
        return;
    }
    if (s_arm_listen && !s_reply_audio && s_arm_listen_us != 0 && now - s_arm_listen_us > 10000000) {
        if (s_end_session || s_no_relisten) {
            s_arm_listen = false;
            close_voice();
        } else if (begin_listen()) {
            s_arm_listen = false;
        }
        return;
    }
    if (s_listen_when_idle && !busy && !s_arm_listen) {
        if (s_end_session || s_no_relisten) {
            s_listen_when_idle = false;
            close_voice();
        } else if (begin_listen()) {
            s_listen_when_idle = false;
        }
        return;
    }
    if (s_tts_end && !busy) {
        if (s_end_session || s_no_relisten) {
            s_tts_end = false;
            close_voice();
        } else if (begin_listen()) {
            s_tts_end = false;
        }
    }
}

static void keepalive(void)
{
    char mac[13];
    if (!nino_wifi_sta_ready(mac) || !mac_ok(mac)) {
        return;
    }
    memcpy(s_mac, mac, sizeof s_mac);
    if (!apply_url() || !mac_ok(s_mac)) {
        return;
    }
    ensure_device();
    service_device_io();
    service_prompt();
    ensure_voice();
    service_voice_state();
}

static void abandon_wav(void)
{
    free(s_wav);
    s_wav = NULL;
    s_wav_on = false;
    s_wav_got = 0;
}

static void arm_wav(int size, bool gapless, bool ack)
{
    abandon_wav();
    if (size < 1 || size > WAV_MAX) {
        s_nack = true;
        ESP_LOGW(TAG, "play_wav size %d rejected", size);
        return;
    }
    s_wav = heap_caps_malloc((size_t)size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (s_wav == NULL) {
        s_wav = malloc((size_t)size);
    }
    if (s_wav == NULL) {
        s_nack = true;
        return;
    }
    s_wav_size = size;
    s_wav_got = 0;
    s_wav_gapless = gapless;
    s_wav_ack = ack;
    s_wav_on = true;
    ESP_LOGI(TAG, "play_wav %d bytes", size);
}

static void finish_wav(void)
{
    bool ack = s_wav_ack;
    bool gapless = s_wav_gapless;
    uint8_t *wav = s_wav;
    int size = s_wav_size;
    s_wav = NULL;
    s_wav_on = false;
    esp_err_t err = nino_wav_enqueue(wav, (size_t)size, gapless);
    free(wav);
    if (err == ESP_OK && ack) {
        s_prompt_saw = false;
        s_prompt_us = esp_timer_get_time();
        s_prompt_ack = true;
    } else if (err != ESP_OK) {
        ESP_LOGW(TAG, "play_wav queue %s", esp_err_to_name(err));
    }
}

static void append_wav(const uint8_t *data, int len)
{
    if (!s_wav_on || s_wav == NULL || len <= 0) {
        return;
    }
    int room = s_wav_size - s_wav_got;
    if (len > room) {
        len = room;
    }
    if (len > 0) {
        memcpy(s_wav + s_wav_got, data, (size_t)len);
        s_wav_got += len;
    }
    if (s_wav_got >= s_wav_size) {
        finish_wav();
    }
}

static void log_eye(const char *json, const char *key)
{
    char eye[32];
    if (json_str(json, key, eye, sizeof eye)) {
        ESP_LOGI(TAG, "eye %s", eye);
    }
}

static void handle_device_text(const char *json)
{
    if (type_is(json, "play_wav")) {
        int size = 0;
        bool stream = false;
        bool ack = false;
        json_int(json, "size", &size);
        json_bool(json, "stream", &stream);
        json_bool(json, "prompt_ack", &ack);
        log_eye(json, "eye");
        arm_wav(size, stream, ack);
        return;
    }
    if (s_wav_on) {
        ESP_LOGW(TAG, "play_wav abandoned");
        abandon_wav();
    }
    if (type_is(json, "volume")) {
        int percent = -1;
        if (json_int(json, "percent", &percent)) {
            if (nino_volume_set(percent) != ESP_OK) {
                ESP_LOGW(TAG, "volume %d rejected", percent);
            }
        }
        int volume = nino_stream_get_volume();
        if (volume < 0) {
            volume = 70;
        }
        s_vol_percent = volume;
        s_vol_report = true;
        return;
    }
    if (type_is(json, "battery")) {
        s_battery_req = true;
        return;
    }
    if (type_is(json, "eye")) {
        log_eye(json, "expression");
        return;
    }
    if (type_is(json, "listen")) {
        s_goodbye = false;
        s_end_session = false;
        s_want_voice = true;
        s_voice_req++;
        ESP_LOGI(TAG, "listen command");
        return;
    }
    if (type_is(json, "music_play")) {
        char url[sizeof s_music_url];
        if (!json_str(json, "url", url, sizeof url)) {
            ESP_LOGW(TAG, "music_play missing url");
            return;
        }
        lock();
        snprintf(s_music_url, sizeof s_music_url, "%s", url);
        s_music_gen++;
        s_music_abort = false;
        s_music_run = true;
        unlock();
        return;
    }
    if (type_is(json, "music_stop")) {
        lock();
        s_music_abort = true;
        s_music_gen++;
        s_music_run = false;
        unlock();
        nino_wav_stop();
        ESP_LOGI(TAG, "music stop");
        return;
    }
    if (type_is(json, "ota")) {
        char url[sizeof s_ota_url];
        char sha[sizeof s_ota_sha];
        int size = 0;
        sha[0] = '\0';
        if (!json_str(json, "url", url, sizeof url)) {
            ESP_LOGW(TAG, "ota missing url");
            return;
        }
        json_str(json, "sha256", sha, sizeof sha);
        json_int(json, "size", &size);
        lock();
        snprintf(s_ota_url, sizeof s_ota_url, "%s", url);
        snprintf(s_ota_sha, sizeof s_ota_sha, "%s", sha);
        s_ota_size = size;
        s_music_abort = true;
        s_ota_run = true;
        unlock();
        return;
    }
    if (type_is(json, "wake_energy")) {
        int energy = 0;
        if (json_int(json, "energy", &energy) && energy > 0) {
            s_wake_energy = clamp_energy(energy);
            ESP_LOGI(TAG, "wake energy %d", (int)s_wake_energy);
        }
        return;
    }
    if (type_is(json, "continue_energy")) {
        int energy = 0;
        if (json_int(json, "energy", &energy) && energy > 0) {
            s_continue_energy = clamp_energy(energy);
            ESP_LOGI(TAG, "continue energy %d", (int)s_continue_energy);
        }
        return;
    }
    if (type_is(json, "face_track")) {
        bool enabled = false;
        json_bool(json, "enabled", &enabled);
        ESP_LOGI(TAG, "face track %s", enabled ? "on" : "off");
        return;
    }
    if (type_is(json, "servo_360")) {
        ESP_LOGI(TAG, "servo_360 ignored");
    }
}

static void handle_voice_text(const char *json)
{
    bool end_session = false;
    json_bool(json, "end_session", &end_session);
    log_eye(json, "eye_expression");
    if (type_is(json, "reply")) {
        bool stream = false;
        bool mic_open = false;
        bool cont = false;
        bool has_mic = json_bool(json, "mic_open", &mic_open);
        bool has_cont = json_bool(json, "continue_listen", &cont);
        bool again = !(has_mic || has_cont) || mic_open || cont;
        json_bool(json, "tts_stream", &stream);
        s_reply_gapless = stream;
        s_cap_mode = CAP_IDLE;
        if (end_session) {
            again = false;
        }
        s_no_relisten = !again;
        s_log_end = end_session ? 1 : 0;
        s_log_stream = stream ? 1 : 0;
        s_log_eye[0] = '\0';
        json_str(json, "eye_expression", s_log_eye, sizeof s_log_eye);
        s_slice_n = 0;
        s_slice_ms = 0;
        ESP_LOGI(TAG, "reply end_session=%d mic_open=%d continue=%d stream=%d",
                 end_session ? 1 : 0, mic_open ? 1 : 0, cont ? 1 : 0, stream ? 1 : 0);
        /* end_session is the close. Both listen flags false means the same:
         * play this clip, then wait for the wake word. The control socket stays. */
        if (!again) {
            begin_farewell(end_session ? "goodbye" : "mic closed");
            return;
        }
        if (!stream) {
            s_arm_listen = true;
            s_arm_listen_us = esp_timer_get_time();
            s_reply_audio = false;
        }
        return;
    }
    if (type_is(json, "tts_end")) {
        s_tts_end = true;
        if (s_slice_n >= 2) {
            voice_log(s_voice_turn, "REPLY", "opening joined %d slices %u ms",
                      s_slice_n, s_slice_ms);
        }
        s_slice_n = 0;
        s_slice_ms = 0;
        if (end_session) {
            begin_farewell("goodbye");
        }
        return;
    }
    if (type_is(json, "skip")) {
        s_cap_mode = CAP_IDLE;
        bool mic_open = false;
        json_bool(json, "mic_open", &mic_open);
        voice_log(s_voice_turn, "SKIP", "end_session=%d mic_open=%d",
                  end_session ? 1 : 0, (mic_open || !end_session) ? 1 : 0);
        if (end_session) {
            begin_farewell("goodbye");
        } else {
            s_listen_when_idle = true;
        }
    }
}

static void take_text(char *buf, int *len, int cap, const esp_websocket_event_data_t *ev, bool voice)
{
    if (ev->payload_offset == 0) {
        *len = 0;
    }
    int n = ev->data_len;
    if (n < 0) {
        n = 0;
    }
    if (*len + n >= cap) {
        n = cap - 1 - *len;
    }
    if (n > 0 && ev->data_ptr != NULL) {
        memcpy(buf + *len, ev->data_ptr, (size_t)n);
        *len += n;
        buf[*len] = '\0';
    }
    int end = ev->payload_offset + ev->data_len;
    if (ev->payload_len <= 0 || end >= ev->payload_len) {
        if (voice) {
            handle_voice_text(buf);
        } else {
            handle_device_text(buf);
        }
        *len = 0;
    }
}

/* Bytes still needed for the WAV already in s_reply. 0 means it is not a
 * split file (or the header is not in yet). The server sends one WAV as
 * several binary messages, 32 KB each; only the first starts with RIFF. */
static int wav_bytes_owed(void)
{
    if (s_reply == NULL || s_reply_got < 12 || memcmp(s_reply, "RIFF", 4) != 0 ||
        memcmp(s_reply + 8, "WAVE", 4) != 0) {
        return 0;
    }
    uint32_t sz = rd32(s_reply + 4);
    if (sz < 36 || sz > (uint32_t)WAV_MAX - 8) {
        return 0;
    }
    int total = (int)sz + 8;
    if (s_reply_got >= total) {
        return 0;
    }
    return total - s_reply_got;
}

static void queue_reply_wav(void)
{
    if (s_reply == NULL || s_reply_got < 44 || memcmp(s_reply, "RIFF", 4) != 0) {
        s_reply_got = 0;
        return;
    }
    int use = s_reply_got;
    if (s_reply_got >= 12 && memcmp(s_reply + 8, "WAVE", 4) == 0) {
        uint32_t sz = rd32(s_reply + 4);
        if (sz >= 36 && sz <= (uint32_t)WAV_MAX - 8) {
            int total = (int)sz + 8;
            if (use > total) {
                use = total;
            }
        }
    }
    esp_err_t err = nino_wav_enqueue(s_reply, (size_t)use, s_reply_gapless);
    if (err == ESP_OK) {
        s_reply_audio = true;
        s_barge_arm = !s_farewell;
        if (s_farewell) {
            s_farewell_have = true;
            if (s_farewell_play_us == 0) {
                s_farewell_play_us = esp_timer_get_time();
            }
            s_goodbye_saw = playback_busy();
        }
        {
            const char *eye = s_log_eye[0] != '\0' ? s_log_eye : "idle";
            unsigned play_ms = use > 44 ? (unsigned)((use - 44) / 32) : 0;
            if (s_farewell) {
                voice_log(s_voice_turn, "GOODBYE", "bytes=%d end_session=1", use);
            } else if (s_await_greet) {
                voice_log(s_voice_turn, "GREET", "bytes=%d end_session=%d eye=%s stream=%d",
                          use, s_log_end, eye, s_log_stream);
                s_await_greet = false;
            } else {
                voice_log(s_voice_turn, "REPLY", "bytes=%d end_session=%d eye=%s stream=%d",
                          use, s_log_end, eye, s_log_stream);
            }
            if (s_log_stream) {
                s_slice_n++;
                s_slice_ms += play_ms;
            }
        }
        ESP_LOGI(TAG, "reply wav %d bytes", use);
    } else {
        ESP_LOGW(TAG, "reply queue %s (%d bytes)", esp_err_to_name(err), use);
    }
    s_reply_got = 0;
}

static void take_voice_bin(const esp_websocket_event_data_t *ev)
{
    if (ev->data_ptr == NULL || ev->data_len <= 0) {
        return;
    }
    if (s_reply == NULL) {
        s_reply = heap_caps_malloc(WAV_MAX, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        s_reply_got = 0;
    }
    if (s_reply == NULL) {
        return;
    }
    bool more_of_frame = false;
    if (ev->payload_offset == 0) {
        bool next_riff = ev->data_len >= 12 && memcmp(ev->data_ptr, "RIFF", 4) == 0;
        if (wav_bytes_owed() > 0 && !next_riff) {
            /* Next piece of the WAV already started. */
        } else {
            if (s_reply_got >= 44) {
                queue_reply_wav();
            }
            s_reply_got = 0;
        }
    }
    int room = WAV_MAX - s_reply_got;
    int n = ev->data_len;
    if (n > room) {
        ESP_LOGW(TAG, "reply wav dropped, %d bytes does not fit", s_reply_got + ev->data_len);
        s_reply_got = 0;
        return;
    }
    if (n > 0) {
        memcpy(s_reply + s_reply_got, ev->data_ptr, (size_t)n);
        s_reply_got += n;
    }
    int end = ev->payload_offset + ev->data_len;
    if (ev->payload_len > 0 && end < ev->payload_len) {
        more_of_frame = true;
    }
    int owed = wav_bytes_owed();
    if (more_of_frame || owed > 0) {
        if (!more_of_frame && owed > 0) {
            ESP_LOGI(TAG, "reply wav %d bytes, %d still to come", s_reply_got, owed);
        }
        return;
    }
    queue_reply_wav();
}

static void on_ws(void *arg, esp_event_base_t base, int32_t id, void *event_data)
{
    (void)base;
    bool voice = (intptr_t)arg == 2;
    esp_websocket_event_data_t *ev = event_data;
    if (id == WEBSOCKET_EVENT_CONNECTED) {
        if (voice) {
            s_voice_up = true;
            s_voice_dead = false;
            s_send_ready = true;
            if (s_voice_turn == 0) {
                s_voice_turn = 1;
            }
            ESP_LOGI("nino_vws", "stream WS connected");
            voice_log(s_voice_turn, "WAKE", "detected=on-device greet=now camera=after ready");
            voice_log(s_voice_turn, "SESSION",
                      "id=%s stream=1 device_wake=1 local_vad=1 camera=on", s_session);
        } else {
            s_dev_up = true;
            s_dev_dead = false;
            s_hello_pending = true;
            s_last_jpeg_us = 0;
        }
        return;
    }
    if (id == WEBSOCKET_EVENT_DISCONNECTED || id == WEBSOCKET_EVENT_ERROR) {
        if (voice) {
            s_voice_up = false;
            s_voice_dead = true;
            s_voice_dead_us = esp_timer_get_time();
            s_reply_got = 0;
            s_cap_mode = CAP_IDLE;
            ESP_LOGI("nino_vws", "stream WS disconnected");
        } else {
            s_dev_up = false;
            s_dev_dead = true;
            s_dev_dead_us = esp_timer_get_time();
            abandon_wav();
        }
        int code = (ev != NULL) ? ev->close_status_code : 0;
        if (code == 4400) {
            int64_t until = esp_timer_get_time() + 30000000;
            if (voice) {
                s_voice_pause_us = until;
            } else {
                s_dev_pause_us = until;
            }
        }
        if (code != 0) {
            ESP_LOGW(TAG, "%s disconnected code %d", voice ? "voice" : "control", code);
        } else {
            ESP_LOGW(TAG, "%s disconnected", voice ? "voice" : "control");
        }
        return;
    }
    if (id != WEBSOCKET_EVENT_DATA || ev == NULL) {
        return;
    }
    uint8_t op = ev->op_code;
    uint8_t *last = voice ? &s_voice_op : &s_dev_op;
    if (op == 0x01 || op == 0x02) {
        *last = op;
    } else if (op == 0x00) {
        op = *last;
    } else {
        return;
    }
    if (op == 0x01) {
        if (voice) {
            take_text(s_voice_text, &s_voice_text_len, (int)sizeof s_voice_text, ev, true);
        } else {
            take_text(s_dev_text, &s_dev_text_len, (int)sizeof s_dev_text, ev, false);
        }
        return;
    }
    if (voice) {
        take_voice_bin(ev);
    } else if (ev->data_ptr != NULL) {
        append_wav((const uint8_t *)ev->data_ptr, ev->data_len);
    }
}

static bool music_room(void)
{
    int queued = 0;
    nino_wav_status(NULL, NULL, NULL, &queued);
    return queued < 2;
}

static esp_err_t enqueue_music_slice(const uint8_t *pcm, size_t pcm_bytes, int rate, int channels)
{
    if (pcm_bytes == 0) {
        return ESP_OK;
    }
    for (int i = 0; i < 200 && !s_music_abort; i++) {
        if (music_room()) {
            break;
        }
        keepalive();
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    if (s_music_abort) {
        return ESP_ERR_INVALID_STATE;
    }
    size_t total = 44 + pcm_bytes;
    uint8_t *wav = heap_caps_malloc(total, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (wav == NULL) {
        return ESP_ERR_NO_MEM;
    }
    write_wav_header(wav, (uint32_t)pcm_bytes, (uint32_t)rate, (uint16_t)channels);
    memcpy(wav + 44, pcm, pcm_bytes);
    esp_err_t err = nino_wav_enqueue(wav, total, true);
    free(wav);
    return err;
}

static bool parse_wav_info(const uint8_t *b, size_t n, int *rate, int *channels, size_t *data_off)
{
    if (n < 44 || memcmp(b, "RIFF", 4) != 0 || memcmp(b + 8, "WAVE", 4) != 0) {
        return false;
    }
    size_t off = 12;
    bool have_fmt = false;
    while (off + 8 <= n) {
        uint32_t sz = rd32(b + off + 4);
        if (memcmp(b + off, "fmt ", 4) == 0 && off + 24 <= n) {
            if (rd16(b + off + 8) != 1 || rd16(b + off + 22) != 16) {
                return false;
            }
            *channels = rd16(b + off + 10);
            *rate = (int)rd32(b + off + 12);
            if ((*channels != 1 && *channels != 2) || *rate < 8000 || *rate > 48000) {
                return false;
            }
            have_fmt = true;
        } else if (memcmp(b + off, "data", 4) == 0) {
            *data_off = off + 8;
            return have_fmt;
        }
        size_t step = 8u + (size_t)sz + (sz & 1u);
        if (step < 8) {
            return false;
        }
        off += step;
    }
    return false;
}

static esp_err_t pull_music(const char *url, int gen)
{
    esp_http_client_config_t cfg = {
        .url = url,
        .timeout_ms = 15000,
        .crt_bundle_attach = esp_crt_bundle_attach,
    };
    esp_http_client_handle_t client = esp_http_client_init(&cfg);
    if (client == NULL) {
        return ESP_ERR_NO_MEM;
    }
    esp_err_t err = esp_http_client_open(client, 0);
    if (err != ESP_OK) {
        esp_http_client_cleanup(client);
        return err;
    }
    esp_http_client_fetch_headers(client);
    if (esp_http_client_get_status_code(client) != 200) {
        esp_http_client_close(client);
        esp_http_client_cleanup(client);
        return ESP_FAIL;
    }

    uint8_t hdr[512];
    int hdr_n = 0;
    int rate = 0;
    int channels = 0;
    size_t data_off = 0;
    bool parsed = false;
    while (hdr_n < (int)sizeof hdr && !s_music_abort && gen == s_music_gen) {
        int r = esp_http_client_read(client, (char *)hdr + hdr_n, (int)sizeof hdr - hdr_n);
        if (r < 0) {
            err = ESP_FAIL;
            break;
        }
        if (r == 0) {
            break;
        }
        hdr_n += r;
        if (parse_wav_info(hdr, (size_t)hdr_n, &rate, &channels, &data_off)) {
            parsed = true;
            break;
        }
    }
    if (!parsed || err != ESP_OK) {
        esp_http_client_close(client);
        esp_http_client_cleanup(client);
        return parsed ? err : ESP_ERR_INVALID_ARG;
    }

    size_t frame = (size_t)channels * sizeof(int16_t);
    size_t slice_bytes = (size_t)rate * frame;
    if (slice_bytes > 192 * 1024) {
        slice_bytes = 192 * 1024;
    }
    slice_bytes -= slice_bytes % frame;
    uint8_t *slice = heap_caps_malloc(slice_bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (slice == NULL) {
        esp_http_client_close(client);
        esp_http_client_cleanup(client);
        return ESP_ERR_NO_MEM;
    }
    size_t filled = 0;
    if (data_off < (size_t)hdr_n) {
        size_t have = (size_t)hdr_n - data_off;
        if (have > slice_bytes) {
            have = slice_bytes;
        }
        memcpy(slice, hdr + data_off, have);
        filled = have;
    }
    while (!s_music_abort && gen == s_music_gen && err == ESP_OK) {
        if (filled == slice_bytes) {
            err = enqueue_music_slice(slice, filled, rate, channels);
            filled = 0;
            keepalive();
            continue;
        }
        int r = esp_http_client_read(client, (char *)slice + filled, (int)(slice_bytes - filled));
        if (r < 0) {
            err = ESP_FAIL;
            break;
        }
        if (r == 0) {
            if (filled > 0) {
                filled -= filled % frame;
                err = enqueue_music_slice(slice, filled, rate, channels);
            }
            break;
        }
        filled += (size_t)r;
    }
    free(slice);
    esp_http_client_close(client);
    esp_http_client_cleanup(client);
    return s_music_abort ? ESP_ERR_INVALID_STATE : err;
}

static void run_music(void)
{
    char url[sizeof s_music_url];
    int gen = 0;
    lock();
    snprintf(url, sizeof url, "%s", s_music_url);
    gen = s_music_gen;
    s_music_abort = false;
    unlock();
    ESP_LOGI(TAG, "music %s", url);
    esp_err_t err = pull_music(url, gen);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGW(TAG, "music %s", esp_err_to_name(err));
    }
    lock();
    if (gen == s_music_gen) {
        s_music_run = false;
    }
    unlock();
}

static int hex_nibble(char c)
{
    if (c >= '0' && c <= '9') {
        return c - '0';
    }
    if (c >= 'a' && c <= 'f') {
        return c - 'a' + 10;
    }
    if (c >= 'A' && c <= 'F') {
        return c - 'A' + 10;
    }
    return -1;
}

static void ota_fail(const char *why)
{
    char msg[96];
    snprintf(msg, sizeof msg, "{\"type\":\"ota_status\",\"busy\":false,\"state\":\"error\",\"error\":\"%s\"}", why);
    dev_send_text(msg);
    ESP_LOGW(TAG, "ota %s", why);
}

static void run_ota(void)
{
    char url[sizeof s_ota_url];
    char sha[sizeof s_ota_sha];
    int expect = 0;
    lock();
    snprintf(url, sizeof url, "%s", s_ota_url);
    snprintf(sha, sizeof sha, "%s", s_ota_sha);
    expect = s_ota_size;
    s_ota_run = false;
    unlock();
    ESP_LOGI(TAG, "ota %s", url);

    const esp_partition_t *part = esp_ota_get_next_update_partition(NULL);
    if (part == NULL) {
        ota_fail("partition");
        return;
    }
    esp_ota_handle_t ota = 0;
    if (esp_ota_begin(part, OTA_WITH_SEQUENTIAL_WRITES, &ota) != ESP_OK) {
        ota_fail("begin");
        return;
    }
    esp_http_client_config_t cfg = {
        .url = url,
        .timeout_ms = 20000,
        .crt_bundle_attach = esp_crt_bundle_attach,
    };
    esp_http_client_handle_t client = esp_http_client_init(&cfg);
    if (client == NULL || esp_http_client_open(client, 0) != ESP_OK) {
        esp_ota_abort(ota);
        if (client != NULL) {
            esp_http_client_cleanup(client);
        }
        ota_fail("http");
        return;
    }
    esp_http_client_fetch_headers(client);
    if (esp_http_client_get_status_code(client) != 200) {
        esp_http_client_close(client);
        esp_http_client_cleanup(client);
        esp_ota_abort(ota);
        ota_fail("http");
        return;
    }

    bool check_sha = strlen(sha) == 64;
    psa_hash_operation_t hash = PSA_HASH_OPERATION_INIT;
    if (check_sha) {
        psa_crypto_init();
        if (psa_hash_setup(&hash, PSA_ALG_SHA_256) != PSA_SUCCESS) {
            check_sha = false;
        }
    }
    uint8_t *buf = malloc(4096);
    if (buf == NULL) {
        esp_http_client_close(client);
        esp_http_client_cleanup(client);
        esp_ota_abort(ota);
        ota_fail("mem");
        return;
    }
    int total = 0;
    bool failed = false;
    const char *why = "write";
    while (!failed) {
        int r = esp_http_client_read(client, (char *)buf, 4096);
        if (r < 0) {
            failed = true;
            why = "http";
            break;
        }
        if (r == 0) {
            break;
        }
        if (esp_ota_write(ota, buf, (size_t)r) != ESP_OK) {
            failed = true;
            break;
        }
        if (check_sha) {
            psa_hash_update(&hash, buf, (size_t)r);
        }
        total += r;
        keepalive();
    }
    free(buf);
    esp_http_client_close(client);
    esp_http_client_cleanup(client);
    if (!failed && expect > 0 && total != expect) {
        failed = true;
        why = "size";
    }
    uint8_t digest[32];
    size_t dlen = 0;
    if (check_sha) {
        if (psa_hash_finish(&hash, digest, sizeof digest, &dlen) != PSA_SUCCESS || dlen != sizeof digest) {
            failed = true;
            why = "sha";
        } else {
            for (int i = 0; i < 32 && !failed; i++) {
                int hi = hex_nibble(sha[2 * i]);
                int lo = hex_nibble(sha[2 * i + 1]);
                if (hi < 0 || lo < 0 || digest[i] != (uint8_t)((hi << 4) | lo)) {
                    failed = true;
                    why = "sha";
                }
            }
        }
    }
    if (failed) {
        esp_ota_abort(ota);
        ota_fail(why);
        return;
    }
    if (esp_ota_end(ota) != ESP_OK || esp_ota_set_boot_partition(part) != ESP_OK) {
        ota_fail("end");
        return;
    }
    dev_send_text("{\"type\":\"ota_status\",\"busy\":false,\"state\":\"done\"}");
    ESP_LOGI(TAG, "ota stored %d bytes, rebooting", total);
    vTaskDelay(pdMS_TO_TICKS(1000));
    esp_restart();
}

static int frame_energy(const int16_t *pcm, size_t samples)
{
    int64_t acc = 0;
    for (size_t i = 0; i < samples; i++) {
        acc += pcm[i] < 0 ? -pcm[i] : pcm[i];
    }
    if (samples == 0) {
        return 0;
    }
    return (int)(acc / (int64_t)samples);
}

static int listen_floor(void)
{
    if (s_mic.speech_floor != NULL) {
        int floor = s_mic.speech_floor();
        if (floor > 0) {
            return floor;
        }
    }
    int floor = s_continue_energy;
    if (floor < ENERGY_MIN) {
        floor = SPEECH_FLOOR;
    }
    return floor;
}

static int listen_boost(void)
{
    if (s_mic.level_boost != NULL) {
        int boost = s_mic.level_boost();
        if (boost > 0) {
            return boost;
        }
    }
    return 1;
}

static int eou_timeout_ms(int max_pause_ms)
{
    int timeout = EOU_DEFAULT_MS;
    if (max_pause_ms > 0) {
        int raised = max_pause_ms + EOU_MARGIN_MS;
        if (raised > timeout) {
            timeout = raised;
        }
    }
    if (timeout < EOU_MIN_MS) {
        timeout = EOU_MIN_MS;
    }
    if (timeout > EOU_MAX_MS) {
        timeout = EOU_MAX_MS;
    }
    return timeout;
}

/* A tick is a few huge samples. A voice stays loud across the frame. */
static bool frame_is_tick(const int16_t *pcm, size_t samples, int mean, int boost)
{
    if (boost < 1) {
        boost = 1;
    }
    uint32_t peak = 0;
    unsigned hot = 0;
    uint32_t hot_at = 8000U * (uint32_t)boost;
    uint32_t peak_at = 12000U * (uint32_t)boost;
    if (hot_at > 28000U) {
        hot_at = 28000U;
    }
    if (peak_at > 30000U) {
        peak_at = 30000U;
    }
    for (size_t i = 0; i < samples; i++) {
        uint32_t a = (uint32_t)(pcm[i] < 0 ? -pcm[i] : pcm[i]);
        if (a > peak) {
            peak = a;
        }
        if (a >= hot_at) {
            hot++;
        }
    }
    if (peak >= peak_at && hot <= 8) {
        return true;
    }
    return mean > 0 && (peak / (uint32_t)mean) >= 20 && hot <= 12;
}

/* Demo order: energy, then reject a tick, then ESP-SR VAD mode 3.
 * The USB path is scored on the level before the software gain. */
static bool frame_is_voice(int16_t *frame, size_t samples, int energy, int floor, int boost)
{
    if (energy < floor || frame_is_tick(frame, samples, energy, boost)) {
        return false;
    }
    if (s_vad == NULL || samples < FRAME_SAMPLES) {
        return true;
    }
    int divisor = 1;
    if (s_mic.vad_divisor != NULL) {
        divisor = s_mic.vad_divisor();
        if (divisor < 1) {
            divisor = 1;
        }
    }
    if (divisor == 1) {
        return vad_process(s_vad, frame, 16000, FRAME_MS) == VAD_SPEECH;
    }
    int16_t natural[FRAME_SAMPLES];
    for (size_t i = 0; i < samples && i < FRAME_SAMPLES; i++) {
        natural[i] = (int16_t)((int32_t)frame[i] / divisor);
    }
    return vad_process(s_vad, natural, 16000, FRAME_MS) == VAD_SPEECH;
}

typedef struct {
    int frames;
    int strong;
    int valid_run;
    int strong_sets;
    int quiet_sets;
    bool upload_ok;
} query_set_t;

/* One 200 ms set. A full set is ten strong frames and allows the upload.
 * Three quiet sets in a row are the end of speech. */
static void query_set_push(query_set_t *set, bool strong)
{
    set->frames++;
    if (strong) {
        set->strong++;
    }
    if (set->frames < SPEECH_START_FRAMES) {
        return;
    }
    if (set->strong >= SPEECH_START_FRAMES) {
        set->valid_run++;
        set->strong_sets++;
        set->quiet_sets = 0;
        set->upload_ok = true;
    } else if (set->strong <= 2) {
        set->valid_run = 0;
        set->quiet_sets++;
    } else {
        set->valid_run = 0;
        set->quiet_sets = 0;
    }
    set->frames = 0;
    set->strong = 0;
}

static size_t copy_preroll(int16_t *pcm, const int16_t *ring, int ring_pos, int ring_count)
{
    if (ring == NULL || ring_count <= 0) {
        return 0;
    }
    size_t got = 0;
    int oldest = (ring_pos + PREROLL_FRAMES - ring_count) % PREROLL_FRAMES;
    for (int i = 0; i < ring_count; i++) {
        int idx = (oldest + i) % PREROLL_FRAMES;
        size_t n = FRAME_SAMPLES * sizeof(int16_t);
        if (got + n > UTT_MAX_PCM) {
            break;
        }
        memcpy((uint8_t *)pcm + got, ring + (idx * FRAME_SAMPLES), n);
        got += n;
    }
    return got;
}

static void send_utterance(uint8_t *utt, size_t pcm_bytes, bool barge)
{
    if (pcm_bytes < UTT_MIN_PCM) {
        return;
    }
    write_wav_header(utt, (uint32_t)pcm_bytes, 16000, 1);
    if (barge) {
        nino_wav_stop();
        voice_send_text("{\"type\":\"barge_in\"}");
    }
    int n = voice_send_bin(utt, 44 + pcm_bytes);
    if (n > 0) {
        ESP_LOGI("nino_vws", "Sent %u bytes to voice WS", (unsigned)(44 + pcm_bytes));
    }
    ESP_LOGI(TAG, "%s utterance %u bytes (%s)", barge ? "barge" : "mic",
             (unsigned)pcm_bytes, n > 0 ? "sent" : "not sent");
    s_cap_mode = CAP_IDLE;
    s_barge_arm = false;
}

static void listen_reset(size_t *filled, int *streak, int *strong_ms, int *voiced_ms,
                         int *quiet_ms, int *max_pause, int *intra_n, int *ring_pos,
                         int *ring_count, bool *talking, query_set_t *sets)
{
    *filled = 0;
    *streak = 0;
    *strong_ms = 0;
    *voiced_ms = 0;
    *quiet_ms = 0;
    *max_pause = 0;
    *intra_n = 0;
    *ring_pos = 0;
    *ring_count = 0;
    *talking = false;
    memset(sets, 0, sizeof(*sets));
}

static void mic_task(void *arg)
{
    (void)arg;
    uint8_t *utt = heap_caps_malloc(44 + UTT_MAX_PCM, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (utt == NULL) {
        ESP_LOGE(TAG, "utterance buffer missing");
        vTaskDelete(NULL);
        return;
    }
    int16_t *pcm = (int16_t *)(utt + 44);
    int16_t *ring = heap_caps_malloc(PREROLL_FRAMES * FRAME_SAMPLES * sizeof(int16_t),
                                     MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (ring == NULL) {
        ring = malloc(PREROLL_FRAMES * FRAME_SAMPLES * sizeof(int16_t));
    }
    if (s_vad == NULL) {
        s_vad = vad_create(VAD_MODE_3);
        if (s_vad == NULL) {
            ESP_LOGW(TAG, "ESP-SR VAD did not start, using the energy gate");
        } else {
            ESP_LOGI(TAG, "ESP-SR VAD mode 3");
        }
    }
    size_t filled = 0;
    int streak = 0;
    int strong_ms = 0;
    int voiced_ms = 0;
    int quiet_ms = 0;
    int max_pause = 0;
    int intra_n = 0;
    int ring_pos = 0;
    int ring_count = 0;
    bool talking = false;
    bool flushed = false;
    query_set_t sets;
    memset(&sets, 0, sizeof sets);
    int64_t listen_us = 0;

    while (1) {
        if (!s_voice_up || s_mic.read_pcm == NULL) {
            listen_reset(&filled, &streak, &strong_ms, &voiced_ms, &quiet_ms, &max_pause,
                         &intra_n, &ring_pos, &ring_count, &talking, &sets);
            flushed = false;
            listen_us = 0;
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }
        /* No AEC on this board, so the speaker is not a question. The demo
         * does the same when duplex is off. */
        if (s_cap_mode != CAP_LISTEN) {
            listen_reset(&filled, &streak, &strong_ms, &voiced_ms, &quiet_ms, &max_pause,
                         &intra_n, &ring_pos, &ring_count, &talking, &sets);
            flushed = false;
            listen_us = 0;
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
        if (!flushed) {
            if (s_mic.flush != NULL) {
                s_mic.flush();
            }
            flushed = true;
            listen_reset(&filled, &streak, &strong_ms, &voiced_ms, &quiet_ms, &max_pause,
                         &intra_n, &ring_pos, &ring_count, &talking, &sets);
        }
        int16_t frame[FRAME_SAMPLES];
        size_t got = 0;
        if (s_mic.read_pcm(frame, sizeof frame, &got) != ESP_OK || got < sizeof frame) {
            static int64_t miss_us;
            int64_t now = esp_timer_get_time();
            if (miss_us == 0 || now - miss_us >= 2000000) {
                ESP_LOGW(TAG, "voice mic has no samples");
                miss_us = now;
            }
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
        if (esp_timer_get_time() < s_discard_until_us) {
            listen_reset(&filled, &streak, &strong_ms, &voiced_ms, &quiet_ms, &max_pause,
                         &intra_n, &ring_pos, &ring_count, &talking, &sets);
            listen_us = 0;
            continue;
        }
        if (listen_us == 0) {
            listen_us = esp_timer_get_time();
            voice_log(s_voice_turn, "MIC", "TTS ended — discarded %dms mic, not uploaded",
                      s_discard_ms);
            voice_log(s_voice_turn, "MIC",
                      "open — discard %dms then ESP-SR VAD, upload 1 x %dms, end after %d quiet",
                      s_discard_ms, SPEECH_START_FRAMES * FRAME_MS, SILENCE_SETS);
            ESP_LOGI(TAG, "listening, energy floor %d", listen_floor());
        }
        if (ring != NULL) {
            memcpy(ring + (ring_pos * FRAME_SAMPLES), frame, sizeof frame);
            ring_pos = (ring_pos + 1) % PREROLL_FRAMES;
            if (ring_count < PREROLL_FRAMES) {
                ring_count++;
            }
        }
        int energy = frame_energy(frame, FRAME_SAMPLES);
        int floor = listen_floor();
        int boost = listen_boost();
        bool voice = frame_is_voice(frame, FRAME_SAMPLES, energy, floor, boost);
        bool strong = voice && energy >= floor * STRONG_MULT;
        if (!talking) {
            static int64_t level_us;
            static int level_max;
            if (energy > level_max) {
                level_max = energy;
            }
            int64_t now = esp_timer_get_time();
            if (level_us == 0) {
                level_us = now;
            } else if (now - level_us >= 2000000) {
                ESP_LOGI(TAG, "vad level %d floor %d", level_max, floor);
                level_max = 0;
                level_us = now;
            }
            if (voice) {
                streak++;
                if (strong) {
                    strong_ms += FRAME_MS;
                }
                query_set_push(&sets, strong);
                if (streak >= SPEECH_START_FRAMES) {
                    talking = true;
                    quiet_ms = 0;
                    voiced_ms = SPEECH_START_FRAMES * FRAME_MS;
                    filled = copy_preroll(pcm, ring, ring_pos, ring_count);
                    voice_log(s_voice_turn, "VAD",
                              "speech start after %dms energy=%d — silence starts at %dms",
                              (int)((now - listen_us) / 1000), energy, EOU_DEFAULT_MS);
                    ESP_LOGI(TAG, "vad speech level %d", energy);
                }
            } else {
                streak = 0;
                strong_ms = 0;
                sets.frames = 0;
                sets.strong = 0;
                if (now - listen_us > WAIT_SPEECH_US) {
                    voice_log(s_voice_turn, "MIC", "closed — no speech in %dms silence",
                              (int)(WAIT_SPEECH_US / 1000));
                    voice_log(s_voice_turn, "MIC", "quiet 30s — goodbye");
                    voice_send_text("{\"type\":\"listen_timeout\"}");
                    s_goodbye = true;
                    begin_farewell("listen timeout");
                    s_cap_mode = CAP_IDLE;
                    s_arm_listen = false;
                    s_tts_end = false;
                    listen_us = 0;
                    ESP_LOGI(TAG, "listen timeout");
                }
            }
            continue;
        }
        if (filled + sizeof frame <= UTT_MAX_PCM) {
            memcpy((uint8_t *)pcm + filled, frame, sizeof frame);
            filled += sizeof frame;
        }
        if (strong) {
            strong_ms += FRAME_MS;
        }
        query_set_push(&sets, strong);
        bool ended = false;
        if (sets.quiet_sets >= SILENCE_SETS && voiced_ms >= VOICED_NEED_MS) {
            ended = true;
            voice_log(s_voice_turn, "VAD", "silence %d x %dms — end of speech",
                      sets.quiet_sets, SPEECH_START_FRAMES * FRAME_MS);
            ESP_LOGI(TAG, "vad silence %d x %d ms", sets.quiet_sets, SPEECH_START_FRAMES * FRAME_MS);
        }
        if (voice) {
            if (quiet_ms > 0) {
                if (quiet_ms > max_pause) {
                    max_pause = quiet_ms;
                }
                intra_n++;
                voice_log(s_voice_turn, "VAD",
                          "resume pause=%dms intra_max=%dms adaptive=%dms count=%d",
                          quiet_ms, max_pause, eou_timeout_ms(max_pause), intra_n);
            }
            quiet_ms = 0;
            voiced_ms += FRAME_MS;
        } else {
            quiet_ms += FRAME_MS;
            if (quiet_ms >= eou_timeout_ms(max_pause) && voiced_ms >= VOICED_NEED_MS) {
                ended = true;
                voice_log(s_voice_turn, "VAD", "pause %dms — end of speech", quiet_ms);
                ESP_LOGI(TAG, "vad pause %d ms", quiet_ms);
            }
        }
        if (!ended && voiced_ms >= SPEECH_MAX_MS) {
            ended = true;
            ESP_LOGI(TAG, "vad speech cap %d ms", voiced_ms);
        }
        if (!ended && filled < UTT_MAX_PCM) {
            continue;
        }
        if (!sets.upload_ok && strong_ms >= VOICED_NEED_MS) {
            sets.upload_ok = true;
        }
        if (sets.upload_ok && voiced_ms >= VOICED_NEED_MS) {
            voice_log(s_voice_turn, "MIC",
                      "closed — voiced=%dms quiet=%dms adaptive=%dms intra_max=%dms wav=%u",
                      voiced_ms, quiet_ms, eou_timeout_ms(max_pause), max_pause,
                      (unsigned)(44 + filled));
            send_utterance(utt, filled, false);
        } else {
            voice_log(s_voice_turn, "MIC",
                      "not a word strong_sets=%d strong=%dms — not sending",
                      sets.strong_sets, strong_ms);
            voice_log(s_voice_turn, "MIC", "quiet — session stays open, listen again");
            ESP_LOGI(TAG, "not a word strong %d ms peak sets %d, still listening",
                     strong_ms, sets.strong_sets);
        }
        listen_reset(&filled, &streak, &strong_ms, &voiced_ms, &quiet_ms, &max_pause,
                     &intra_n, &ring_pos, &ring_count, &talking, &sets);
        listen_us = esp_timer_get_time();
    }
}

static void link_task(void *arg)
{
    (void)arg;
    while (1) {
        bool have = false;
        int gen = 0;
        bool local = false;
        lock();
        have = s_stored[0] != '\0';
        gen = s_url_gen;
        local = s_mode_local;
        unlock();
        if (!have) {
            if (gen != s_applied_gen) {
                destroy_voice();
                destroy_dev();
                s_applied_gen = gen;
                s_host[0] = '\0';
            }
            static int64_t last_log;
            int64_t now = esp_timer_get_time();
            if (now - last_log > 10000000) {
                ESP_LOGW(TAG, "voice PC not linked (%s mode)", local ? "local" : "remote");
                last_log = now;
            }
            vTaskDelay(pdMS_TO_TICKS(200));
            continue;
        }
        char mac[13];
        if (!nino_wifi_sta_ready(mac) || !mac_ok(mac)) {
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }
        memcpy(s_mac, mac, sizeof s_mac);
        keepalive();
        if (s_ota_run) {
            run_ota();
        } else if (s_music_run) {
            run_music();
        } else {
            vTaskDelay(pdMS_TO_TICKS(100));
        }
    }
}

void nino_server_bind_mic(const nino_server_mic_ops_t *ops)
{
    if (ops != NULL && ops->read_pcm != NULL) {
        s_mic = *ops;
    }
}

void nino_server_link_start(const char *device_id)
{
    if (s_started) {
        return;
    }
    s_started = true;
    if (device_id != NULL) {
        snprintf(s_mac, sizeof s_mac, "%.12s", device_id);
    }
    s_mu = xSemaphoreCreateMutex();
    s_voice_mu = xSemaphoreCreateMutex();
    if (s_mu == NULL || s_voice_mu == NULL) {
        ESP_LOGE(TAG, "link task was not created");
        return;
    }
    load_stored_url();
    if (xTaskCreatePinnedToCore(link_task, "nino_dlink", LINK_STACK, NULL, 5, NULL, 0) != pdPASS) {
        ESP_LOGE(TAG, "link task was not created");
        return;
    }
    if (xTaskCreatePinnedToCore(discovery_task, "nino_disc", DISCOVERY_STACK, NULL, 3, NULL, 0) != pdPASS) {
        ESP_LOGW(TAG, "discovery task was not created");
    }
    if (xTaskCreatePinnedToCore(mic_task, "nino_mic", MIC_STACK, NULL, 4, NULL, 0) != pdPASS) {
        ESP_LOGE(TAG, "mic task was not created");
    }
}

void nino_server_link_status(char *url, size_t url_len, bool *control_up, bool *mode_local)
{
    if (url != NULL && url_len > 0) {
        lock();
        snprintf(url, url_len, "%s", s_stored);
        unlock();
    }
    if (control_up != NULL) {
        *control_up = s_dev_up;
    }
    if (mode_local != NULL) {
        lock();
        *mode_local = s_mode_local;
        unlock();
    }
}

void nino_server_link_open_voice(void)
{
    s_goodbye = false;
    s_end_session = false;
    s_farewell = false;
    s_voice_req++;
    s_want_voice = true;
    ESP_LOGI(TAG, "voice requested");
}

void nino_voice_on_wake(void)
{
    s_voice_turn++;
    if (s_voice_turn == 0) {
        s_voice_turn = 1;
    }
    voice_log(s_voice_turn, "WAKE", "on-device Ok Nino");
    voice_log(s_voice_turn, "WAKE", "session start (P4 wake) led=off");
    nino_server_link_open_voice();
}

void nino_voice_idle_tick(void)
{
    char mac[13];
    if (s_stored[0] == '\0' || !nino_wifi_sta_ready(mac)) {
        return;
    }
    voice_log(s_voice_turn + 1, "IDLE", "mic=mww waiting Ok Nino on P4 led=off");
}

void nino_voice_rearm_tick(void)
{
    if (!s_rearm_pending) {
        return;
    }
    s_rearm_pending = false;
    voice_log(s_voice_turn, "REARM", "led=off waiting Ok Nino");
}

bool nino_server_voice_active(void)
{
    return s_want_voice || s_voice_up;
}

esp_err_t nino_server_set_local_url(const char *url)
{
    char clean[URL_MAX];
    if (!copy_url(url, clean, sizeof clean)) {
        return ESP_ERR_INVALID_ARG;
    }
    lock();
    bool same = strcmp(s_local_url, clean) == 0;
    if (!same) {
        snprintf(s_local_url, sizeof s_local_url, "%s", clean);
    }
    bool local = s_mode_local;
    unlock();
    if (!same) {
        esp_err_t err = nvs_write("wifi_cfg", "voice_ws", clean);
        if (err != ESP_OK) {
            return err;
        }
        ESP_LOGI(TAG, "local voice url stored");
    }
    if (local) {
        publish_active();
    }
    return ESP_OK;
}

esp_err_t nino_server_set_remote_url(const char *url)
{
    char clean[URL_MAX];
    if (!copy_url(url, clean, sizeof clean)) {
        return ESP_ERR_INVALID_ARG;
    }
    lock();
    bool same = strcmp(s_remote_url, clean) == 0;
    if (!same) {
        snprintf(s_remote_url, sizeof s_remote_url, "%s", clean);
    }
    bool remote = !s_mode_local;
    unlock();
    if (!same) {
        esp_err_t err = nvs_write("nino_net", "remote_ws", clean);
        if (err != ESP_OK) {
            return err;
        }
        ESP_LOGI(TAG, "remote voice url stored");
    }
    if (remote) {
        publish_active();
    }
    return ESP_OK;
}

esp_err_t nino_server_set_voice_url(const char *url)
{
    char clean[URL_MAX];
    if (!copy_url(url, clean, sizeof clean)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (url_host_is_private(clean)) {
        if (!nino_server_mode_is_local()) {
            ESP_LOGW(TAG, "ignoring LAN voice url while remote: %s", clean);
            return ESP_OK;
        }
        return nino_server_set_local_url(clean);
    }
    esp_err_t err = nino_server_set_remote_url(clean);
    if (err == ESP_OK && nino_server_mode_is_local()) {
        ESP_LOGI(TAG, "saved remote voice url, local mode stays active");
    }
    return err;
}

esp_err_t nino_server_set_mode(bool local)
{
    lock();
    bool changed = s_mode_local != local;
    s_mode_local = local;
    unlock();
    esp_err_t err = nvs_write("nino_net", "mode", local ? "local" : "remote");
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "could not persist server mode");
    }
    if (changed) {
        publish_active();
        ESP_LOGI(TAG, "server mode %s", local ? "local" : "remote");
    }
    return ESP_OK;
}

bool nino_server_mode_is_local(void)
{
    lock();
    bool local = s_mode_local;
    unlock();
    return local;
}

static bool paired_to(const char *ip)
{
    char expect[URL_MAX];
    snprintf(expect, sizeof expect, "ws://%s:%d/voice-query", ip, CONFIG_NINO_LOCAL_PORT);
    lock();
    bool same = strcmp(s_local_url, expect) == 0;
    unlock();
    return same;
}

static void discovery_task(void *arg)
{
    (void)arg;
    vTaskDelay(pdMS_TO_TICKS(2000));
    char bound_ip[16] = "";
    while (1) {
        esp_netif_t *netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
        esp_netif_ip_info_t info;
        if (netif == NULL || esp_netif_get_ip_info(netif, &info) != ESP_OK || info.ip.addr == 0) {
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }
        char primary[16];
        snprintf(primary, sizeof primary, IPSTR, IP2STR(&info.ip));
        int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
        if (sock < 0) {
            vTaskDelay(pdMS_TO_TICKS(2000));
            continue;
        }
        int opt = 1;
        setsockopt(sock, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof opt);
        struct timeval tv = { .tv_sec = 1, .tv_usec = 0 };
        setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);
        struct sockaddr_in addr = { 0 };
        addr.sin_family = AF_INET;
        addr.sin_port = htons(1900);
        addr.sin_addr.s_addr = htonl(INADDR_ANY);
        if (bind(sock, (struct sockaddr *)&addr, sizeof addr) < 0) {
            close(sock);
            vTaskDelay(pdMS_TO_TICKS(2000));
            continue;
        }
        struct ip_mreq group = { 0 };
        group.imr_multiaddr.s_addr = inet_addr("239.255.255.250");
        group.imr_interface.s_addr = info.ip.addr;
        if (setsockopt(sock, IPPROTO_IP, IP_ADD_MEMBERSHIP, &group, sizeof group) == 0) {
            ESP_LOGI(TAG, "discovery listening on 239.255.255.250:1900 if %s", primary);
        } else {
            int broadcast = 1;
            setsockopt(sock, SOL_SOCKET, SO_BROADCAST, &broadcast, sizeof broadcast);
            ESP_LOGW(TAG, "discovery multicast failed, using broadcast on 1900");
        }
        snprintf(bound_ip, sizeof bound_ip, "%s", primary);
        while (1) {
            char buf[128];
            struct sockaddr_in from;
            socklen_t from_len = sizeof from;
            int n = recvfrom(sock, buf, sizeof buf - 1, 0, (struct sockaddr *)&from, &from_len);
            if (n >= 8) {
                buf[n] = '\0';
                if (strncmp(buf, "discover", 8) == 0) {
                    const char *hi = "hi";
                    sendto(sock, hi, 2, 0, (struct sockaddr *)&from, from_len);
                    char sender[16];
                    if (inet_ntoa_r(from.sin_addr, sender, sizeof sender) != NULL &&
                        nino_server_mode_is_local() && !paired_to(sender)) {
                        char uri[URL_MAX];
                        snprintf(uri, sizeof uri, "ws://%s:%d/voice-query", sender, CONFIG_NINO_LOCAL_PORT);
                        ESP_LOGI(TAG, "discovery paired voice to %s", uri);
                        nino_server_set_local_url(uri);
                    }
                }
            }
            char now_ip[16] = "";
            if (netif != NULL && esp_netif_get_ip_info(netif, &info) == ESP_OK && info.ip.addr != 0) {
                snprintf(now_ip, sizeof now_ip, IPSTR, IP2STR(&info.ip));
            }
            if (strcmp(now_ip, bound_ip) != 0) {
                break;
            }
        }
        close(sock);
    }
}

void nino_server_note_prompt_ack(void)
{
    s_prompt_saw = false;
    s_prompt_us = esp_timer_get_time();
    s_prompt_ack = true;
}
