/*
 * App HTTP API on port 80.
 * Bot details: GET /status, /volume, /speaker/volume, /device/name.
 * With the camera bound, GET / is the live view and /status stays the bot JSON.
 * WAV chunks: POST /play_wav plus pause, resume, stop, and status.
 * PCM: WebSocket /ws/audio-stream. A second client gets {"ok":false,"error":"busy"}.
 * Actions: GET /actions, POST /actions/play, POST /actions/stop.
 * Battery: GET or POST /battery reads the GPIO 20 pack ADC.
 */
#include "nino_net_priv.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "sdkconfig.h"

#if !defined(CONFIG_HTTPD_WS_SUPPORT) || !CONFIG_HTTPD_WS_SUPPORT
#error "Enable CONFIG_HTTPD_WS_SUPPORT so the app can stream PCM"
#endif

#include "esp_heap_caps.h"
#include "esp_http_server.h"
#include "esp_log.h"

static const char *TAG = "nino_http";

#define WAV_MAX (384 * 1024)

static httpd_handle_t s_server;
static volatile int s_audio_fd = -1;
static esp_err_t (*s_http_extra)(void *);

void nino_net_bind_http(esp_err_t (*attach)(void *server))
{
    s_http_extra = attach;
    /* Wi-Fi often has the server up before the camera task reaches here.
       Storing the pointer alone leaves /stream unregistered. */
    if (s_server != NULL && attach != NULL) {
        esp_err_t err = attach(s_server);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "camera routes: %s", esp_err_to_name(err));
        }
    }
}

typedef struct {
    httpd_handle_t hd;
    int fd;
    bool close_after;
    char msg[160];
} ws_note_t;

static void json_escape(char *dst, size_t cap, const char *src)
{
    size_t n = 0;
    if (cap == 0) {
        return;
    }
    while (src != NULL && *src != '\0' && n + 2 < cap) {
        if (*src == '"' || *src == '\\') {
            if (n + 3 >= cap) {
                break;
            }
            dst[n++] = '\\';
        }
        dst[n++] = *src++;
    }
    dst[n] = '\0';
}

static const char *json_find(const char *body, const char *key)
{
    char pattern[40];
    snprintf(pattern, sizeof pattern, "\"%s\"", key);
    const char *found = strstr(body, pattern);
    if (found == NULL) {
        return NULL;
    }
    found = strchr(found + strlen(pattern), ':');
    if (found == NULL) {
        return NULL;
    }
    found++;
    while (*found == ' ' || *found == '\t') {
        found++;
    }
    return found;
}

static bool json_int(const char *body, const char *key, int *out)
{
    const char *found = json_find(body, key);
    if (found == NULL) {
        return false;
    }
    char *end = NULL;
    long value = strtol(found, &end, 10);
    if (end == found) {
        return false;
    }
    *out = (int)value;
    return true;
}

static bool json_str(const char *body, const char *key, char *out, size_t out_len)
{
    const char *found = json_find(body, key);
    if (found == NULL || *found != '"' || out_len == 0) {
        return false;
    }
    found++;
    size_t n = 0;
    while (*found != '\0' && *found != '"') {
        char c = *found++;
        if (c == '\\' && *found != '\0') {
            c = *found++;
        }
        if (n + 1 >= out_len) {
            return false;
        }
        out[n++] = c;
    }
    if (*found != '"') {
        return false;
    }
    out[n] = '\0';
    return true;
}

static void trim(char *text)
{
    char *start = text;
    while (*start == ' ') {
        start++;
    }
    if (start != text) {
        memmove(text, start, strlen(start) + 1);
    }
    size_t n = strlen(text);
    while (n > 0 && text[n - 1] == ' ') {
        text[--n] = '\0';
    }
}

static bool text_ok(const char *text)
{
    if (text[0] == '\0') {
        return false;
    }
    for (const char *p = text; *p != '\0'; p++) {
        if ((unsigned char)*p < 0x20) {
            return false;
        }
    }
    return true;
}

static esp_err_t send_json(httpd_req_t *req, int code, const char *json)
{
    if (code == 400) {
        httpd_resp_set_status(req, "400 Bad Request");
    } else if (code == 409) {
        httpd_resp_set_status(req, "409 Conflict");
    } else if (code == 413) {
        httpd_resp_set_status(req, "413 Payload Too Large");
    } else if (code == 500) {
        httpd_resp_set_status(req, "500 Internal Server Error");
    } else if (code == 503) {
        httpd_resp_set_status(req, "503 Service Unavailable");
    } else if (code == 404) {
        httpd_resp_set_status(req, "404 Not Found");
    }
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, json);
}

static esp_err_t read_small(httpd_req_t *req, char *buf, size_t cap)
{
    if (req->content_len >= cap) {
        return ESP_ERR_INVALID_SIZE;
    }
    size_t total = 0;
    while (total < req->content_len) {
        int got = httpd_req_recv(req, buf + total, req->content_len - total);
        if (got == HTTPD_SOCK_ERR_TIMEOUT) {
            continue;
        }
        if (got <= 0) {
            return ESP_FAIL;
        }
        total += (size_t)got;
    }
    buf[total] = '\0';
    return ESP_OK;
}

static void ws_note_send(void *arg)
{
    ws_note_t *note = arg;
    httpd_ws_frame_t frame = {
        .final = true,
        .type = HTTPD_WS_TYPE_TEXT,
        .payload = (uint8_t *)note->msg,
        .len = strlen(note->msg),
    };
    esp_err_t err = httpd_ws_send_frame_async(note->hd, note->fd, &frame);
    if (err != ESP_OK && note->fd == s_audio_fd) {
        s_audio_fd = -1;
        nino_ws_stop();
    }
    if (note->close_after) {
        httpd_sess_trigger_close(note->hd, note->fd);
    }
    free(note);
}

static void queue_note(httpd_handle_t hd, int fd, bool close_after, const char *msg)
{
    if (hd == NULL || fd < 0 || msg == NULL) {
        return;
    }
    ws_note_t *note = calloc(1, sizeof *note);
    if (note == NULL) {
        return;
    }
    note->hd = hd;
    note->fd = fd;
    note->close_after = close_after;
    snprintf(note->msg, sizeof note->msg, "%s", msg);
    if (httpd_queue_work(hd, ws_note_send, note) != ESP_OK) {
        free(note);
    }
}

void nino_http_ws_audio_send(const char *json)
{
    if (s_server == NULL || s_audio_fd < 0 || json == NULL) {
        return;
    }
    queue_note(s_server, s_audio_fd, false, json);
}

static esp_err_t ws_send_here(httpd_req_t *req, const char *msg)
{
    httpd_ws_frame_t frame = {
        .final = true,
        .type = HTTPD_WS_TYPE_TEXT,
        .payload = (uint8_t *)msg,
        .len = strlen(msg),
    };
    return httpd_ws_send_frame(req, &frame);
}

static void http_close(httpd_handle_t hd, int sockfd)
{
    (void)hd;
    if (sockfd >= 0 && sockfd == s_audio_fd) {
        s_audio_fd = -1;
        nino_ws_stop();
    }
    close(sockfd);
}

static esp_err_t status_get(httpd_req_t *req)
{
    nino_bot_info_t info;
    nino_bot_info(&info);
    char name[96];
    char ssid[80];
    char fw[64];
    json_escape(name, sizeof name, info.name);
    json_escape(ssid, sizeof ssid, info.ssid);
    json_escape(fw, sizeof fw, info.firmware);

    char mac[13];
    nino_wifi_sta_mac_hex(mac);
    char json[640];
    snprintf(json, sizeof json,
             "{\"device_name\":\"%s\",\"device_id\":\"%s\",\"mac\":\"%s\",\"wifi_ssid\":\"%s\",\"volume\":%d,"
             "\"firmware\":\"%s\",\"ip\":\"%s\",\"mdns_host\":\"%s\","
             "\"face_track\":{\"enabled\":false}}",
             name, mac, mac, ssid, info.volume, fw, info.ip, info.mdns_host);
    return send_json(req, 200, json);
}

static esp_err_t volume_route(httpd_req_t *req)
{
    if (req->method == HTTP_GET) {
        nino_bot_info_t info;
        nino_bot_info(&info);
        char json[48];
        snprintf(json, sizeof json, "{\"ok\":true,\"volume\":%d}", info.volume);
        return send_json(req, 200, json);
    }

    char body[64];
    if (read_small(req, body, sizeof body) != ESP_OK) {
        return send_json(req, 400, "{\"ok\":false,\"error\":\"bad_json\"}");
    }
    int volume = -1;
    if (!json_int(body, "volume", &volume)) {
        return send_json(req, 400, "{\"ok\":false,\"error\":\"bad_json\"}");
    }
    esp_err_t err = nino_volume_set(volume);
    if (err == ESP_ERR_INVALID_ARG) {
        return send_json(req, 400, "{\"ok\":false,\"error\":\"bad_volume\"}");
    }
    if (err != ESP_OK) {
        return send_json(req, 500, "{\"ok\":false,\"error\":\"store\"}");
    }
    char json[48];
    snprintf(json, sizeof json, "{\"ok\":true,\"volume\":%d}", volume);
    return send_json(req, 200, json);
}

static esp_err_t name_route(httpd_req_t *req)
{
    if (req->method == HTTP_GET) {
        nino_bot_info_t info;
        nino_bot_info(&info);
        char name[96];
        json_escape(name, sizeof name, info.name);
        char json[160];
        snprintf(json, sizeof json, "{\"ok\":true,\"device_name\":\"%s\"}", name);
        return send_json(req, 200, json);
    }

    char body[128];
    if (read_small(req, body, sizeof body) != ESP_OK) {
        return send_json(req, 400, "{\"ok\":false,\"error\":\"bad_json\"}");
    }
    char name[49];
    if (!json_str(body, "device_name", name, sizeof name)) {
        return send_json(req, 400, "{\"ok\":false,\"error\":\"bad_json\"}");
    }
    trim(name);
    if (!text_ok(name)) {
        return send_json(req, 400, "{\"ok\":false,\"error\":\"bad_name\"}");
    }
    if (nino_device_name_set(name) != ESP_OK) {
        return send_json(req, 500, "{\"ok\":false,\"error\":\"store\"}");
    }
    char escaped[96];
    json_escape(escaped, sizeof escaped, name);
    char json[160];
    snprintf(json, sizeof json, "{\"ok\":true,\"device_name\":\"%s\"}", escaped);
    return send_json(req, 200, json);
}

static esp_err_t wifi_status_get(httpd_req_t *req)
{
    nino_bot_info_t info;
    nino_bot_info(&info);
    char ssid[80];
    json_escape(ssid, sizeof ssid, info.ssid);
    char json[192];
    snprintf(json, sizeof json,
             "{\"state\":%d,\"connected\":%s,\"ip\":\"%s\",\"ssid\":\"%s\"}",
             info.wifi_state, info.connected ? "true" : "false", info.ip, ssid);
    return send_json(req, 200, json);
}

static esp_err_t wifi_config_post(httpd_req_t *req)
{
    char body[384];
    if (read_small(req, body, sizeof body) != ESP_OK) {
        return send_json(req, 400, "{\"ok\":false,\"error\":\"bad_json\"}");
    }
    char ssid[33];
    char password[65];
    char voice[160];
    password[0] = '\0';
    bool have_ssid = json_str(body, "ssid", ssid, sizeof ssid);
    bool have_voice = json_str(body, "voice_ws", voice, sizeof voice);
    if (!have_ssid && !have_voice) {
        return send_json(req, 400, "{\"ok\":false,\"error\":\"bad_json\"}");
    }
    if (have_ssid) {
        json_str(body, "password", password, sizeof password);
        trim(ssid);
        esp_err_t err = nino_wifi_apply(ssid, password);
        if (err == ESP_ERR_INVALID_ARG) {
            return send_json(req, 400, "{\"ok\":false,\"error\":\"bad_wifi\"}");
        }
        if (err != ESP_OK) {
            return send_json(req, 500, "{\"ok\":false,\"error\":\"store\"}");
        }
    }
    if (have_voice) {
        trim(voice);
        if (nino_server_set_voice_url(voice) != ESP_OK) {
            return send_json(req, 400, "{\"ok\":false,\"error\":\"bad_voice_url\"}");
        }
    }
    return send_json(req, 200, "{\"ok\":true,\"state\":1}");
}

static esp_err_t enqueue_result(httpd_req_t *req, esp_err_t err)
{
    if (err == ESP_OK) {
        return send_json(req, 200, "{\"ok\":true,\"queued\":true}");
    }
    if (err == ESP_ERR_INVALID_ARG) {
        return send_json(req, 400, "{\"ok\":false,\"error\":\"bad_wav\"}");
    }
    if (err == ESP_ERR_NOT_SUPPORTED) {
        return send_json(req, 409, "{\"ok\":false,\"error\":\"busy\"}");
    }
    if (err == ESP_ERR_NOT_ALLOWED) {
        return send_json(req, 503, "{\"ok\":false,\"error\":\"queue_full\"}");
    }
    if (err == ESP_ERR_INVALID_STATE) {
        return send_json(req, 503, "{\"ok\":false,\"error\":\"not_ready\"}");
    }
    return send_json(req, 500, "{\"ok\":false,\"error\":\"no_mem\"}");
}

static esp_err_t play_wav_post(httpd_req_t *req)
{
    if (req->content_len == 0 || req->content_len > WAV_MAX) {
        httpd_resp_set_hdr(req, "Connection", "close");
        return send_json(req, 413, "{\"ok\":false,\"error\":\"too_large\"}");
    }
    if (!nino_stream_ready()) {
        httpd_resp_set_hdr(req, "Connection", "close");
        return send_json(req, 503, "{\"ok\":false,\"error\":\"not_ready\"}");
    }

    uint8_t *wav = heap_caps_malloc(req->content_len, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (wav == NULL) {
        wav = malloc(req->content_len);
    }
    if (wav == NULL) {
        return send_json(req, 500, "{\"ok\":false,\"error\":\"no_mem\"}");
    }

    size_t total = 0;
    esp_err_t read_err = ESP_OK;
    while (total < req->content_len && read_err == ESP_OK) {
        int got = httpd_req_recv(req, (char *)wav + total, req->content_len - total);
        if (got == HTTPD_SOCK_ERR_TIMEOUT) {
            continue;
        }
        if (got <= 0) {
            read_err = ESP_FAIL;
            break;
        }
        total += (size_t)got;
    }
    if (read_err != ESP_OK || total != req->content_len) {
        free(wav);
        return send_json(req, 400, "{\"ok\":false,\"error\":\"recv\"}");
    }

    char stream[8];
    bool gapless = false;
    if (httpd_req_get_hdr_value_str(req, "X-Nino-Stream", stream, sizeof stream) == ESP_OK) {
        gapless = stream[0] == '1';
    }
    char eye[24];
    if (httpd_req_get_hdr_value_str(req, "X-Nino-Eye-Expression", eye, sizeof eye) == ESP_OK) {
        ESP_LOGI(TAG, "eye %s", eye);
    }
    char voice_url[160];
    if (httpd_req_get_hdr_value_str(req, "X-Nino-Voice-Ws-Url", voice_url, sizeof voice_url) == ESP_OK) {
        nino_server_set_voice_url(voice_url);
    }

    esp_err_t err = nino_wav_enqueue(wav, total, gapless);
    char ack[8];
    if (err == ESP_OK &&
        httpd_req_get_hdr_value_str(req, "X-Nino-Prompt-Ack", ack, sizeof ack) == ESP_OK &&
        ack[0] == '1') {
        nino_server_note_prompt_ack();
    }
    free(wav);
    return enqueue_result(req, err);
}

static esp_err_t play_ctrl(httpd_req_t *req)
{
    if (strcmp(req->uri, "/play_wav/pause") == 0) {
        nino_stream_pause();
        return send_json(req, 200, "{\"ok\":true,\"paused\":true}");
    }
    if (strcmp(req->uri, "/play_wav/resume") == 0) {
        nino_stream_resume();
        return send_json(req, 200, "{\"ok\":true,\"paused\":false}");
    }
    if (strcmp(req->uri, "/play_wav/stop") == 0) {
        nino_wav_stop();
        return send_json(req, 200, "{\"ok\":true,\"stopped\":true}");
    }
    return send_json(req, 404, "{\"ok\":false}");
}

static esp_err_t actions_get(httpd_req_t *req)
{
    char json[1024];
    int head = snprintf(json, sizeof json, "{\"ok\":true,\"actions\":[");
    if (head < 0 || (size_t)head >= sizeof json) {
        return send_json(req, 500, "{\"ok\":false,\"error\":\"list\"}");
    }
    size_t used = (size_t)head;
    const size_t count = nino_action_app_count();
    for (size_t i = 0; i < count; i++) {
        const char *name = nino_action_app_name(i);
        char escaped[64];
        json_escape(escaped, sizeof escaped, name != NULL ? name : "");
        int wrote = snprintf(json + used, sizeof json - used, "%s\"%s\"", i == 0 ? "" : ",", escaped);
        if (wrote < 0 || used + (size_t)wrote + 3 >= sizeof json) {
            return send_json(req, 500, "{\"ok\":false,\"error\":\"list\"}");
        }
        used += (size_t)wrote;
    }
    memcpy(json + used, "]}", 3);
    return send_json(req, 200, json);
}

static esp_err_t action_play_post(httpd_req_t *req)
{
    char body[128];
    if (read_small(req, body, sizeof body) != ESP_OK) {
        return send_json(req, 400, "{\"ok\":false,\"error\":\"bad_json\"}");
    }
    char name[32];
    if (!json_str(body, "name", name, sizeof name)) {
        return send_json(req, 400, "{\"ok\":false,\"error\":\"bad_json\"}");
    }
    esp_err_t err = nino_action_app_play(name);
    if (err == ESP_ERR_NOT_FOUND) {
        return send_json(req, 404, "{\"ok\":false,\"error\":\"unknown_action\"}");
    }
    if (err == ESP_ERR_INVALID_STATE) {
        return send_json(req, 409, "{\"ok\":false,\"error\":\"busy\"}");
    }
    if (err != ESP_OK) {
        return send_json(req, 400, "{\"ok\":false,\"error\":\"bad_json\"}");
    }
    char escaped[64];
    char reply[128];
    json_escape(escaped, sizeof escaped, name);
    snprintf(reply, sizeof reply, "{\"ok\":true,\"name\":\"%s\"}", escaped);
    return send_json(req, 200, reply);
}

static esp_err_t action_stop_post(httpd_req_t *req)
{
    if (req->content_len > 0) {
        char body[64];
        if (req->content_len >= sizeof body || read_small(req, body, sizeof body) != ESP_OK) {
            return send_json(req, 400, "{\"ok\":false,\"error\":\"bad_json\"}");
        }
    }
    nino_action_app_stop();
    return send_json(req, 200, "{\"ok\":true,\"stopped\":true}");
}

static esp_err_t battery_get(httpd_req_t *req)
{
    if (req->method == HTTP_POST && req->content_len > 0) {
        char body[64];
        if (req->content_len >= sizeof body || read_small(req, body, sizeof body) != ESP_OK) {
            return send_json(req, 400, "{\"ok\":false,\"error\":\"bad_json\"}");
        }
    }
    nino_battery_sample_t sample;
    esp_err_t read_err = nino_battery_adc_read(&sample);
    if (read_err == ESP_ERR_NOT_SUPPORTED) {
        return send_json(req, 503, "{\"ok\":false,\"error\":\"adc_disabled\"}");
    }
    if (read_err != ESP_OK) {
        return send_json(req, 503, "{\"ok\":false,\"error\":\"adc_not_ready\"}");
    }
    const char *reason = nino_battery_absent_reason(&sample);
    char json[256];
    if (reason != NULL) {
        snprintf(json, sizeof json,
                 "{\"ok\":true,\"present\":false,\"reason\":\"%s\","
                 "\"adc_mv\":%ld,\"battery_mv\":%ld,\"percent\":%u,\"raw\":%d,\"raw_span\":%d}",
                 reason, (long)sample.adc_mv, (long)sample.battery_mv,
                 (unsigned)sample.percent, (int)sample.raw, (int)sample.raw_span);
    } else {
        snprintf(json, sizeof json,
                 "{\"ok\":true,\"present\":true,"
                 "\"adc_mv\":%ld,\"battery_mv\":%ld,\"percent\":%u,\"raw\":%d,\"raw_span\":%d}",
                 (long)sample.adc_mv, (long)sample.battery_mv,
                 (unsigned)sample.percent, (int)sample.raw, (int)sample.raw_span);
    }
    return send_json(req, 200, json);
}

static esp_err_t play_status_get(httpd_req_t *req)
{
    bool playing = false;
    bool paused = false;
    bool suspended = false;
    int queued = 0;
    nino_wav_status(&playing, &paused, &suspended, &queued);
    char json[128];
    snprintf(json, sizeof json,
             "{\"ok\":true,\"playing\":%s,\"paused\":%s,\"suspended\":%s,\"queued\":%d}",
             playing ? "true" : "false",
             paused ? "true" : "false",
             suspended ? "true" : "false",
             queued);
    return send_json(req, 200, json);
}

static esp_err_t ws_status(httpd_req_t *req)
{
    if (req->method == HTTP_GET) {
        return ESP_OK;
    }
    httpd_ws_frame_t frame;
    memset(&frame, 0, sizeof frame);
    esp_err_t err = httpd_ws_recv_frame(req, &frame, 0);
    if (err != ESP_OK) {
        return err;
    }
    if (frame.len == 0 || frame.len > 256) {
        return ESP_OK;
    }
    uint8_t *buf = calloc(1, frame.len + 1);
    if (buf == NULL) {
        return ESP_ERR_NO_MEM;
    }
    frame.payload = buf;
    err = httpd_ws_recv_frame(req, &frame, frame.len);
    if (err == ESP_OK && frame.type == HTTPD_WS_TYPE_TEXT) {
        err = ws_send_here(req, "{\"ok\":true}");
    }
    free(buf);
    return err;
}

static void handle_ws_text(httpd_req_t *req, const char *text)
{
    char cmd[16];
    if (!json_str(text, "cmd", cmd, sizeof cmd)) {
        ws_send_here(req, "{\"ok\":false,\"error\":\"bad_cmd\"}");
        return;
    }
    if (strcmp(cmd, "ping") == 0) {
        ws_send_here(req, "{\"ok\":true}");
        return;
    }
    if (strcmp(cmd, "start") == 0) {
        int rate = 22050;
        int channels = 1;
        int bits = 16;
        json_int(text, "rate", &rate);
        json_int(text, "channels", &channels);
        json_int(text, "bits", &bits);
        esp_err_t err = nino_ws_start((uint32_t)rate, channels, bits);
        if (err == ESP_ERR_NOT_SUPPORTED) {
            ws_send_here(req, "{\"ok\":false,\"error\":\"busy\"}");
        } else if (err == ESP_ERR_INVALID_ARG) {
            ws_send_here(req, "{\"ok\":false,\"error\":\"invalid_format\"}");
        } else if (err != ESP_OK) {
            ws_send_here(req, "{\"ok\":false,\"error\":\"not_ready\"}");
        } else {
            ws_send_here(req, "{\"ok\":true,\"state\":\"buffering\"}");
        }
        return;
    }
    if (strcmp(cmd, "pause") == 0) {
        nino_stream_pause();
        char msg[160];
        nino_ws_status_json(msg, sizeof msg);
        ws_send_here(req, msg);
        return;
    }
    if (strcmp(cmd, "resume") == 0) {
        nino_stream_resume();
        char msg[160];
        nino_ws_status_json(msg, sizeof msg);
        ws_send_here(req, msg);
        return;
    }
    if (strcmp(cmd, "stop") == 0) {
        nino_ws_stop();
        ws_send_here(req, "{\"state\":\"idle\"}");
        return;
    }
    ws_send_here(req, "{\"ok\":false,\"error\":\"bad_cmd\"}");
}

static esp_err_t ws_audio(httpd_req_t *req)
{
    int fd = httpd_req_to_sockfd(req);
    if (req->method == HTTP_GET) {
        if (s_audio_fd >= 0 && s_audio_fd != fd) {
            queue_note(req->handle, fd, true, "{\"ok\":false,\"error\":\"busy\"}");
            return ESP_OK;
        }
        s_audio_fd = fd;
        return ESP_OK;
    }

    if (fd != s_audio_fd && s_audio_fd >= 0) {
        ws_send_here(req, "{\"ok\":false,\"error\":\"busy\"}");
        return ESP_OK;
    }
    s_audio_fd = fd;

    httpd_ws_frame_t frame;
    memset(&frame, 0, sizeof frame);
    esp_err_t err = httpd_ws_recv_frame(req, &frame, 0);
    if (err != ESP_OK) {
        return err;
    }
    if (frame.type == HTTPD_WS_TYPE_CLOSE) {
        return ESP_OK;
    }
    if (frame.len == 0) {
        return ESP_OK;
    }
    if (frame.len > 32768) {
        ESP_LOGW(TAG, "audio frame is %u bytes", (unsigned)frame.len);
        httpd_sess_trigger_close(req->handle, fd);
        return ESP_OK;
    }

    uint8_t *buf = malloc(frame.len);
    if (buf == NULL) {
        return ESP_ERR_NO_MEM;
    }
    frame.payload = buf;
    err = httpd_ws_recv_frame(req, &frame, frame.len);
    if (err != ESP_OK) {
        free(buf);
        return err;
    }

    if (frame.type == HTTPD_WS_TYPE_TEXT) {
        char text[256];
        size_t n = frame.len < sizeof text - 1 ? frame.len : sizeof text - 1;
        memcpy(text, buf, n);
        text[n] = '\0';
        handle_ws_text(req, text);
    } else if (frame.type == HTTPD_WS_TYPE_BINARY) {
        esp_err_t feed = nino_ws_feed(buf, frame.len);
        if (feed == ESP_ERR_NO_MEM) {
            ws_send_here(req, "{\"state\":\"backpressure\"}");
        } else if (feed != ESP_OK) {
            ws_send_here(req, "{\"ok\":false,\"error\":\"bad_cmd\"}");
        }
    }
    free(buf);
    return ESP_OK;
}

esp_err_t nino_http_start(void)
{
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = 80;
    config.core_id = 0;
    config.stack_size = 8192;
    config.max_uri_handlers = 32;
    config.max_open_sockets = 6;
    config.lru_purge_enable = true;
    config.recv_wait_timeout = 10;
    config.send_wait_timeout = 10;
    config.close_fn = http_close;

    esp_err_t err = httpd_start(&s_server, &config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "HTTP server: %s", esp_err_to_name(err));
        return err;
    }

    const httpd_uri_t routes[] = {
        {.uri = "/status", .method = HTTP_GET, .handler = status_get},
        {.uri = "/volume", .method = HTTP_GET, .handler = volume_route},
        {.uri = "/volume", .method = HTTP_POST, .handler = volume_route},
        {.uri = "/speaker/volume", .method = HTTP_GET, .handler = volume_route},
        {.uri = "/speaker/volume", .method = HTTP_POST, .handler = volume_route},
        {.uri = "/device/name", .method = HTTP_GET, .handler = name_route},
        {.uri = "/device/name", .method = HTTP_POST, .handler = name_route},
        {.uri = "/api/wifi/status", .method = HTTP_GET, .handler = wifi_status_get},
        {.uri = "/api/wifi/config", .method = HTTP_POST, .handler = wifi_config_post},
        {.uri = "/play_wav", .method = HTTP_POST, .handler = play_wav_post},
        {.uri = "/play_wav/pause", .method = HTTP_POST, .handler = play_ctrl},
        {.uri = "/play_wav/resume", .method = HTTP_POST, .handler = play_ctrl},
        {.uri = "/play_wav/stop", .method = HTTP_POST, .handler = play_ctrl},
        {.uri = "/play_wav/status", .method = HTTP_GET, .handler = play_status_get},
        {.uri = "/actions", .method = HTTP_GET, .handler = actions_get},
        {.uri = "/actions/play", .method = HTTP_POST, .handler = action_play_post},
        {.uri = "/actions/stop", .method = HTTP_POST, .handler = action_stop_post},
        {.uri = "/battery", .method = HTTP_GET, .handler = battery_get},
        {.uri = "/battery", .method = HTTP_POST, .handler = battery_get},
        {.uri = "/ws/status", .method = HTTP_GET, .handler = ws_status, .is_websocket = true},
        {.uri = "/ws/audio-stream", .method = HTTP_GET, .handler = ws_audio, .is_websocket = true},
    };
    for (size_t i = 0; i < sizeof routes / sizeof routes[0]; i++) {
        err = httpd_register_uri_handler(s_server, &routes[i]);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "route %s: %s", routes[i].uri, esp_err_to_name(err));
            return err;
        }
    }
    if (s_http_extra == NULL) {
        const httpd_uri_t root = {.uri = "/", .method = HTTP_GET, .handler = status_get};
        err = httpd_register_uri_handler(s_server, &root);
        if (err == ESP_ERR_HTTPD_HANDLER_EXISTS) {
            err = ESP_OK;
        }
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "route /: %s", esp_err_to_name(err));
            return err;
        }
    }
    /* Bind can land while the routes above are being registered. */
    if (s_http_extra != NULL) {
        err = s_http_extra(s_server);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "camera routes: %s", esp_err_to_name(err));
            return err;
        }
    }
    ESP_LOGI(TAG, "routes ready");
    return ESP_OK;
}
