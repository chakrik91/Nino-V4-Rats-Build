/*
 * App audio queue. WAV clips follow the byte-push contract. WebSocket PCM
 * follows the real-time contract. One owner at a time. The body task pumps.
 */
#include "nino_net_priv.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"

static const char *TAG = "nino_stream";

#define CLIP_SLOTS 16
#define PUMP_SAMPLES 640
#define WS_SAMPLES 11024
#define GRACE_US 400000

typedef enum {
    STREAM_NONE = 0,
    STREAM_WAV,
    STREAM_WS,
} stream_owner_t;

typedef struct {
    int16_t *pcm;
    size_t samples;
    size_t index;
    uint32_t rate;
    bool gapless;
} clip_t;

static SemaphoreHandle_t s_lock;
static nino_net_audio_ops_t s_ops;
static clip_t s_clips[CLIP_SLOTS];
static size_t s_head;
static size_t s_count;
static stream_owner_t s_owner;
static bool s_user_paused;
static bool s_preempt;
static bool s_need_close;
static int64_t s_grace_us;

static int16_t *s_ring;
static size_t s_cap;
static size_t s_r;
static size_t s_w;
static size_t s_fill;
static uint32_t s_ws_rate;
static int s_ws_channels = 1;
static bool s_ws_primed;
static bool s_ws_finished;
static uint32_t s_played;
static int64_t s_status_us;

static int16_t s_mono[PUMP_SAMPLES];
static int16_t s_stereo[PUMP_SAMPLES * 2];

static bool take(void)
{
    if (s_lock == NULL) {
        return false;
    }
    return xSemaphoreTake(s_lock, portMAX_DELAY) == pdTRUE;
}

static void give(void)
{
    xSemaphoreGive(s_lock);
}

static void free_clips_locked(void)
{
    for (int i = 0; i < CLIP_SLOTS; i++) {
        free(s_clips[i].pcm);
        s_clips[i].pcm = NULL;
        s_clips[i].samples = 0;
        s_clips[i].index = 0;
    }
    s_count = 0;
    s_head = 0;
}

void nino_stream_prepare(void)
{
    if (s_lock == NULL) {
        s_lock = xSemaphoreCreateMutex();
    }
}

void nino_stream_bind(const nino_net_audio_ops_t *ops)
{
    nino_stream_prepare();
    if (ops != NULL) {
        s_ops = *ops;
    }
}

void nino_net_bind_audio(const nino_net_audio_ops_t *ops)
{
    nino_stream_bind(ops);
}

esp_err_t nino_stream_set_volume(int volume)
{
    if (s_ops.set_volume == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    return s_ops.set_volume(volume);
}

int nino_stream_get_volume(void)
{
    if (s_ops.get_volume == NULL) {
        return -1;
    }
    return s_ops.get_volume();
}

bool nino_stream_ready(void)
{
    return s_ops.open_pcm != NULL;
}

static uint16_t rd16(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static uint32_t rd32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static int16_t rd_s16(const uint8_t *p)
{
    return (int16_t)rd16(p);
}

static bool parse_wav(const uint8_t *wav, size_t len, uint32_t *rate, uint16_t *channels,
                      const uint8_t **data, size_t *data_len)
{
    if (len < 12 || memcmp(wav, "RIFF", 4) != 0 || memcmp(wav + 8, "WAVE", 4) != 0) {
        return false;
    }

    bool have_fmt = false;
    bool have_data = false;
    uint16_t format = 0;
    uint16_t ch = 0;
    uint16_t bits = 0;
    uint32_t hz = 0;
    size_t off = 12;

    while (off + 8 <= len) {
        uint32_t chunk = rd32(wav + off + 4);
        const uint8_t *payload = wav + off + 8;
        if ((size_t)chunk > len - off - 8) {
            break;
        }
        if (memcmp(wav + off, "fmt ", 4) == 0 && chunk >= 16) {
            format = rd16(payload);
            ch = rd16(payload + 2);
            hz = rd32(payload + 4);
            bits = rd16(payload + 14);
            if (format == 0xFFFE && chunk >= 40) {
                format = rd16(payload + 24);
            }
            have_fmt = true;
        } else if (memcmp(wav + off, "data", 4) == 0) {
            *data = payload;
            *data_len = chunk;
            have_data = true;
        }
        off += 8 + (size_t)chunk + (chunk & 1u);
    }

    if (!have_fmt || !have_data) {
        return false;
    }
    if (format != 1 || bits != 16 || (ch != 1 && ch != 2)) {
        return false;
    }
    if (hz < 8000 || hz > 48000) {
        return false;
    }
    size_t frame = (size_t)ch * sizeof(int16_t);
    if (*data_len < frame) {
        return false;
    }
    *data_len -= *data_len % frame;
    *rate = hz;
    *channels = ch;
    return true;
}

esp_err_t nino_wav_enqueue(const uint8_t *wav, size_t len, bool gapless)
{
    if (!nino_stream_ready()) {
        return ESP_ERR_INVALID_STATE;
    }
    uint32_t rate = 0;
    uint16_t channels = 0;
    const uint8_t *data = NULL;
    size_t data_len = 0;
    if (wav == NULL || !parse_wav(wav, len, &rate, &channels, &data, &data_len)) {
        return ESP_ERR_INVALID_ARG;
    }

    size_t samples = data_len / ((size_t)channels * sizeof(int16_t));
    int16_t *pcm = heap_caps_malloc(samples * sizeof(int16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (pcm == NULL) {
        pcm = malloc(samples * sizeof(int16_t));
    }
    if (pcm == NULL) {
        return ESP_ERR_NO_MEM;
    }
    if (channels == 1) {
        memcpy(pcm, data, samples * sizeof(int16_t));
    } else {
        for (size_t i = 0; i < samples; i++) {
            int32_t left = rd_s16(data + i * 4);
            int32_t right = rd_s16(data + i * 4 + 2);
            pcm[i] = (int16_t)((left + right) / 2);
        }
    }

    esp_err_t result = ESP_OK;
    bool queued = false;
    for (int attempt = 0; attempt < 40 && !queued; attempt++) {
        if (!take()) {
            free(pcm);
            return ESP_ERR_INVALID_STATE;
        }
        if (s_owner == STREAM_WS) {
            result = ESP_ERR_NOT_SUPPORTED;
            give();
            break;
        }
        if (s_count >= CLIP_SLOTS) {
            give();
            vTaskDelay(pdMS_TO_TICKS(25));
            result = ESP_ERR_NOT_ALLOWED;
            continue;
        }
        result = ESP_OK;
        size_t slot = (s_head + s_count) % CLIP_SLOTS;
        s_clips[slot].pcm = pcm;
        s_clips[slot].samples = samples;
        s_clips[slot].index = 0;
        s_clips[slot].rate = rate;
        s_clips[slot].gapless = gapless;
        s_count++;
        s_owner = STREAM_WAV;
        s_grace_us = 0;
        s_need_close = false;
        pcm = NULL;
        queued = true;
        ESP_LOGI(TAG, "wav queued %lu Hz, %u samples, %u waiting",
                 (unsigned long)rate, (unsigned)samples, (unsigned)(s_count - 1));
        give();
    }
    free(pcm);
    return result;
}

void nino_stream_pause(void)
{
    if (!take()) {
        return;
    }
    if (s_owner != STREAM_NONE || s_count > 0) {
        s_user_paused = true;
    }
    give();
}

void nino_stream_resume(void)
{
    if (!take()) {
        return;
    }
    s_user_paused = false;
    give();
}

void nino_wav_stop(void)
{
    if (!take()) {
        return;
    }
    if (s_owner != STREAM_WS) {
        free_clips_locked();
        s_owner = STREAM_NONE;
        s_user_paused = false;
        s_grace_us = 0;
        s_need_close = true;
    }
    give();
}

void nino_wav_status(bool *playing, bool *paused, bool *suspended, int *queued)
{
    bool is_playing = false;
    bool is_paused = false;
    bool is_suspended = false;
    int waiting = 0;
    if (take()) {
        size_t index = (s_count > 0) ? s_clips[s_head].index : 0;
        bool holding = s_user_paused || s_preempt;
        is_playing = s_owner == STREAM_WAV && s_count > 0 && !holding;
        is_paused = holding && (s_owner == STREAM_WAV || s_count > 0);
        is_suspended = is_paused && s_count > 0 && index > 0;
        waiting = s_count > 0 ? (int)s_count - 1 : 0;
        give();
    }
    if (playing != NULL) {
        *playing = is_playing;
    }
    if (paused != NULL) {
        *paused = is_paused;
    }
    if (suspended != NULL) {
        *suspended = is_suspended;
    }
    if (queued != NULL) {
        *queued = waiting;
    }
}

static void ring_write_locked(const int16_t *src, size_t samples)
{
    size_t first = s_cap - s_w;
    if (first > samples) {
        first = samples;
    }
    memcpy(s_ring + s_w, src, first * sizeof(int16_t));
    if (samples > first) {
        memcpy(s_ring, src + first, (samples - first) * sizeof(int16_t));
    }
    s_w = (s_w + samples) % s_cap;
    s_fill += samples;
}

static void ring_read_locked(int16_t *dst, size_t samples)
{
    size_t first = s_cap - s_r;
    if (first > samples) {
        first = samples;
    }
    memcpy(dst, s_ring + s_r, first * sizeof(int16_t));
    if (samples > first) {
        memcpy(dst + first, s_ring, (samples - first) * sizeof(int16_t));
    }
    s_r = (s_r + samples) % s_cap;
    s_fill -= samples;
}

esp_err_t nino_ws_start(uint32_t rate, int channels, int bits)
{
    if (!nino_stream_ready()) {
        return ESP_ERR_INVALID_STATE;
    }
    if (bits != 16 || (channels != 1 && channels != 2) || rate < 8000 || rate > 48000) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!take()) {
        return ESP_ERR_INVALID_STATE;
    }
    if (s_owner == STREAM_WAV && s_count > 0) {
        give();
        return ESP_ERR_NOT_SUPPORTED;
    }
    if (s_ring == NULL) {
        s_ring = heap_caps_malloc(WS_SAMPLES * sizeof(int16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (s_ring == NULL) {
            s_ring = malloc(WS_SAMPLES * sizeof(int16_t));
        }
        if (s_ring == NULL) {
            give();
            return ESP_ERR_NO_MEM;
        }
        s_cap = WS_SAMPLES;
    }
    free_clips_locked();
    s_r = 0;
    s_w = 0;
    s_fill = 0;
    s_played = 0;
    s_ws_primed = false;
    s_ws_finished = false;
    s_ws_rate = rate;
    s_ws_channels = channels;
    s_user_paused = false;
    s_grace_us = 0;
    s_need_close = false;
    s_owner = STREAM_WS;
    s_status_us = 0;
    give();
    ESP_LOGI(TAG, "pcm stream %lu Hz, %d ch", (unsigned long)rate, channels);
    return ESP_OK;
}

esp_err_t nino_ws_feed(const uint8_t *pcm, size_t len)
{
    if (pcm == NULL || len == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    int channels = s_ws_channels;
    if (channels == 2) {
        if (len < 4 || (len % 4) != 0) {
            return ESP_ERR_INVALID_ARG;
        }
    } else if ((len % 2) != 0) {
        return ESP_ERR_INVALID_ARG;
    }
    size_t samples = (channels == 2) ? len / 4 : len / 2;

    for (int attempt = 0; attempt < 10; attempt++) {
        if (!take()) {
            return ESP_ERR_INVALID_STATE;
        }
        if (s_owner != STREAM_WS || s_cap == 0) {
            give();
            return ESP_ERR_INVALID_STATE;
        }
        if (s_fill + samples <= s_cap) {
            if (channels == 1) {
                ring_write_locked((const int16_t *)pcm, samples);
            } else {
                for (size_t i = 0; i < samples; i++) {
                    int32_t left = rd_s16(pcm + i * 4);
                    int32_t right = rd_s16(pcm + i * 4 + 2);
                    int16_t mixed = (int16_t)((left + right) / 2);
                    ring_write_locked(&mixed, 1);
                }
            }
            give();
            return ESP_OK;
        }
        give();
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    return ESP_ERR_NO_MEM;
}

void nino_ws_finish(void)
{
    if (take()) {
        if (s_owner == STREAM_WS) {
            s_ws_finished = true;
        }
        give();
    }
}

void nino_ws_stop(void)
{
    if (!take()) {
        return;
    }
    if (s_owner == STREAM_WS) {
        s_owner = STREAM_NONE;
        s_fill = 0;
        s_r = 0;
        s_w = 0;
        s_user_paused = false;
        s_ws_primed = false;
        s_played = 0;
        s_need_close = true;
    }
    give();
}

void nino_ws_status_json(char *out, size_t out_len)
{
    if (out == NULL || out_len == 0) {
        return;
    }
    const char *state = "idle";
    uint32_t position = 0;
    uint32_t buffered = 0;
    if (take()) {
        if (s_owner == STREAM_WS && s_ws_rate > 0) {
            position = (uint32_t)(((uint64_t)s_played * 1000u) / s_ws_rate);
            buffered = (uint32_t)(((uint64_t)s_fill * 1000u) / s_ws_rate);
            if (s_user_paused || s_preempt) {
                state = "paused";
            } else if (!s_ws_primed && s_played > 0 && s_fill == 0) {
                state = "underrun";
            } else if (!s_ws_primed) {
                state = "buffering";
            } else {
                state = "playing";
            }
        }
        give();
    }
    if (strcmp(state, "playing") == 0 || strcmp(state, "buffering") == 0) {
        snprintf(out, out_len, "{\"state\":\"%s\",\"buffered_ms\":%lu,\"position_ms\":%lu}",
                 state, (unsigned long)buffered, (unsigned long)position);
    } else if (strcmp(state, "paused") == 0 || strcmp(state, "underrun") == 0) {
        snprintf(out, out_len, "{\"state\":\"%s\",\"position_ms\":%lu}",
                 state, (unsigned long)position);
    } else {
        snprintf(out, out_len, "{\"state\":\"idle\"}");
    }
}

void nino_net_preempt(bool hold)
{
    if (!take()) {
        s_preempt = hold;
        return;
    }
    s_preempt = hold;
    give();
}

bool nino_net_audio_active(void)
{
    if (!take()) {
        return false;
    }
    bool active = s_owner != STREAM_NONE || s_count > 0 || s_need_close;
    give();
    return active;
}

bool nino_net_pump(void)
{
    if (s_ops.open_pcm == NULL || !take()) {
        return false;
    }

    size_t samples = 0;
    uint32_t rate = 0;
    bool do_close = false;
    bool send_status = false;
    char status[160];
    status[0] = '\0';

    if (s_preempt) {
        give();
        return false;
    }

    if (s_need_close) {
        free_clips_locked();
        s_fill = 0;
        s_r = 0;
        s_w = 0;
        s_owner = STREAM_NONE;
        s_user_paused = false;
        s_grace_us = 0;
        s_ws_primed = false;
        s_need_close = false;
        do_close = true;
    } else if (!s_user_paused && s_owner == STREAM_WAV) {
        if (s_count == 0) {
            if (s_grace_us != 0 && esp_timer_get_time() >= s_grace_us) {
                s_grace_us = 0;
                s_owner = STREAM_NONE;
                do_close = true;
            }
        } else {
            clip_t *clip = &s_clips[s_head];
            size_t left = clip->samples - clip->index;
            samples = left > PUMP_SAMPLES ? PUMP_SAMPLES : left;
            memcpy(s_mono, clip->pcm + clip->index, samples * sizeof(int16_t));
            clip->index += samples;
            rate = clip->rate;
            s_grace_us = 0;
            if (clip->index >= clip->samples) {
                bool gapless = clip->gapless;
                free(clip->pcm);
                clip->pcm = NULL;
                s_head = (s_head + 1) % CLIP_SLOTS;
                s_count--;
                if (s_count == 0) {
                    if (gapless) {
                        s_grace_us = esp_timer_get_time() + GRACE_US;
                    } else {
                        s_owner = STREAM_NONE;
                        do_close = true;
                    }
                }
            }
        }
    } else if (!s_user_paused && s_owner == STREAM_WS && s_ws_rate > 0 && s_cap > 0) {
        size_t cushion = s_ws_rate / 10;
        if (!s_ws_primed && (s_fill >= cushion || s_ws_finished)) {
            s_ws_primed = true;
        }
        if (s_ws_primed && s_fill > 0) {
            samples = s_fill > PUMP_SAMPLES ? PUMP_SAMPLES : s_fill;
            ring_read_locked(s_mono, samples);
            rate = s_ws_rate;
            s_played += (uint32_t)samples;
        } else if (s_ws_primed && s_fill == 0) {
            s_ws_primed = false;
            if (s_ws_finished) {
                s_owner = STREAM_NONE;
                do_close = true;
                send_status = true;
            }
        }
    }

    if (s_owner == STREAM_WS) {
        int64_t now = esp_timer_get_time();
        if (s_status_us == 0 || now - s_status_us >= 500000) {
            s_status_us = now;
            send_status = true;
        }
    }
    give();

    if (send_status) {
        nino_ws_status_json(status, sizeof status);
        nino_http_ws_audio_send(status);
    }

    bool wrote = false;
    if (samples > 0 && rate > 0 && s_ops.open_pcm(rate) == ESP_OK && s_ops.write_pcm != NULL) {
        for (size_t i = 0; i < samples; i++) {
            s_stereo[2 * i] = s_mono[i];
            s_stereo[2 * i + 1] = s_mono[i];
        }
        wrote = s_ops.write_pcm(s_stereo, samples * 2 * sizeof(int16_t)) == ESP_OK;
    }
    if (do_close && s_ops.close_pcm != NULL) {
        s_ops.close_pcm();
    }
    return wrote;
}
