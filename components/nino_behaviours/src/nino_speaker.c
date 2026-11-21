#include "nino_speaker.h"

#include <stdlib.h>
#include <string.h>

#include "driver/i2s_std.h"
#include "esp_codec_dev.h"
#include "esp_codec_dev_defaults.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "minimp3.h"

static const char *TAG = "speaker";

/* Codec pins on the Waveshare ESP32-P4-Module-DEV-KIT.
 * GPIO9 is ES8311 DSDIN (speaker data). GPIO11 is ASDOUT (mic). PA is active high. */
#define NINO_I2S_MCLK   GPIO_NUM_13
#define NINO_I2S_BCLK   GPIO_NUM_12
#define NINO_I2S_WS     GPIO_NUM_10
#define NINO_I2S_DOUT   GPIO_NUM_9
#define NINO_I2S_DIN    GPIO_NUM_11
#define NINO_PA_GPIO    GPIO_NUM_53
#define NINO_VOLUME     80

static volatile int s_volume = NINO_VOLUME;
static int s_applied = -1;

extern const uint8_t boot_mp3_start[] asm("_binary_booting_upv3_mp3_start");
extern const uint8_t boot_mp3_end[] asm("_binary_booting_upv3_mp3_end");
extern const uint8_t hello_mp3_start[] asm("_binary_hello_therev3_mp3_start");
extern const uint8_t hello_mp3_end[] asm("_binary_hello_therev3_mp3_end");
extern const uint8_t touch_mp3_start[] asm("_binary_donttouch_mp3_start");
extern const uint8_t touch_mp3_end[] asm("_binary_donttouch_mp3_end");
extern const uint8_t obstacle_mp3_start[] asm("_binary_obstacle_mp3_start");
extern const uint8_t obstacle_mp3_end[] asm("_binary_obstacle_mp3_end");
extern const uint8_t battery_mp3_start[] asm("_binary_battery_mp3_start");
extern const uint8_t battery_mp3_end[] asm("_binary_battery_mp3_end");
extern const uint8_t oops_getup_mp3_start[] asm("_binary_oops_getup_mp3_start");
extern const uint8_t oops_getup_mp3_end[] asm("_binary_oops_getup_mp3_end");

static i2s_chan_handle_t s_tx;
static i2s_chan_handle_t s_rx;
static esp_codec_dev_handle_t s_codec;
static SemaphoreHandle_t s_lock;
static volatile bool s_clip_playing;
static bool s_ready;
static bool s_open;
static uint32_t s_open_rate;

static void codec_lock(void)
{
    if (s_lock != NULL) {
        xSemaphoreTakeRecursive(s_lock, portMAX_DELAY);
    }
}

static void codec_unlock(void)
{
    if (s_lock != NULL) {
        xSemaphoreGiveRecursive(s_lock);
    }
}

static esp_err_t ensure_rate(uint32_t rate)
{
    codec_lock();
    if (s_open && s_open_rate == rate) {
        codec_unlock();
        return ESP_OK;
    }
    if (s_open) {
        esp_codec_dev_close(s_codec);
        s_open = false;
    }

    esp_codec_dev_sample_info_t fs = {
        .bits_per_sample = 16,
        .channel = 2,
        .channel_mask = 0x03,
        .sample_rate = rate,
    };
    if (esp_codec_dev_open(s_codec, &fs) != ESP_CODEC_DEV_OK) {
        ESP_LOGE(TAG, "codec open at %lu Hz failed", (unsigned long)rate);
        codec_unlock();
        return ESP_FAIL;
    }
    if (esp_codec_dev_set_out_vol(s_codec, s_volume) != ESP_CODEC_DEV_OK) {
        ESP_LOGW(TAG, "volume set failed");
    } else {
        s_applied = s_volume;
    }
    if (esp_codec_dev_set_in_gain(s_codec, 24.0f) != ESP_CODEC_DEV_OK) {
        ESP_LOGW(TAG, "mic gain set failed");
    }
    s_open = true;
    s_open_rate = rate;
    codec_unlock();
    return ESP_OK;
}

static esp_err_t write_pcm(const uint8_t *pcm, uint32_t bytes, uint8_t channels)
{
    codec_lock();
    const void *data = pcm;
    uint32_t size = bytes;
    int16_t *stereo = NULL;

    if (channels == 1) {
        size_t samples = bytes / sizeof(int16_t);
        stereo = malloc(samples * 2 * sizeof(int16_t));
        if (stereo == NULL) {
            codec_unlock();
            return ESP_ERR_NO_MEM;
        }
        const int16_t *src = (const int16_t *)pcm;
        for (size_t i = 0; i < samples; i++) {
            stereo[2 * i] = src[i];
            stereo[2 * i + 1] = src[i];
        }
        data = stereo;
        size = (uint32_t)(samples * 2 * sizeof(int16_t));
    } else if (channels != 2) {
        ESP_LOGW(TAG, "unsupported channel count %u", channels);
        codec_unlock();
        return ESP_ERR_NOT_SUPPORTED;
    }

    int err = esp_codec_dev_write(s_codec, (void *)data, (int)size);
    free(stereo);
    codec_unlock();
    if (err != ESP_CODEC_DEV_OK) {
        ESP_LOGE(TAG, "speaker write failed");
        return ESP_FAIL;
    }
    return ESP_OK;
}

static esp_err_t play_buffer(const uint8_t *start, const uint8_t *end)
{
    if (!s_ready || start == NULL || end <= start) {
        return ESP_ERR_INVALID_STATE;
    }

    static mp3dec_t dec;
    static mp3d_sample_t pcm[MINIMP3_MAX_SAMPLES_PER_FRAME];
    mp3dec_init(&dec);

    const uint8_t *cursor = start;
    int remaining = (int)(end - start);
    bool rate_set = false;
    uint8_t channels = 2;
    esp_err_t result = ESP_OK;

    while (remaining > 0 && result == ESP_OK) {
        mp3dec_frame_info_t info;
        int samples = mp3dec_decode_frame(&dec, cursor, remaining, pcm, &info);
        if (info.frame_bytes <= 0) {
            break;
        }
        cursor += info.frame_bytes;
        remaining -= info.frame_bytes;
        if (samples <= 0) {
            continue;
        }
        if (!rate_set) {
            if (info.hz <= 0) {
                ESP_LOGE(TAG, "MP3 sample rate is missing");
                return ESP_FAIL;
            }
            channels = (uint8_t)info.channels;
            result = ensure_rate((uint32_t)info.hz);
            if (result != ESP_OK) {
                break;
            }
            rate_set = true;
            ESP_LOGI(TAG, "clip %d Hz, %u ch", info.hz, channels);
        }
        nino_speaker_apply();
        result = write_pcm((const uint8_t *)pcm,
                            (uint32_t)samples * channels * sizeof(mp3d_sample_t),
                            channels);
    }
    return result;
}

esp_err_t nino_speaker_init(i2c_master_bus_handle_t bus)
{
    if (bus == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_ready) {
        return ESP_OK;
    }

    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    chan_cfg.auto_clear = true;
    esp_err_t err = i2s_new_channel(&chan_cfg, &s_tx, &s_rx);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "I2S channel failed: %s", esp_err_to_name(err));
        return err;
    }

    i2s_std_config_t std_cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(44100),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = NINO_I2S_MCLK,
            .bclk = NINO_I2S_BCLK,
            .ws = NINO_I2S_WS,
            .dout = NINO_I2S_DOUT,
            .din = NINO_I2S_DIN,
            .invert_flags = {
                .mclk_inv = false,
                .bclk_inv = false,
                .ws_inv = false,
            },
        },
    };
    std_cfg.clk_cfg.mclk_multiple = I2S_MCLK_MULTIPLE_256;
    err = i2s_channel_init_std_mode(s_tx, &std_cfg);
    if (err == ESP_OK) {
        err = i2s_channel_init_std_mode(s_rx, &std_cfg);
    }
    /* Leave both channels disabled. The codec enables them on open.
     * Enabling here makes the next open disable a channel that is already off. */
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "I2S start failed: %s", esp_err_to_name(err));
        return err;
    }

    audio_codec_i2c_cfg_t i2c_cfg = {
        .port = I2C_NUM_0,
        .addr = ES8311_CODEC_DEFAULT_ADDR,
        .bus_handle = bus,
        .clock_speed_hz = 100000,
    };
    const audio_codec_ctrl_if_t *ctrl = audio_codec_new_i2c_ctrl(&i2c_cfg);
    audio_codec_i2s_cfg_t i2s_cfg = {
        .port = I2S_NUM_0,
        .rx_handle = s_rx,
        .tx_handle = s_tx,
    };
    const audio_codec_data_if_t *data = audio_codec_new_i2s_data(&i2s_cfg);
    const audio_codec_gpio_if_t *gpio = audio_codec_new_gpio();
    if (ctrl == NULL || data == NULL || gpio == NULL) {
        ESP_LOGE(TAG, "codec interface alloc failed");
        return ESP_ERR_NO_MEM;
    }

    es8311_codec_cfg_t es_cfg = {
        .ctrl_if = ctrl,
        .gpio_if = gpio,
        .codec_mode = ESP_CODEC_DEV_WORK_MODE_BOTH,
        .use_mclk = true,
        .pa_pin = NINO_PA_GPIO,
        .hw_gain = {
            .pa_voltage = 5.0,
            .codec_dac_voltage = 3.3,
        },
    };
    const audio_codec_if_t *codec_if = es8311_codec_new(&es_cfg);
    if (codec_if == NULL) {
        ESP_LOGE(TAG, "ES8311 interface failed");
        return ESP_FAIL;
    }

    esp_codec_dev_cfg_t dev_cfg = {
        .dev_type = ESP_CODEC_DEV_TYPE_IN_OUT,
        .codec_if = codec_if,
        .data_if = data,
    };
    s_codec = esp_codec_dev_new(&dev_cfg);
    if (s_codec == NULL) {
        ESP_LOGE(TAG, "codec device failed");
        return ESP_FAIL;
    }
    s_lock = xSemaphoreCreateRecursiveMutex();
    if (s_lock == NULL) {
        return ESP_ERR_NO_MEM;
    }
    s_ready = true;
    ESP_LOGI(TAG, "ES8311 ready, PA GPIO %d", (int)NINO_PA_GPIO);
    return ESP_OK;
}

esp_err_t nino_speaker_set_volume(int volume)
{
    if (volume < 0 || volume > 100) {
        return ESP_ERR_INVALID_ARG;
    }
    s_volume = volume;
    return ESP_OK;
}

void nino_speaker_apply(void)
{
    codec_lock();
    int volume = s_volume;
    if (!s_open || s_codec == NULL || volume == s_applied) {
        codec_unlock();
        return;
    }
    if (esp_codec_dev_set_out_vol(s_codec, volume) != ESP_CODEC_DEV_OK) {
        ESP_LOGW(TAG, "volume set failed");
        codec_unlock();
        return;
    }
    s_applied = volume;
    codec_unlock();
}

int nino_speaker_get_volume(void)
{
    return s_volume;
}

esp_err_t nino_speaker_open_pcm(uint32_t rate_hz)
{
    if (!s_ready || rate_hz < 8000 || rate_hz > 48000) {
        return ESP_ERR_INVALID_STATE;
    }
    return ensure_rate(rate_hz);
}

esp_err_t nino_speaker_write_pcm(const void *stereo_pcm, size_t bytes)
{
    codec_lock();
    if (!s_open || s_codec == NULL || stereo_pcm == NULL || bytes == 0) {
        codec_unlock();
        return ESP_ERR_INVALID_STATE;
    }
    int err = esp_codec_dev_write(s_codec, (void *)stereo_pcm, (int)bytes);
    codec_unlock();
    if (err != ESP_CODEC_DEV_OK) {
        return ESP_FAIL;
    }
    return ESP_OK;
}

void nino_speaker_close_pcm(void)
{
    codec_lock();
    if (!s_open || s_codec == NULL) {
        codec_unlock();
        return;
    }
    esp_codec_dev_close(s_codec);
    s_open = false;
    s_applied = -1;
    codec_unlock();
}

bool nino_speaker_busy(void)
{
    return s_clip_playing;
}

esp_err_t nino_speaker_read_pcm(void *mono_pcm, size_t bytes, size_t *got)
{
    if (mono_pcm == NULL || got == NULL || bytes < sizeof(int16_t) || (bytes % sizeof(int16_t)) != 0) {
        return ESP_ERR_INVALID_ARG;
    }
    *got = 0;
    if (!s_ready) {
        return ESP_ERR_INVALID_STATE;
    }
    codec_lock();
    bool opened = s_open;
    uint32_t rate = s_open_rate;
    codec_unlock();
    if (!opened && ensure_rate(16000) != ESP_OK) {
        return ESP_FAIL;
    }
    if (!opened) {
        rate = 16000;
    }

    size_t want = bytes / sizeof(int16_t);
    size_t native = want;
    if (rate > 16000) {
        native = (want * rate) / 16000;
    } else if (rate > 0 && rate < 16000) {
        native = want;
    }
    if (native < 1) {
        native = 1;
    }
    int16_t *stereo = malloc(native * 2 * sizeof(int16_t));
    if (stereo == NULL) {
        return ESP_ERR_NO_MEM;
    }
    codec_lock();
    int err = ESP_CODEC_DEV_WRONG_STATE;
    if (s_open) {
        err = esp_codec_dev_read(s_codec, stereo, (int)(native * 2 * sizeof(int16_t)));
    }
    rate = s_open_rate;
    codec_unlock();
    if (err != ESP_CODEC_DEV_OK) {
        free(stereo);
        return ESP_FAIL;
    }

    int16_t *mono = mono_pcm;
    for (size_t i = 0; i < want; i++) {
        size_t src = (rate <= 16000) ? i : (i * rate) / 16000;
        if (src >= native) {
            src = native - 1;
        }
        int32_t left = stereo[2 * src];
        int32_t right = stereo[2 * src + 1];
        int32_t la = left < 0 ? -left : left;
        int32_t ra = right < 0 ? -right : right;
        /* The ES8311 mic is one slot. Averaging it with a quiet slot halves the level. */
        mono[i] = (int16_t)(la >= ra ? left : right);
    }
    free(stereo);
    *got = want * sizeof(int16_t);
    return ESP_OK;
}

esp_err_t nino_speaker_play(nino_clip_t clip)
{
    const uint8_t *start = NULL;
    const uint8_t *end = NULL;
    const char *name = "clip";

    switch (clip) {
    case NINO_CLIP_BOOT:
        start = boot_mp3_start;
        end = boot_mp3_end;
        name = "booting up";
        break;
    case NINO_CLIP_HELLO:
        start = hello_mp3_start;
        end = hello_mp3_end;
        name = "hello";
        break;
    case NINO_CLIP_DONT_TOUCH:
        start = touch_mp3_start;
        end = touch_mp3_end;
        name = "don't touch";
        break;
    case NINO_CLIP_OBSTACLE:
        start = obstacle_mp3_start;
        end = obstacle_mp3_end;
        name = "obstacle";
        break;
    case NINO_CLIP_BATTERY:
        start = battery_mp3_start;
        end = battery_mp3_end;
        name = "battery";
        break;
    case NINO_CLIP_OOPS_GETUP:
        start = oops_getup_mp3_start;
        end = oops_getup_mp3_end;
        name = "oops getup";
        break;
    default:
        return ESP_ERR_INVALID_ARG;
    }

    ESP_LOGI(TAG, "play %s", name);
    s_clip_playing = true;
    esp_err_t err = play_buffer(start, end);
    s_clip_playing = false;
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "%s did not finish: %s", name, esp_err_to_name(err));
    }
    return err;
}
