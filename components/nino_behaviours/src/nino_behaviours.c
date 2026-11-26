/*
 * Nino bring-up on HP0. This task owns the I2C bus: the speaker and the
 * sensors are used from here and nowhere else.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

#include "cam_stream.h"
#include "nino_actions.h"
#include "nino_battery.h"
#include "nino_eye.h"
#include "nino_net.h"
#include "nino_speaker.h"
#include "nino_wake.h"
#include "sirena_dxl.h"
#include "sirena_sensors.h"
#include "sdkconfig.h"
#include "usb_mic.h"

/* Contents of txt/v3 neutral.txt, embedded by the component build. */
extern const uint8_t nino_neutral_start[] asm("_binary_v3_neutral_txt_start");
extern const uint8_t nino_neutral_end[] asm("_binary_v3_neutral_txt_end");

static const char *TAG = "nino";

#define NINO_I2C_SDA       7
#define NINO_I2C_SCL       8
#define NINO_I2C_HZ        100000
#define NINO_READ_PERIOD   300
#define NINO_TASK_STACK    20480
#define NINO_POSE_MAX      24
#define NINO_DXL_WAIT_MS   20000
#define NINO_OBSTACLE_CM   15.0f
#define IMU_FALL_ROLL_DEG  70.0f
#define IMU_FALL_PITCH_DEG 89.0f
#define IMU_UPRIGHT_DEG    20.0f
#define IMU_FALL_CONFIRM   2
#define IMU_CLEAR_CONFIRM  5

static volatile bool s_ir_blocked;
#if CONFIG_NINO_SENSOR_IMU
static unsigned s_fall_hits;
static unsigned s_clear_hits;
static bool s_wait_upright;
#endif

bool nino_ir_blocked(void)
{
    return s_ir_blocked;
}

static void play_local(nino_clip_t clip)
{
    nino_net_preempt(true);
    nino_speaker_play(clip);
    nino_net_preempt(false);
}

#if CONFIG_NINO_SENSOR_IMU
static bool imu_motion_busy(void)
{
    return nino_action_busy() || nino_speaker_busy() || nino_net_audio_active();
}

static bool imu_fallen(const sirena_sensors_reading_t *sample)
{
    /* Tilt from gravity, not the fused pose. Fusion freezes while a pose plays. */
    return sample->imu_ok &&
           (fabsf(sample->accel_roll_deg) >= IMU_FALL_ROLL_DEG ||
            fabsf(sample->accel_pitch_deg) >= IMU_FALL_PITCH_DEG);
}

static bool imu_upright(const sirena_sensors_reading_t *sample)
{
    return sample->imu_ok &&
           fabsf(sample->accel_roll_deg) <= IMU_UPRIGHT_DEG &&
           fabsf(sample->accel_pitch_deg) <= IMU_UPRIGHT_DEG;
}

static void begin_getup(const sirena_sensors_reading_t *sample, bool speaker_ok)
{
    s_fall_hits = 0;
    s_clear_hits = 0;
    s_wait_upright = true;
    ESP_LOGW(TAG, "fallen accel roll %d pitch %d gyro %d %d %d dps — forward getup",
             (int)sample->accel_roll_deg, (int)sample->accel_pitch_deg,
             (int)sample->gyro_dps[0], (int)sample->gyro_dps[1], (int)sample->gyro_dps[2]);
    if (speaker_ok) {
        play_local(NINO_CLIP_OOPS_GETUP);
    }
    nino_action_play_name("forward getup");
    sirena_sensors_reset_orientation();
}

static void maybe_imu_getup(const sirena_sensors_reading_t *sample, bool speaker_ok)
{
    if (sample == NULL || !sample->imu_ok) {
        return;
    }
    if (imu_motion_busy()) {
        return;
    }
    if (s_wait_upright) {
        if (imu_fallen(sample)) {
            s_clear_hits = 0;
            return;
        }
        s_clear_hits++;
        if (s_clear_hits < IMU_CLEAR_CONFIRM) {
            return;
        }
        ESP_LOGI(TAG, "getup settled accel roll %d pitch %d (fused %d %d)",
                 (int)sample->accel_roll_deg, (int)sample->accel_pitch_deg,
                 (int)sample->roll_deg, (int)sample->pitch_deg);
        s_wait_upright = false;
        s_fall_hits = 0;
        s_clear_hits = 0;
        return;
    }
    if (!imu_fallen(sample)) {
        s_fall_hits = 0;
        return;
    }
    s_fall_hits++;
    if (s_fall_hits < IMU_FALL_CONFIRM) {
        return;
    }
    begin_getup(sample, speaker_ok);
}
#endif

/* Hello has finished. One tilt reading, the same fallen test as the loop. */
static void check_fallen_after_hello(bool speaker_ok)
{
#if !CONFIG_NINO_SENSOR_IMU
    (void)speaker_ok;
    return;
#else
    sirena_sensors_reading_t sample;
    if (sirena_sensors_bus() == NULL || sirena_sensors_read(&sample) != ESP_OK || !sample.imu_ok) {
        ESP_LOGW(TAG, "tilt after hello was not read");
        return;
    }
    ESP_LOGI(TAG, "after hello accel roll %d pitch %d gyro %d %d %d dps",
             (int)sample.accel_roll_deg, (int)sample.accel_pitch_deg,
             (int)sample.gyro_dps[0], (int)sample.gyro_dps[1], (int)sample.gyro_dps[2]);
    if (!imu_fallen(&sample)) {
        ESP_LOGI(TAG, "after hello the robot is upright");
        return;
    }
    if (nino_action_busy()) {
        ESP_LOGW(TAG, "after hello the robot is fallen, but an action is already running");
        return;
    }
    begin_getup(&sample, speaker_ok);
#endif
}

#if CONFIG_USB4MIC_ENABLE
/* Same floor the demo uses on the gained ReSpeaker stream. */
#define USB_QUERY_FLOOR 920

static esp_err_t voice_mic_read(void *mono_pcm, size_t bytes, size_t *got)
{
    if (mono_pcm == NULL || got == NULL || bytes < sizeof(int16_t)) {
        return ESP_ERR_INVALID_ARG;
    }
    *got = 0;
    if (!usb_mic_ready()) {
        usb_mic_reopen();
        return ESP_ERR_INVALID_STATE;
    }
    int samples = (int)(bytes / sizeof(int16_t));
    esp_err_t err = usb_mic_read((int16_t *)mono_pcm, samples);
    if (err != ESP_OK) {
        return err;
    }
    *got = (size_t)samples * sizeof(int16_t);
    return ESP_OK;
}

static int voice_speech_floor(void)
{
    uint32_t boost = usb_mic_pcm_boost();
    if (boost == 0) {
        boost = 1;
    }
    return (int)(USB_QUERY_FLOOR * boost);
}

static int voice_vad_divisor(void)
{
    if (usb_mic_uac_open() && USB_MIC_SW_GAIN_NUM > 1) {
        return USB_MIC_SW_GAIN_NUM;
    }
    return 1;
}

static int voice_level_boost(void)
{
    uint32_t boost = usb_mic_pcm_boost();
    return boost == 0 ? 1 : (int)boost;
}
#endif

static void start_network(bool speaker_ok)
{
    if (speaker_ok) {
        static const nino_net_audio_ops_t ops = {
            .set_volume = nino_speaker_set_volume,
            .get_volume = nino_speaker_get_volume,
            .open_pcm = nino_speaker_open_pcm,
            .write_pcm = nino_speaker_write_pcm,
            .close_pcm = nino_speaker_close_pcm,
        };
        nino_net_bind_audio(&ops);
    }
    nino_net_start();
#if CONFIG_USB4MIC_ENABLE
    {
        static const nino_server_mic_ops_t mic = {
            .read_pcm = voice_mic_read,
            .flush = usb_mic_flush,
            .speech_floor = voice_speech_floor,
            .vad_divisor = voice_vad_divisor,
            .level_boost = voice_level_boost,
        };
        nino_server_bind_mic(&mic);
        ESP_LOGI(TAG, "voice query uses the USB 4-mic");
    }
#elif speaker_ok
    {
        static const nino_server_mic_ops_t mic = {
            .read_pcm = nino_speaker_read_pcm,
        };
        nino_server_bind_mic(&mic);
    }
#endif
    char mac[13];
    nino_wifi_sta_mac_hex(mac);
    nino_server_link_start(mac);
    if (speaker_ok) {
        nino_wake_start();
    }
}

#if CONFIG_NINO_SENSOR_IMU || CONFIG_NINO_SENSOR_TOUCH || CONFIG_NINO_SENSOR_IR
static void log_reading(const sirena_sensors_reading_t *sample)
{
    if (sample->imu_ok) {
        int temp_whole = (int)sample->temp_c;
        int temp_frac = (int)((sample->temp_c - (float)temp_whole) * 100.0f);
        if (temp_frac < 0) {
            temp_frac = -temp_frac;
        }
        ESP_LOGI(TAG,
                 "imu roll %d.%d deg pitch %d.%d deg yaw %d.%d deg  tilt %d %d deg  gyro %d %d %d dps  temp %d.%02d C",
                 (int)sample->roll_deg, abs((int)(sample->roll_deg * 10.0f)) % 10,
                 (int)sample->pitch_deg, abs((int)(sample->pitch_deg * 10.0f)) % 10,
                 (int)sample->yaw_deg, abs((int)(sample->yaw_deg * 10.0f)) % 10,
                 (int)sample->accel_roll_deg, (int)sample->accel_pitch_deg,
                 (int)sample->gyro_dps[0],
                 (int)sample->gyro_dps[1],
                 (int)sample->gyro_dps[2],
                 temp_whole, temp_frac);
    } else {
        ESP_LOGI(TAG, "imu absent");
    }

    char ir[24];
    if (!sample->ir_ok) {
        snprintf(ir, sizeof(ir), "absent");
    } else if (!sample->ir_in_range) {
        snprintf(ir, sizeof(ir), "out of range");
    } else {
        int tenths = (int)(sample->distance_cm * 10.0f);
        snprintf(ir, sizeof(ir), "%d.%d cm", tenths / 10, tenths % 10);
    }
    ESP_LOGI(TAG, "touch %s keys 0x%03x  ir %s",
             sample->touch_ok ? "ok" : "absent",
             sample->touch_keys,
             ir);
}
#endif

static size_t load_neutral(sirena_dxl_goal_t *out, size_t max)
{
    const char *cursor = (const char *)nino_neutral_start;
    const char *end = (const char *)nino_neutral_end;
    size_t count = 0;

    while (cursor < end && count < max) {
        const char *line_end = cursor;
        while (line_end < end && *line_end != '\n') {
            line_end++;
        }

        char line[32];
        size_t length = (size_t)(line_end - cursor);
        if (length >= sizeof(line)) {
            length = sizeof(line) - 1;
        }
        memcpy(line, cursor, length);
        line[length] = '\0';

        int id = 0;
        int position = 0;
        if (sscanf(line, "%d,%d", &id, &position) == 2 &&
            id >= 1 && id <= 20 && position >= 0 && position <= 4095) {
            out[count].id = (uint8_t)id;
            out[count].position = (uint16_t)position;
            count++;
        }

        cursor = (line_end < end) ? line_end + 1 : end;
    }
    return count;
}

static void body_task(void *arg)
{
    (void)arg;
    ESP_LOGI(TAG, "getting ready");

    sirena_sensors_config_t sensors = {
        .sda_gpio = NINO_I2C_SDA,
        .scl_gpio = NINO_I2C_SCL,
        .scl_hz = NINO_I2C_HZ,
    };
    bool speaker_ok = false;
    if (sirena_sensors_init(&sensors) == ESP_OK) {
        speaker_ok = nino_speaker_init(sirena_sensors_bus()) == ESP_OK;
    } else {
        ESP_LOGE(TAG, "I2C bus did not start");
    }

    /* IMX219 shares this I2C bus (SDA GPIO7, SCL GPIO8, 100 kHz). */
    if (cam_stream_start() == ESP_OK) {
        nino_net_bind_http(cam_http_attach);
    } else {
        ESP_LOGE(TAG, "camera did not start");
    }

    bool usb_mic_on = false;
#if CONFIG_USB4MIC_ENABLE && CONFIG_USB4MIC_USB_PHY_ON_HEADER
    if (usb_mic_phy_init_for_header() == ESP_OK) {
        sirena_dxl_use_header_usb(true);
        usb_mic_on = true;
    } else {
        ESP_LOGW(TAG, "USB header phy did not start; the 4-mic stays off");
    }
#elif CONFIG_USB4MIC_ENABLE
    usb_mic_on = true;
#endif
    bool servos_ok = sirena_dxl_start() == ESP_OK;
    if (usb_mic_on) {
        vTaskDelay(pdMS_TO_TICKS(300));
        if (usb_mic_start() != ESP_OK) {
            ESP_LOGW(TAG, "USB 4-mic driver did not start");
        }
    }
    start_network(speaker_ok);
#if CONFIG_NINO_BATTERY_ADC
    if (nino_battery_adc_init() != ESP_OK) {
        ESP_LOGW(TAG, "battery ADC on GPIO 20 did not start");
    }
#else
    ESP_LOGI(TAG, "battery ADC is off in this build");
#endif
    if (speaker_ok) {
        play_local(NINO_CLIP_BOOT);
    }

#if CONFIG_NINO_SENSOR_IMU || CONFIG_NINO_SENSOR_TOUCH || CONFIG_NINO_SENSOR_IR
    if (sirena_sensors_bus() != NULL) {
        sirena_sensors_probe();
    }
#else
    ESP_LOGI(TAG, "IMU, touch and distance are off in this build");
#endif

    sirena_dxl_goal_t pose[NINO_POSE_MAX];
    size_t pose_count = load_neutral(pose, NINO_POSE_MAX);
    bool posed = false;
    if (servos_ok && pose_count > 0) {
        ESP_LOGI(TAG, "pinging %u servos", (unsigned)pose_count);
        posed = sirena_dxl_ping_and_pose(pose, pose_count, NINO_DXL_WAIT_MS) == ESP_OK;
    } else if (pose_count == 0) {
        ESP_LOGW(TAG, "neutral pose file had no positions");
    }

    if (!posed) {
        ESP_LOGW(TAG, "neutral pose did not complete");
    }

    ESP_LOGI(TAG, "ready");
    nino_cli_start();

#if CONFIG_NINO_SENSOR_TOUCH
    bool touch_down = false;
#endif
#if CONFIG_NINO_SENSOR_IR
    bool obstacle = false;
#endif
    bool hello_played = false;
#if CONFIG_NINO_SENSOR_IMU || CONFIG_NINO_SENSOR_TOUCH || CONFIG_NINO_SENSOR_IR
    unsigned log_tick = 0;
#endif
    TickType_t next_sensor = 0;
    while (true) {
        TickType_t now = xTaskGetTickCount();
        if (now >= next_sensor) {
            next_sensor = now + pdMS_TO_TICKS(NINO_READ_PERIOD);
#if CONFIG_NINO_SENSOR_IMU || CONFIG_NINO_SENSOR_TOUCH || CONFIG_NINO_SENSOR_IR
            sirena_sensors_reading_t sample;
            if (sirena_sensors_bus() != NULL && sirena_sensors_read(&sample) == ESP_OK) {
                if (log_tick++ % 7 == 0) {
                    log_reading(&sample);
                }

#if CONFIG_NINO_SENSOR_TOUCH
                if (sample.touch_ok) {
                    bool down = sample.touch_keys != 0;
                    if (down && !touch_down && speaker_ok) {
                        play_local(NINO_CLIP_DONT_TOUCH);
                    }
                    touch_down = down;
                }
#endif
#if CONFIG_NINO_SENSOR_IR
                if (sample.ir_ok) {
                    bool blocked = sample.distance_cm > 0.0f &&
                                   sample.distance_cm <= NINO_OBSTACLE_CM;
                    s_ir_blocked = blocked;
                    if (blocked && !obstacle && nino_walk_active() && speaker_ok) {
                        play_local(NINO_CLIP_OBSTACLE);
                    }
                    obstacle = blocked;
                } else {
                    s_ir_blocked = false;
                }
#endif
#if CONFIG_NINO_SENSOR_IMU
                maybe_imu_getup(&sample, speaker_ok);
#endif
            }
#endif
        }
        if (speaker_ok && !hello_played && nino_wifi_sta_ready(NULL)) {
            hello_played = true;
            play_local(NINO_CLIP_HELLO);
            check_fallen_after_hello(speaker_ok);
        }
        if (!nino_action_busy() && !nino_speaker_busy() && !nino_net_audio_active()) {
            nino_battery_event_t batt_event = nino_battery_take_event();
            if (batt_event != NINO_BATT_EVENT_NONE && speaker_ok) {
                play_local(NINO_CLIP_BATTERY);
            }
            if (batt_event == NINO_BATT_EVENT_STAND_SIT) {
                nino_action_play_name("battery stand sit");
            } else if (batt_event == NINO_BATT_EVENT_SIT_SLEEP) {
                nino_action_play_name("sit sleep");
            }
        }
        if (speaker_ok) {
            nino_speaker_apply();
        }
        nino_net_pump();
        vTaskDelay(pdMS_TO_TICKS(nino_net_audio_active() ? 5 : 50));
    }
}

esp_err_t sirena_robot_start(void)
{
    if (nino_eye_start() != ESP_OK) {
        ESP_LOGW(TAG, "OLED eye did not start");
    }
    BaseType_t ok = xTaskCreatePinnedToCore(body_task, "nino_body", NINO_TASK_STACK,
                                             NULL, 5, NULL, 0);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "body task was not created");
        return ESP_FAIL;
    }
    return ESP_OK;
}
