/*
 * Pack voltage on GPIO 20. One 16.8 V 4S pack.
 * Pack+ -- 22k -- GPIO20 -- 3.3k -- 3.3k -- GND
 * battery_mv = pin_mv * (22000 + 6600) / 6600
 */
#include "nino_battery.h"
#include "nino_actions.h"
#include "nino_net.h"
#include "nino_speaker.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "driver/gpio.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

static const char *TAG = "battery_adc";

#define BATT_ADC_UNIT ADC_UNIT_1
#define BATT_ADC_CHANNEL ADC_CHANNEL_4
#define BATT_ADC_ATTEN ADC_ATTEN_DB_12
#define BATT_ADC_GPIO 20

_Static_assert(BATT_ADC_GPIO != 19, "battery ADC GPIO must not steal SDIO CMD");

#define DIV_RTOP_OHM 22000
#define DIV_RBOT_OHM 6600

#define PACK_PCT_FULL_MV 16800
#define PACK_PCT_TOP_MV 15200
#define PACK_PCT_PLATEAU_MV 13867
#define PACK_PCT_LOW_MV 13333
#define PACK_PCT_EMPTY_MV 12000
#define PACK_PCT_AT_TOP 80
#define PACK_PCT_AT_PLATEAU 25
#define PACK_PCT_AT_LOW 10

#define SAMPLE_COUNT 16
#define OPEN_WARN_MV 80
#define RAW_MAX 4095
#define ATTEN12_FS_MV 3300
#define RAW_UNSTABLE_SPAN 120

#define LOG_TASK_STACK 3072
#define LOG_TASK_PRIO 4
#define LOG_PERIOD_DEFAULT_MS 1000
#define LOG_PERIOD_MIN_MS 200
#define LOG_PERIOD_MAX_MS 10000

#define LOW_CLEAR_MV 14000
#define LOW_MIN_VALID_MV 10700
#define LOW_MAX_VALID_MV 17600
#define BATT_WARN_ENTER_MV 12000
#define BATT_STAND_SIT_MV 11500
#define BATT_SIT_SLEEP_MV 11000
#define BATT_WARN_PERIOD_US 60000000LL
#define LOW_POLL_MS 2000
#define LOW_TASK_STACK 4096
#define LOW_TASK_PRIO 5

static adc_oneshot_unit_handle_t s_adc;
static adc_cali_handle_t s_cali;
static adc_unit_t s_unit = BATT_ADC_UNIT;
static adc_channel_t s_channel = BATT_ADC_CHANNEL;
static SemaphoreHandle_t s_lock;
static bool s_ready;
static TaskHandle_t s_log_task;
static volatile bool s_log_run;
static uint32_t s_log_period_ms = LOG_PERIOD_DEFAULT_MS;
static TaskHandle_t s_low_task;
static volatile bool s_low_alert;
static volatile nino_battery_event_t s_event;
static bool s_did_stand_sit;
static bool s_did_sit_sleep;
static int64_t s_warn_last_us;

static void start_low_monitor(void);

static int32_t adc_to_battery_mv(int32_t adc_mv)
{
    return (int32_t)(((int64_t)adc_mv * (DIV_RTOP_OHM + DIV_RBOT_OHM)) / DIV_RBOT_OHM);
}

static uint8_t lerp_percent(int32_t mv, int32_t lo_mv, int32_t hi_mv, uint8_t lo_pct, uint8_t hi_pct)
{
    if (hi_mv <= lo_mv) {
        return hi_pct;
    }
    int32_t pct = (int32_t)lo_pct + (int32_t)(hi_pct - lo_pct) * (mv - lo_mv) / (hi_mv - lo_mv);
    if (pct < 0) {
        return 0;
    }
    if (pct > 100) {
        return 100;
    }
    return (uint8_t)pct;
}

static uint8_t battery_percent(int32_t battery_mv)
{
    if (battery_mv >= PACK_PCT_FULL_MV) {
        return 100;
    }
    if (battery_mv >= PACK_PCT_TOP_MV) {
        return lerp_percent(battery_mv, PACK_PCT_TOP_MV, PACK_PCT_FULL_MV, PACK_PCT_AT_TOP, 100);
    }
    if (battery_mv >= PACK_PCT_PLATEAU_MV) {
        return lerp_percent(battery_mv, PACK_PCT_PLATEAU_MV, PACK_PCT_TOP_MV,
                            PACK_PCT_AT_PLATEAU, PACK_PCT_AT_TOP);
    }
    if (battery_mv >= PACK_PCT_LOW_MV) {
        return lerp_percent(battery_mv, PACK_PCT_LOW_MV, PACK_PCT_PLATEAU_MV,
                            PACK_PCT_AT_LOW, PACK_PCT_AT_PLATEAU);
    }
    if (battery_mv >= PACK_PCT_EMPTY_MV) {
        return lerp_percent(battery_mv, PACK_PCT_EMPTY_MV, PACK_PCT_LOW_MV, 0, PACK_PCT_AT_LOW);
    }
    return 0;
}

static const char *pack_name(int32_t battery_mv)
{
    (void)battery_mv;
    return "4S";
}

static void print_mv(int32_t mv)
{
    long abs_mv = labs((long)mv);
    printf("%ld.%03ld V", (long)(mv / 1000), abs_mv % 1000);
}

static int32_t raw_to_pin_mv(int raw)
{
    if (s_cali != NULL) {
        int pin_mv = 0;
        if (adc_cali_raw_to_voltage(s_cali, raw, &pin_mv) == ESP_OK) {
            return pin_mv;
        }
    }
    return (raw * ATTEN12_FS_MV) / RAW_MAX;
}

static void fill_sample(nino_battery_sample_t *out, int raw, int raw_span)
{
    int32_t adc_mv = raw_to_pin_mv(raw);
    out->raw = (int16_t)raw;
    out->raw_span = (int16_t)raw_span;
    out->adc_mv = adc_mv;
    out->battery_mv = adc_to_battery_mv(adc_mv);
    out->percent = battery_percent(out->battery_mv);
}

static const char *pack_absent_reason(bool read_ok, const nino_battery_sample_t *s)
{
    if (!read_ok || s == NULL) {
        return "adc_read_failed";
    }
    if (s->adc_mv > -OPEN_WARN_MV && s->adc_mv < OPEN_WARN_MV) {
        return "open_divider";
    }
    if (s->raw_span >= RAW_UNSTABLE_SPAN) {
        return "floating_gpio";
    }
    if (s->battery_mv < LOW_MIN_VALID_MV) {
        return "below_10_7v_or_unplugged";
    }
    if (s->battery_mv > LOW_MAX_VALID_MV) {
        return "implausible_high";
    }
    return NULL;
}

const char *nino_battery_absent_reason(const nino_battery_sample_t *sample)
{
    return pack_absent_reason(true, sample);
}

static bool motion_busy(void)
{
    return nino_action_busy() || nino_speaker_busy() || nino_net_audio_active();
}

static void post_event(nino_battery_event_t event)
{
    if (s_event == NINO_BATT_EVENT_NONE || event > s_event) {
        s_event = event;
    }
}

static void warn_if_open(int32_t pin_mv)
{
    if (pin_mv > -OPEN_WARN_MV && pin_mv < OPEN_WARN_MV) {
        ESP_LOGW(TAG,
                 "GPIO%d is %ld mV. Divider is not seeing the 16.8 V pack.",
                 BATT_ADC_GPIO, (long)pin_mv);
    }
}

static bool lock_take(void)
{
    return s_lock != NULL && xSemaphoreTake(s_lock, pdMS_TO_TICKS(200)) == pdTRUE;
}

static void lock_give(void)
{
    if (s_lock != NULL) {
        xSemaphoreGive(s_lock);
    }
}

static esp_err_t read_raw_avg(int *raw_out, int *span_out)
{
    int32_t sum = 0;
    int got = 0;
    int min_raw = RAW_MAX;
    int max_raw = 0;
    for (int i = 0; i < SAMPLE_COUNT; i++) {
        int raw = 0;
        esp_err_t err = adc_oneshot_read(s_adc, s_channel, &raw);
        if (err != ESP_OK) {
            return err;
        }
        if (raw < min_raw) {
            min_raw = raw;
        }
        if (raw > max_raw) {
            max_raw = raw;
        }
        sum += raw;
        got++;
    }
    *raw_out = sum / got;
    if (span_out != NULL) {
        *span_out = got > 0 ? (max_raw - min_raw) : 0;
    }
    return ESP_OK;
}

static void init_calibration(void)
{
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    adc_cali_curve_fitting_config_t cali_cfg = {
        .unit_id = s_unit,
        .chan = s_channel,
        .atten = BATT_ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    if (adc_cali_create_scheme_curve_fitting(&cali_cfg, &s_cali) == ESP_OK) {
        ESP_LOGI(TAG, "ADC curve-fitting calibration ready");
        return;
    }
#endif
    s_cali = NULL;
    ESP_LOGW(TAG, "ADC calibration unavailable; using 0-3300 mV scale");
}

esp_err_t nino_battery_adc_read(nino_battery_sample_t *out)
{
#if !CONFIG_NINO_BATTERY_ADC
    (void)out;
    return ESP_ERR_NOT_SUPPORTED;
#else
    if (!s_ready || s_adc == NULL || out == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (!lock_take()) {
        return ESP_ERR_TIMEOUT;
    }
    int raw = 0;
    int span = 0;
    esp_err_t err = read_raw_avg(&raw, &span);
    lock_give();
    if (err != ESP_OK) {
        return err;
    }
    fill_sample(out, raw, span);
    return ESP_OK;
#endif
}

esp_err_t nino_battery_adc_init(void)
{
#if !CONFIG_NINO_BATTERY_ADC
    ESP_LOGI(TAG, "battery ADC is off in this build");
    return ESP_ERR_NOT_SUPPORTED;
#else
    if (s_ready) {
        return ESP_OK;
    }
    if (s_lock == NULL) {
        s_lock = xSemaphoreCreateMutex();
        if (s_lock == NULL) {
            return ESP_ERR_NO_MEM;
        }
    }

    gpio_reset_pin((gpio_num_t)BATT_ADC_GPIO);
    gpio_set_direction((gpio_num_t)BATT_ADC_GPIO, GPIO_MODE_INPUT);
    gpio_pullup_dis((gpio_num_t)BATT_ADC_GPIO);
    gpio_pulldown_dis((gpio_num_t)BATT_ADC_GPIO);
    vTaskDelay(pdMS_TO_TICKS(20));
    ESP_LOGI(TAG, "GPIO%d pad digital=%d", BATT_ADC_GPIO,
             gpio_get_level((gpio_num_t)BATT_ADC_GPIO));

    adc_unit_t unit = BATT_ADC_UNIT;
    adc_channel_t channel = BATT_ADC_CHANNEL;
    esp_err_t err = adc_oneshot_io_to_channel(BATT_ADC_GPIO, &unit, &channel);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "GPIO%d is not an ADC pin: %s", BATT_ADC_GPIO, esp_err_to_name(err));
        return err;
    }
    s_unit = unit;
    s_channel = channel;

    adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id = unit,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    err = adc_oneshot_new_unit(&unit_cfg, &s_adc);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ADC unit init failed: %s", esp_err_to_name(err));
        return err;
    }

    adc_oneshot_chan_cfg_t chan_cfg = {
        .bitwidth = ADC_BITWIDTH_DEFAULT,
        .atten = BATT_ADC_ATTEN,
    };
    err = adc_oneshot_config_channel(s_adc, channel, &chan_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "GPIO%d ADC config failed: %s", BATT_ADC_GPIO, esp_err_to_name(err));
        (void)adc_oneshot_del_unit(s_adc);
        s_adc = NULL;
        return err;
    }

    init_calibration();
    s_ready = true;
    ESP_LOGI(TAG, "GPIO%d ADC%d_CH%d 16.8 V pack divider 22k / 6.6k scale %d/%d",
             BATT_ADC_GPIO, (int)s_unit + 1, (int)s_channel,
             DIV_RTOP_OHM + DIV_RBOT_OHM, DIV_RBOT_OHM);

    nino_battery_sample_t sample;
    if (nino_battery_adc_read(&sample) == ESP_OK) {
        ESP_LOGI(TAG, "boot GPIO%d raw=%d span=%d pin=%ld mV vin=%ld mV %u%% %s",
                 BATT_ADC_GPIO, (int)sample.raw, (int)sample.raw_span,
                 (long)sample.adc_mv, (long)sample.battery_mv,
                 (unsigned)sample.percent, pack_name(sample.battery_mv));
        warn_if_open(sample.adc_mv);
        const char *absent = pack_absent_reason(true, &sample);
        if (absent != NULL) {
            ESP_LOGI(TAG,
                     "low-battery check skipped (vin=%ld mV pin=%ld mV raw=%d span=%d reason=%s)",
                     (long)sample.battery_mv, (long)sample.adc_mv, (int)sample.raw,
                     (int)sample.raw_span, absent);
        } else {
            ESP_LOGI(TAG, "pack present vin=%ld mV — clip ≤12.0 V, sit <11.5 V, sleep ≤11.0 V",
                     (long)sample.battery_mv);
        }
    }
    start_low_monitor();
    return ESP_OK;
#endif
}

bool nino_battery_adc_ready(void)
{
    return s_ready;
}

bool nino_battery_low_alert_active(void)
{
    return s_low_alert;
}

nino_battery_event_t nino_battery_take_event(void)
{
    nino_battery_event_t event = s_event;
    s_event = NINO_BATT_EVENT_NONE;
    return event;
}

static void enter_low_battery(int32_t battery_mv)
{
    s_low_alert = true;
    ESP_LOGW(TAG, "LOW BATTERY %ld mV", (long)battery_mv);
}

static void exit_low_battery(int32_t battery_mv, const char *why)
{
    s_low_alert = false;
    ESP_LOGI(TAG, "battery recovered %ld mV (%s)", (long)battery_mv,
             why != NULL ? why : "cleared");
}

static void log_skip_if_changed(const char *reason, const nino_battery_sample_t *s)
{
    static char s_last_reason[32];
    if (reason == NULL) {
        if (s_last_reason[0] != '\0') {
            ESP_LOGI(TAG, "pack present vin=%ld mV — low-battery monitor armed",
                     s != NULL ? (long)s->battery_mv : 0);
            s_last_reason[0] = '\0';
        }
        return;
    }
    if (strncmp(s_last_reason, reason, sizeof(s_last_reason)) == 0) {
        return;
    }
    snprintf(s_last_reason, sizeof(s_last_reason), "%s", reason);
    ESP_LOGI(TAG,
             "low-battery check skipped (vin=%ld mV pin=%ld mV raw=%d span=%d reason=%s)",
             s != NULL ? (long)s->battery_mv : 0,
             s != NULL ? (long)s->adc_mv : 0,
             s != NULL ? (int)s->raw : 0,
             s != NULL ? (int)s->raw_span : 0, reason);
}

static void low_battery_task(void *arg)
{
    (void)arg;
    while (true) {
        if (motion_busy()) {
            vTaskDelay(pdMS_TO_TICKS(LOW_POLL_MS));
            continue;
        }

        nino_battery_sample_t sample = {0};
        const bool ok = nino_battery_adc_read(&sample) == ESP_OK;
        const char *absent = pack_absent_reason(ok, &sample);
        const bool pack_present = absent == NULL;
        log_skip_if_changed(absent, &sample);

        if (!pack_present) {
            if (sample.battery_mv >= LOW_CLEAR_MV) {
                s_did_stand_sit = false;
                s_did_sit_sleep = false;
                s_warn_last_us = 0;
            }
            vTaskDelay(pdMS_TO_TICKS(LOW_POLL_MS));
            continue;
        }

        const int32_t mv = sample.battery_mv;
        if (mv > BATT_WARN_ENTER_MV) {
            s_did_stand_sit = false;
            s_did_sit_sleep = false;
            s_warn_last_us = 0;
            if (s_low_alert) {
                exit_low_battery(mv, "charged");
            }
        } else if (mv <= BATT_SIT_SLEEP_MV) {
            if (!s_did_sit_sleep) {
                s_did_sit_sleep = true;
                s_did_stand_sit = true;
                post_event(NINO_BATT_EVENT_SIT_SLEEP);
                ESP_LOGW(TAG, "pack %ld mV — battery clip then sit sleep", (long)mv);
            }
        } else if (mv < BATT_STAND_SIT_MV) {
            if (!s_did_stand_sit) {
                s_did_stand_sit = true;
                post_event(NINO_BATT_EVENT_STAND_SIT);
                ESP_LOGW(TAG, "pack %ld mV — battery clip then stand to sit", (long)mv);
            }
        } else {
            int64_t now = esp_timer_get_time();
            if (s_warn_last_us == 0 || now - s_warn_last_us >= BATT_WARN_PERIOD_US) {
                s_warn_last_us = now;
                post_event(NINO_BATT_EVENT_WARN);
                ESP_LOGW(TAG, "pack %ld mV — battery clip, no pose", (long)mv);
            }
            if (!s_low_alert) {
                enter_low_battery(mv);
            }
        }

        vTaskDelay(pdMS_TO_TICKS(LOW_POLL_MS));
    }
}

static void start_low_monitor(void)
{
    if (s_low_task != NULL) {
        return;
    }
    if (xTaskCreatePinnedToCore(low_battery_task, "batt_low", LOW_TASK_STACK, NULL,
                                LOW_TASK_PRIO, &s_low_task, 0) != pdPASS) {
        s_low_task = NULL;
        ESP_LOGW(TAG, "low-battery monitor not started");
    }
}

static void log_sample(const nino_battery_sample_t *s)
{
    const char *absent = pack_absent_reason(true, s);
    ESP_LOGI(TAG, "GPIO%d raw=%d span=%d pin=%ld mV vin=%ld mV %u%% %s%s%s",
             BATT_ADC_GPIO, (int)s->raw, (int)s->raw_span, (long)s->adc_mv,
             (long)s->battery_mv, (unsigned)s->percent, pack_name(s->battery_mv),
             absent != NULL ? " skip=" : "", absent != NULL ? absent : "");
}

static void print_sample(const nino_battery_sample_t *s)
{
    printf("GPIO%d (16.8 V 4S, 22k / 6.6k) raw=%d span=%d  pin=", BATT_ADC_GPIO,
           (int)s->raw, (int)s->raw_span);
    print_mv(s->adc_mv);
    printf("  pack=");
    print_mv(s->battery_mv);
    printf("  %u%% (%s)\n", (unsigned)s->percent, pack_name(s->battery_mv));
    const char *absent = pack_absent_reason(true, s);
    if (absent != NULL) {
        printf("No pack (reason=%s) — low-battery check skipped.\n", absent);
    } else if (s->battery_mv <= BATT_SIT_SLEEP_MV) {
        printf("Pack is at or below 11.0 V — sit sleep after the battery clip.\n");
    } else if (s->battery_mv < BATT_STAND_SIT_MV) {
        printf("Pack is below 11.5 V — stand to sit after the battery clip.\n");
    } else if (s->battery_mv <= BATT_WARN_ENTER_MV) {
        printf("Pack is at or below 12.0 V — battery clip every 1 min, no pose.\n");
    }
}

void nino_battery_print(void)
{
    if (!s_ready && nino_battery_adc_init() != ESP_OK) {
        printf("GPIO%d ADC init failed.\n", BATT_ADC_GPIO);
        return;
    }
    nino_battery_sample_t sample;
    if (nino_battery_adc_read(&sample) != ESP_OK) {
        printf("Battery ADC read failed\n");
        return;
    }
    print_sample(&sample);
}

static void log_task(void *arg)
{
    (void)arg;
    while (s_log_run) {
        nino_battery_sample_t sample;
        if (nino_battery_adc_read(&sample) == ESP_OK) {
            log_sample(&sample);
            warn_if_open(sample.adc_mv);
        } else {
            ESP_LOGW(TAG, "read failed");
        }
        vTaskDelay(pdMS_TO_TICKS(s_log_period_ms));
    }
    s_log_task = NULL;
    vTaskDelete(NULL);
}

static void start_log(uint32_t period_ms)
{
    if (!s_ready && nino_battery_adc_init() != ESP_OK) {
        printf("Battery ADC not ready\n");
        return;
    }
    if (period_ms < LOG_PERIOD_MIN_MS) {
        period_ms = LOG_PERIOD_MIN_MS;
    }
    if (period_ms > LOG_PERIOD_MAX_MS) {
        period_ms = LOG_PERIOD_MAX_MS;
    }
    s_log_period_ms = period_ms;
    if (s_log_task != NULL) {
        printf("ADC log already running every %u ms. Type 'adc stop' to halt.\n",
               (unsigned)s_log_period_ms);
        return;
    }
    s_log_run = true;
    if (xTaskCreatePinnedToCore(log_task, "adc_log", LOG_TASK_STACK, NULL,
                                LOG_TASK_PRIO, &s_log_task, 0) != pdPASS) {
        s_log_run = false;
        s_log_task = NULL;
        printf("Failed to start ADC log task\n");
        return;
    }
    printf("ADC log every %u ms. Type 'adc stop' to halt.\n", (unsigned)s_log_period_ms);
}

static void stop_log(void)
{
    if (s_log_task == NULL) {
        printf("ADC log is not running\n");
        return;
    }
    s_log_run = false;
    printf("ADC log stopping...\n");
}

int nino_battery_handle_line(const char *line)
{
    if (line == NULL) {
        return 0;
    }
#if !CONFIG_NINO_BATTERY_ADC
    if (strcmp(line, "batt") == 0 || strcmp(line, "adc") == 0 || strncmp(line, "adc ", 4) == 0) {
        printf("Battery ADC is off in this build.\n");
        return 1;
    }
    return 0;
#else
    if (strcmp(line, "batt") == 0 || strcmp(line, "adc") == 0) {
        nino_battery_print();
        return 1;
    }
    if (strncmp(line, "adc ", 4) != 0) {
        return 0;
    }
    const char *rest = line + 4;
    while (*rest == ' ' || *rest == '\t') {
        rest++;
    }
    if (strcmp(rest, "stop") == 0) {
        stop_log();
        return 1;
    }
    if (strcmp(rest, "log") == 0 || strcmp(rest, "on") == 0) {
        start_log(LOG_PERIOD_DEFAULT_MS);
        return 1;
    }
    if (strncmp(rest, "log ", 4) == 0) {
        int ms = atoi(rest + 4);
        if (ms <= 0) {
            printf("Usage: adc log [ms]\n");
            return 1;
        }
        start_log((uint32_t)ms);
        return 1;
    }
    printf("Usage: adc | adc log [ms] | adc stop | batt\n");
    return 1;
#endif
}
