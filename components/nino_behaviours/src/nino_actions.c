/*
 * Pose files in txt/ played from the serial monitor.
 * "bow" plays txt/v3 bow.txt. Each delay is a min-jerk ease, one sync-write
 * of every servo at 100 Hz, then that frame's pause. Moving speed stays 0
 * so the stream sets the pace, the same way vel/nino_hw.py plays a file.
 */
#include <ctype.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/usb_serial_jtag.h"
#include "esp_log.h"
#include "sdkconfig.h"

#ifndef CONFIG_NINO_LOCAL_PORT
#define CONFIG_NINO_LOCAL_PORT 8000
#endif

#include "nino_actions.h"
#include "nino_battery.h"
#include "nino_net.h"
#include "nino_speaker.h"
#include "sirena_dxl.h"
#include "sirena_sensors.h"

extern const uint8_t nino_bow_start[] asm("_binary_v3_bow_txt_start");
extern const uint8_t nino_bow_end[] asm("_binary_v3_bow_txt_end");
extern const uint8_t nino_clap_start[] asm("_binary_v3_clap_txt_start");
extern const uint8_t nino_clap_end[] asm("_binary_v3_clap_txt_end");
extern const uint8_t nino_clap_sim_start[] asm("_binary_clap_txt_start");
extern const uint8_t nino_clap_sim_end[] asm("_binary_clap_txt_end");
extern const uint8_t nino_getup_start[] asm("_binary_v3_forward_getup_txt_start");
extern const uint8_t nino_getup_end[] asm("_binary_v3_forward_getup_txt_end");
extern const uint8_t nino_genact_start[] asm("_binary_v3_genact_3_txt_start");
extern const uint8_t nino_genact_end[] asm("_binary_v3_genact_3_txt_end");
extern const uint8_t nino_fall_start[] asm("_binary_v3_intentional_fall_txt_start");
extern const uint8_t nino_fall_end[] asm("_binary_v3_intentional_fall_txt_end");
extern const uint8_t nino_neutral_start[] asm("_binary_v3_neutral_txt_start");
extern const uint8_t nino_neutral_end[] asm("_binary_v3_neutral_txt_end");
extern const uint8_t nino_sleep_start[] asm("_binary_v3_sit_sleep_txt_start");
extern const uint8_t nino_sleep_end[] asm("_binary_v3_sit_sleep_txt_end");
extern const uint8_t nino_sit_start[] asm("_binary_v3_stand_to_sit_txt_start");
extern const uint8_t nino_sit_end[] asm("_binary_v3_stand_to_sit_txt_end");
extern const uint8_t nino_front_start[] asm("_binary_front_txt_start");
extern const uint8_t nino_front_end[] asm("_binary_front_txt_end");
extern const uint8_t nino_wave_start[] asm("_binary_both_arms_wave_txt_start");
extern const uint8_t nino_wave_end[] asm("_binary_both_arms_wave_txt_end");
extern const uint8_t nino_flex_start[] asm("_binary_flex_txt_start");
extern const uint8_t nino_flex_end[] asm("_binary_flex_txt_end");
extern const uint8_t nino_kiss_start[] asm("_binary_flying_kiss_txt_start");
extern const uint8_t nino_kiss_end[] asm("_binary_flying_kiss_txt_end");
extern const uint8_t nino_squat_start[] asm("_binary_squat_txt_start");
extern const uint8_t nino_squat_end[] asm("_binary_squat_txt_end");
extern const uint8_t nino_conduct_start[] asm("_binary_conduct_txt_start");
extern const uint8_t nino_conduct_end[] asm("_binary_conduct_txt_end");
extern const uint8_t nino_hips_start[] asm("_binary_hands_on_hips_txt_start");
extern const uint8_t nino_hips_end[] asm("_binary_hands_on_hips_txt_end");
extern const uint8_t nino_look_start[] asm("_binary_look_around_txt_start");
extern const uint8_t nino_look_end[] asm("_binary_look_around_txt_end");
extern const uint8_t nino_ripple_start[] asm("_binary_arm_ripple_txt_start");
extern const uint8_t nino_ripple_end[] asm("_binary_arm_ripple_txt_end");
extern const uint8_t nino_snake_start[] asm("_binary_arm_snake_txt_start");
extern const uint8_t nino_snake_end[] asm("_binary_arm_snake_txt_end");
extern const uint8_t nino_think_start[] asm("_binary_think_txt_start");
extern const uint8_t nino_think_end[] asm("_binary_think_txt_end");
extern const uint8_t nino_pose_sit_start[] asm("_binary_stand_to_sit_txt_start");
extern const uint8_t nino_pose_sit_end[] asm("_binary_stand_to_sit_txt_end");
extern const uint8_t nino_pose_getup_start[] asm("_binary_forward_getup_txt_start");
extern const uint8_t nino_pose_getup_end[] asm("_binary_forward_getup_txt_end");

static const char *TAG = "nino";

/* arm snake is 51 frames. 64 leaves room for the next gesture file. */
#define NINO_FRAME_MAX   64
#define NINO_JOINTS      20
#define NINO_MOVE_WAIT   3000
#define NINO_CLAP_SPEED  180
#define NINO_GOAL_MS     10
#define NINO_START_EASE_MS 2000
#define NINO_MIN_MOVE_MS 50
#define NINO_WALK_MAX    64
/* 60 lines cover the 0.6 s cycle. Line 1 is the ease target, not a timed row. */
#define NINO_LINE_MS     10
/* MX-28 Moving Speed. 0 is uncapped. This file was tuned at 200 (~23 rpm):
   the knee goals are faster than the servo, and the cap is the step that walks. */
#define NINO_WALK_SPEED  200
/* txt/front.txt holds the chest behind the soles. 40 sat the robot back
   and 55 fell forward. 48 is between them. The ankles match the hips so
   the soles stay level. */
#define NINO_WALK_HIP_FORWARD    48
#define NINO_WALK_ANKLE_FORWARD  48

typedef struct {
    const char *name;
    const uint8_t *start;
    const uint8_t *end;
    uint16_t speed;
} nino_action_t;

typedef struct {
    uint16_t delay_ms;
    uint16_t pause_ms;
    sirena_dxl_goal_t goals[NINO_JOINTS];
    uint8_t count;
} nino_frame_t;

static const nino_action_t s_actions[] = {
    {"arm ripple", nino_ripple_start, nino_ripple_end, 0},
    {"arm snake", nino_snake_start, nino_snake_end, 0},
    {"both arms wave", nino_wave_start, nino_wave_end, 0},
    {"bow", nino_bow_start, nino_bow_end, 0},
    {"clap", nino_clap_start, nino_clap_end, NINO_CLAP_SPEED},
    {"clap_sim", nino_clap_sim_start, nino_clap_sim_end, NINO_CLAP_SPEED},
    {"conduct", nino_conduct_start, nino_conduct_end, 0},
    {"flex", nino_flex_start, nino_flex_end, 0},
    {"flying kiss", nino_kiss_start, nino_kiss_end, 0},
    {"forward getup", nino_getup_start, nino_getup_end, 0},
    {"genact 3", nino_genact_start, nino_genact_end, 0},
    {"hands on hips", nino_hips_start, nino_hips_end, 0},
    {"intentional fall", nino_fall_start, nino_fall_end, 0},
    {"look around", nino_look_start, nino_look_end, 0},
    {"neutral", nino_neutral_start, nino_neutral_end, 0},
    {"sit sleep", nino_sleep_start, nino_sleep_end, 0},
    {"squat", nino_squat_start, nino_squat_end, 0},
    {"stand to sit", nino_sit_start, nino_sit_end, 0},
    {"think", nino_think_start, nino_think_end, 0},
    {"battery stand sit", nino_pose_sit_start, nino_pose_sit_end, 0},
    {"imu forward getup", nino_pose_getup_start, nino_pose_getup_end, 0},
};

static nino_frame_t s_frames[NINO_FRAME_MAX];
static size_t s_frame_count;
static uint16_t s_walk[NINO_WALK_MAX][NINO_JOINTS];
static size_t s_walk_count;
static char s_walk_text[512];
static bool s_accept_stop;
static volatile bool s_stop;
static volatile bool s_action_busy;
static volatile bool s_walk_active;
static volatile bool s_walk_from_app;
static volatile TickType_t s_walk_lease;
static portMUX_TYPE s_req_lock = portMUX_INITIALIZER_UNLOCKED;
static char s_req_name[32];
static volatile bool s_req_pending;

#define NINO_APP_WALK_LEASE_MS 1000
static char s_typed[16];
static size_t s_typed_len;

static int read_key(void);
static bool poll_stop(void);
static void play_walk_front(void);

static bool parse_speaker_volume(const char *line, int *volume)
{
    const char *key = "speaker volume";
    size_t i = 0;
    for (; key[i] != '\0'; i++) {
        if (tolower((unsigned char)line[i]) != key[i]) {
            return false;
        }
    }
    const char *rest = line + i;
    while (*rest == ' ' || *rest == '\t') {
        rest++;
    }
    char *end = NULL;
    long value = strtol(rest, &end, 10);
    while (end != NULL && (*end == ' ' || *end == '\t')) {
        end++;
    }
    if (rest == end || end == NULL || *end != '\0' || value < 0 || value > 100) {
        *volume = -1;
        return true;
    }
    *volume = (int)value;
    return true;
}

static bool same_text(const char *typed, const char *name)
{
    while (*typed != '\0' && *name != '\0') {
        if (tolower((unsigned char)*typed) != tolower((unsigned char)*name)) {
            return false;
        }
        typed++;
        name++;
    }
    return *typed == '\0' && *name == '\0';
}

static void list_actions(void)
{
    ESP_LOGI(TAG, "actions: arm ripple, arm snake, both arms wave, bow, clap, clap_sim, conduct, flex, flying kiss, forward getup, genact 3, hands on hips, intentional fall, look around, neutral, sit sleep, squat, stand to sit, think, walk front");
    ESP_LOGI(TAG, "stop ends walk front and returns to neutral");
    ESP_LOGI(TAG, "speaker volume <0-100> sets the speaker level");
    ESP_LOGI(TAG, "voice connect <IPv4> [port] saves the local server; voice mode local uses it");
    ESP_LOGI(TAG, "wifi connect \"ssid\" [\"password\"] | wifi mode <ap|sta|both> | wifi disconnect | wifi status | wifi setup");
    ESP_LOGI(TAG, "device id prints the Wi-Fi MAC; Ok Nino or voice start opens a conversation");
    ESP_LOGI(TAG, "batt | adc | adc log [ms] | adc stop  GPIO 20 pack voltage");
    ESP_LOGI(TAG, "temp servo   present temperature of IDs 1-20");
}

static int parse_action(const uint8_t *start, const uint8_t *end)
{
    const char *cursor = (const char *)start;
    const char *file_end = (const char *)end;
    int frame = -1;
    s_frame_count = 0;

    while (cursor < file_end) {
        const char *line_end = cursor;
        while (line_end < file_end && *line_end != '\n') {
            line_end++;
        }

        char line[48];
        size_t length = (size_t)(line_end - cursor);
        if (length >= sizeof(line)) {
            length = sizeof(line) - 1;
        }
        memcpy(line, cursor, length);
        line[length] = '\0';
        cursor = (line_end < file_end) ? line_end + 1 : file_end;

        char *text = line;
        while (*text == ' ' || *text == '\t' || *text == '\r') {
            text++;
        }
        if (*text == '\0' || *text == '#') {
            continue;
        }

        if (strncmp(text, "frame ", 6) == 0) {
            if (s_frame_count >= NINO_FRAME_MAX) {
                ESP_LOGW(TAG, "action has more than %d frames", NINO_FRAME_MAX);
                return -1;
            }
            frame = (int)s_frame_count;
            memset(&s_frames[s_frame_count], 0, sizeof(s_frames[0]));
            s_frame_count++;
            continue;
        }

        if (frame < 0) {
            frame = 0;
            s_frame_count = 1;
            memset(&s_frames[0], 0, sizeof(s_frames[0]));
        }

        int first = 0;
        int second = 0;
        if (sscanf(text, "delay_ms,%d", &first) == 1 && first >= 0) {
            s_frames[frame].delay_ms = (uint16_t)first;
            continue;
        }
        if (sscanf(text, "pause_ms,%d", &first) == 1 && first >= 0) {
            s_frames[frame].pause_ms = (uint16_t)first;
            continue;
        }
        if (sscanf(text, "%d,%d", &first, &second) == 2 &&
            first >= 1 && first <= 20 && second >= 0 && second <= 4095 &&
            s_frames[frame].count < NINO_JOINTS) {
            uint8_t slot = s_frames[frame].count;
            s_frames[frame].goals[slot].id = (uint8_t)first;
            s_frames[frame].goals[slot].position = (uint16_t)second;
            s_frames[frame].count++;
        }
    }

    return (int)s_frame_count;
}

static bool app_walk_quiet(void)
{
    if (!s_walk_from_app || s_stop) {
        return s_stop && s_walk_from_app;
    }
    if ((int32_t)(xTaskGetTickCount() - s_walk_lease) >= 0) {
        ESP_LOGI(TAG, "walk front stopped: the app went quiet");
        s_stop = true;
        return true;
    }
    return false;
}

static bool poll_stop(void)
{
    if (app_walk_quiet()) {
        return true;
    }
    if (!s_accept_stop || s_stop) {
        return s_stop;
    }

    int ch;
    while ((ch = read_key()) >= 0) {
        if (ch == '\r' || ch == '\n') {
            putchar('\n');
            fflush(stdout);
            s_typed[s_typed_len] = '\0';
            s_typed_len = 0;
            char *start = s_typed;
            while (*start == ' ' || *start == '\t') {
                start++;
            }
            if (same_text(start, "stop")) {
                s_stop = true;
                return true;
            }
            continue;
        }
        if (ch == '\b' || ch == 127) {
            if (s_typed_len > 0) {
                s_typed_len--;
                printf("\b \b");
                fflush(stdout);
            }
            continue;
        }
        if (ch < 32 || ch > 126 || s_typed_len >= sizeof(s_typed) - 1) {
            continue;
        }
        s_typed[s_typed_len++] = (char)ch;
        putchar(ch);
        fflush(stdout);
    }
    return false;
}

static void wait_until(TickType_t deadline)
{
    if (!s_accept_stop) {
        TickType_t now = xTaskGetTickCount();
        if ((int32_t)(deadline - now) > 0) {
            vTaskDelay(deadline - now);
        }
        return;
    }

    while ((int32_t)(deadline - xTaskGetTickCount()) > 0) {
        if (poll_stop()) {
            return;
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

static void ids_of(sirena_dxl_goal_t *goals)
{
    for (int i = 0; i < NINO_JOINTS; i++) {
        goals[i].id = (uint8_t)(i + 1);
    }
}

static uint16_t joint_limit(uint8_t id)
{
    return id <= 12 ? 4095 : 1023;
}

/* Same curve as vel/nino_hw.py min_jerk: zero slope at both ends. */
static float min_jerk(float s)
{
    if (s < 0.0f) {
        s = 0.0f;
    } else if (s > 1.0f) {
        s = 1.0f;
    }
    return s * s * s * (10.0f - 15.0f * s + 6.0f * s * s);
}

static float joint_span_rad(int index, int delta)
{
    if (delta < 0) {
        delta = -delta;
    }
    if (index < 12) {
        return (float)delta * (2.0f * 3.14159265f) / 4096.0f;
    }
    return (float)delta * (300.0f * 3.14159265f / 180.0f) / 1023.0f;
}

/* At least 2 s, longer when a joint is far from the goal (0.5 rad/s). */
static uint32_t startup_ease_ms(const uint16_t *from, const uint16_t *to)
{
    float farthest = 0.0f;
    for (int i = 0; i < NINO_JOINTS; i++) {
        float radians = joint_span_rad(i, (int)to[i] - (int)from[i]);
        if (radians > farthest) {
            farthest = radians;
        }
    }
    float seconds = farthest / 0.5f;
    if (seconds < (float)NINO_START_EASE_MS / 1000.0f) {
        seconds = (float)NINO_START_EASE_MS / 1000.0f;
    }
    return (uint32_t)(seconds * 1000.0f);
}

static esp_err_t sync_blend(const uint16_t *from, const uint16_t *to, float shaped)
{
    sirena_dxl_goal_t goals[NINO_JOINTS];
    for (int i = 0; i < NINO_JOINTS; i++) {
        float value = (float)from[i] + shaped * ((float)to[i] - (float)from[i]);
        int tick = (int)(value + 0.5f);
        int limit = joint_limit((uint8_t)(i + 1));
        if (tick < 0) {
            tick = 0;
        } else if (tick > limit) {
            tick = limit;
        }
        goals[i].id = (uint8_t)(i + 1);
        goals[i].position = (uint16_t)tick;
    }
    return sirena_dxl_sync_move(goals, NINO_JOINTS, NINO_MOVE_WAIT);
}

/* One broadcast pose every 10 ms. A late step is skipped, not sent in a burst. */
static esp_err_t ease_between(const uint16_t *from, const uint16_t *to, uint32_t duration_ms)
{
    if (duration_ms < NINO_MIN_MOVE_MS) {
        duration_ms = NINO_MIN_MOVE_MS;
    }
    int steps = (int)(duration_ms / NINO_GOAL_MS);
    if (steps < 1) {
        steps = 1;
    }

    TickType_t started = xTaskGetTickCount();
    int step = 0;
    while (step < steps) {
        if (app_walk_quiet() || (s_accept_stop && s_stop)) {
            return ESP_ERR_INVALID_STATE;
        }
        step++;
        int elapsed = (int)((xTaskGetTickCount() - started) / pdMS_TO_TICKS(NINO_GOAL_MS));
        if (elapsed > step) {
            step = elapsed;
        }
        if (step > steps) {
            step = steps;
        }
        esp_err_t err = sync_blend(from, to, min_jerk((float)step / (float)steps));
        if (err != ESP_OK) {
            return err;
        }
        if (step >= steps) {
            break;
        }
        wait_until(started + pdMS_TO_TICKS((uint32_t)step * NINO_GOAL_MS));
        if (app_walk_quiet() || (s_accept_stop && s_stop)) {
            return ESP_ERR_INVALID_STATE;
        }
    }
    return ESP_OK;
}

static void restore_neutral_speed(void)
{
    sirena_dxl_goal_t goals[NINO_JOINTS];
    ids_of(goals);
    sirena_dxl_set_speed(goals, NINO_JOINTS, SIRENA_DXL_NEUTRAL_SPEED, NINO_MOVE_WAIT);
}

static void print_servo_temperatures(void)
{
    sirena_dxl_goal_t goals[NINO_JOINTS];
    ids_of(goals);
    esp_err_t err = sirena_dxl_read_temperatures(goals, NINO_JOINTS, NINO_MOVE_WAIT);
    if (err != ESP_OK) {
        printf("Servo temperatures were not read: %s\n", esp_err_to_name(err));
        return;
    }
    for (int i = 0; i < NINO_JOINTS; i++) {
        if (goals[i].position == 0xFFFF) {
            printf("id %u temperature was not read\n", goals[i].id);
        } else {
            printf("id %u %u C\n", goals[i].id, goals[i].position);
        }
    }
}

static void play_action(const nino_action_t *action)
{
    s_action_busy = true;
    s_accept_stop = false;
    int frames = parse_action(action->start, action->end);
    if (frames <= 0) {
        ESP_LOGW(TAG, "%s has no frames", action->name);
        s_action_busy = false;
        return;
    }

    sirena_dxl_goal_t read_pose[NINO_JOINTS];
    ids_of(read_pose);
    esp_err_t err = sirena_dxl_read_positions(read_pose, NINO_JOINTS, NINO_MOVE_WAIT);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "%s could not read the pose: %s", action->name, esp_err_to_name(err));
        s_action_busy = false;
        return;
    }
    err = sirena_dxl_set_speed(read_pose, NINO_JOINTS, 0, NINO_MOVE_WAIT);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "%s could not set speed: %s", action->name, esp_err_to_name(err));
        s_action_busy = false;
        return;
    }

    uint16_t pose[NINO_JOINTS];
    for (int i = 0; i < NINO_JOINTS; i++) {
        pose[i] = read_pose[i].position;
    }

    ESP_LOGI(TAG, "playing %s, %d frames", action->name, frames);
    for (int i = 0; i < frames; i++) {
        nino_frame_t *frame = &s_frames[i];
        if (frame->count == 0) {
            ESP_LOGW(TAG, "%s frame %d has no positions", action->name, i + 1);
            restore_neutral_speed();
            s_action_busy = false;
            return;
        }
        uint16_t target[NINO_JOINTS];
        memcpy(target, pose, sizeof(target));
        for (int g = 0; g < frame->count; g++) {
            target[frame->goals[g].id - 1] = frame->goals[g].position;
        }

        uint32_t move_ms = frame->delay_ms;
        if (i == 0) {
            uint32_t startup_ms = startup_ease_ms(pose, target);
            if (move_ms < startup_ms) {
                move_ms = startup_ms;
            }
        }
        ESP_LOGI(TAG, "%s frame %d/%d  ease %lu ms, hold %u ms", action->name, i + 1, frames,
                 (unsigned long)move_ms, frame->pause_ms);
        err = ease_between(pose, target, move_ms);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "%s frame %d failed: %s", action->name, i + 1, esp_err_to_name(err));
            restore_neutral_speed();
            s_action_busy = false;
            return;
        }
        memcpy(pose, target, sizeof(pose));
        if (frame->pause_ms > 0) {
            vTaskDelay(pdMS_TO_TICKS(frame->pause_ms));
        }
    }
    restore_neutral_speed();
    ESP_LOGI(TAG, "%s done", action->name);
    s_action_busy = false;
}

bool nino_action_busy(void)
{
    return s_action_busy || s_walk_active;
}

static bool app_listed(const char *name)
{
    return name != NULL && strcmp(name, "battery stand sit") != 0 &&
           strcmp(name, "imu forward getup") != 0;
}

size_t nino_action_app_count(void)
{
    size_t count = 1;
    for (size_t i = 0; i < sizeof(s_actions) / sizeof(s_actions[0]); i++) {
        if (app_listed(s_actions[i].name)) {
            count++;
        }
    }
    return count;
}

const char *nino_action_app_name(size_t index)
{
    size_t seen = 0;
    for (size_t i = 0; i < sizeof(s_actions) / sizeof(s_actions[0]); i++) {
        if (!app_listed(s_actions[i].name)) {
            continue;
        }
        if (seen == index) {
            return s_actions[i].name;
        }
        seen++;
    }
    if (index == seen) {
        return "walk front";
    }
    return NULL;
}

static void renew_app_walk(void)
{
    s_walk_lease = xTaskGetTickCount() + pdMS_TO_TICKS(NINO_APP_WALK_LEASE_MS);
}

esp_err_t nino_action_app_play(const char *name)
{
    if (name == NULL || name[0] == '\0') {
        return ESP_ERR_INVALID_ARG;
    }
    const char *match = NULL;
    for (size_t i = 0; i < nino_action_app_count(); i++) {
        const char *listed = nino_action_app_name(i);
        if (listed != NULL && same_text(name, listed)) {
            match = listed;
            break;
        }
    }
    if (match == NULL) {
        return ESP_ERR_NOT_FOUND;
    }

    taskENTER_CRITICAL(&s_req_lock);
    if (same_text(match, "walk front") && s_walk_from_app) {
        renew_app_walk();
        taskEXIT_CRITICAL(&s_req_lock);
        return ESP_OK;
    }
    if (s_req_pending || s_action_busy || s_walk_active || s_walk_from_app) {
        taskEXIT_CRITICAL(&s_req_lock);
        return ESP_ERR_INVALID_STATE;
    }
    snprintf(s_req_name, sizeof s_req_name, "%s", match);
    s_req_pending = true;
    taskEXIT_CRITICAL(&s_req_lock);
    return ESP_OK;
}

esp_err_t nino_action_app_stop(void)
{
    taskENTER_CRITICAL(&s_req_lock);
    s_req_pending = false;
    if (s_walk_active || s_accept_stop) {
        s_stop = true;
    }
    taskEXIT_CRITICAL(&s_req_lock);
    return ESP_OK;
}

static bool take_app_action(char *name, size_t cap)
{
    bool got = false;
    taskENTER_CRITICAL(&s_req_lock);
    if (s_req_pending && cap > 0) {
        snprintf(name, cap, "%s", s_req_name);
        s_req_pending = false;
        got = true;
    }
    taskEXIT_CRITICAL(&s_req_lock);
    return got;
}

static void run_app_action(const char *name)
{
    if (same_text(name, "walk front")) {
        s_walk_from_app = true;
        renew_app_walk();
        play_walk_front();
        s_walk_from_app = false;
        return;
    }
    for (size_t i = 0; i < sizeof(s_actions) / sizeof(s_actions[0]); i++) {
        if (same_text(name, s_actions[i].name)) {
            play_action(&s_actions[i]);
            return;
        }
    }
    ESP_LOGW(TAG, "app action '%s' was not played", name);
}

esp_err_t nino_action_play_name(const char *name)
{
    if (name == NULL || name[0] == '\0') {
        return ESP_ERR_INVALID_ARG;
    }
    if (nino_action_busy()) {
        return ESP_ERR_INVALID_STATE;
    }
    for (size_t i = 0; i < sizeof(s_actions) / sizeof(s_actions[0]); i++) {
        if (same_text(name, s_actions[i].name)) {
            play_action(&s_actions[i]);
            return ESP_OK;
        }
    }
    return ESP_ERR_NOT_FOUND;
}

static const uint8_t s_walk_wrap[] = {
    0, 0, 2, 254, 0, 0, 0, 0, 51, 0, 0, 46, 0, 0, 0, 0, 6,
};
static const uint8_t s_walk_header[] = {255, 255, 254, 64, 131, 30, 2};

static bool parse_walk_line(const char *text, uint16_t *positions)
{
    uint8_t values[85];
    int count = 0;
    const char *cursor = text;

    while (count < 85) {
        char *end = NULL;
        long value = strtol(cursor, &end, 10);
        if (end == cursor || value < 0 || value > 255) {
            return false;
        }
        values[count++] = (uint8_t)value;
        if (*end == ',') {
            cursor = end + 1;
            continue;
        }
        if (*end == '\0' && count == 85) {
            break;
        }
        return false;
    }
    if (count != 85 || memcmp(values, s_walk_wrap, sizeof(s_walk_wrap)) != 0) {
        return false;
    }

    const uint8_t *packet = values + sizeof(s_walk_wrap);
    if (memcmp(packet, s_walk_header, sizeof(s_walk_header)) != 0) {
        return false;
    }
    uint32_t sum = 0;
    for (int i = 2; i < 67; i++) {
        sum += packet[i];
    }
    if (packet[67] != (uint8_t)(255 - (sum & 255))) {
        return false;
    }
    for (int i = 0; i < NINO_JOINTS; i++) {
        const uint8_t *slot = packet + sizeof(s_walk_header) + 3 * i;
        uint16_t position = (uint16_t)slot[1] | ((uint16_t)slot[2] << 8);
        if (slot[0] != (uint8_t)(i + 1) || position > joint_limit((uint8_t)(i + 1))) {
            return false;
        }
        positions[i] = position;
    }
    if (positions[3] < NINO_WALK_ANKLE_FORWARD || positions[7] < NINO_WALK_HIP_FORWARD ||
        (uint32_t)positions[2] + NINO_WALK_ANKLE_FORWARD > joint_limit(3) ||
        (uint32_t)positions[6] + NINO_WALK_HIP_FORWARD > joint_limit(7)) {
        return false;
    }
    positions[2] = (uint16_t)(positions[2] + NINO_WALK_ANKLE_FORWARD);
    positions[3] = (uint16_t)(positions[3] - NINO_WALK_ANKLE_FORWARD);
    positions[6] = (uint16_t)(positions[6] + NINO_WALK_HIP_FORWARD);
    positions[7] = (uint16_t)(positions[7] - NINO_WALK_HIP_FORWARD);
    return true;
}

static int parse_walk(const uint8_t *start, const uint8_t *end)
{
    const char *cursor = (const char *)start;
    const char *file_end = (const char *)end;
    int line_no = 0;
    s_walk_count = 0;

    while (cursor < file_end) {
        const char *line_end = cursor;
        while (line_end < file_end && *line_end != '\n') {
            line_end++;
        }
        line_no++;
        size_t length = (size_t)(line_end - cursor);
        const char *next = (line_end < file_end) ? line_end + 1 : file_end;
        if (length > 0 && cursor[length - 1] == '\r') {
            length--;
        }
        if (length == 0) {
            cursor = next;
            continue;
        }
        if (length >= sizeof(s_walk_text)) {
            ESP_LOGW(TAG, "walk front line %d is too long", line_no);
            return -1;
        }
        memcpy(s_walk_text, cursor, length);
        s_walk_text[length] = '\0';
        cursor = next;
        if (s_walk_count >= NINO_WALK_MAX) {
            ESP_LOGW(TAG, "walk front has more than %d lines", NINO_WALK_MAX);
            return -1;
        }
        if (!parse_walk_line(s_walk_text, s_walk[s_walk_count])) {
            ESP_LOGW(TAG, "walk front line %d failed the packet check", line_no);
            return -1;
        }
        s_walk_count++;
    }
    return (int)s_walk_count;
}

static bool copy_neutral(uint16_t *ticks)
{
    int frames = parse_action(nino_neutral_start, nino_neutral_end);
    if (frames <= 0 || s_frames[0].count == 0) {
        return false;
    }
    for (int i = 0; i < NINO_JOINTS; i++) {
        ticks[i] = i < 12 ? 2047 : 511;
    }
    for (int g = 0; g < s_frames[0].count; g++) {
        ticks[s_frames[0].goals[g].id - 1] = s_frames[0].goals[g].position;
    }
    return true;
}

static esp_err_t send_walk_line(const uint16_t *ticks)
{
    sirena_dxl_goal_t goals[NINO_JOINTS];
    for (int i = 0; i < NINO_JOINTS; i++) {
        goals[i].id = (uint8_t)(i + 1);
        goals[i].position = ticks[i];
    }
    return sirena_dxl_sync_move(goals, NINO_JOINTS, NINO_MOVE_WAIT);
}

static void ease_home(const uint16_t *from, const uint16_t *neutral)
{
    s_accept_stop = false;
    uint32_t ease_ms = startup_ease_ms(from, neutral);
    ESP_LOGI(TAG, "walk front easing to neutral over %lu ms", (unsigned long)ease_ms);
    if (ease_between(from, neutral, ease_ms) != ESP_OK) {
        ESP_LOGW(TAG, "walk front could not return to neutral");
    }
}

/* txt/front.txt: each line is one SYNC WRITE of all 20 servos. The 17-number
   wrapper is checked and not sent. Line 1 is reached by a 2 s ease. Later
   lines go out every 10 ms, and the 60 lines repeat every 0.6 s. */
bool nino_walk_active(void)
{
    return s_walk_active;
}

static void play_walk_front(void)
{
    int lines = parse_walk(nino_front_start, nino_front_end);
    if (lines < 2) {
        ESP_LOGW(TAG, "walk front has no gait");
        return;
    }
    if (nino_ir_blocked()) {
        ESP_LOGW(TAG, "walk front held: IR within 15 cm");
        return;
    }

    uint16_t neutral[NINO_JOINTS];
    if (!copy_neutral(neutral)) {
        ESP_LOGW(TAG, "walk front could not read the neutral pose");
        return;
    }

    sirena_dxl_goal_t read_pose[NINO_JOINTS];
    ids_of(read_pose);
    esp_err_t err = sirena_dxl_read_positions(read_pose, NINO_JOINTS, NINO_MOVE_WAIT);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "walk front could not read the pose: %s", esp_err_to_name(err));
        return;
    }
    err = sirena_dxl_set_speed(read_pose, NINO_JOINTS, NINO_WALK_SPEED, NINO_MOVE_WAIT);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "walk front could not set speed: %s", esp_err_to_name(err));
        return;
    }

    uint16_t pose[NINO_JOINTS];
    for (int i = 0; i < NINO_JOINTS; i++) {
        pose[i] = read_pose[i].position;
    }

    s_stop = false;
    s_typed_len = 0;
    s_accept_stop = true;

    uint32_t ease_ms = startup_ease_ms(pose, neutral);
    ESP_LOGI(TAG, "walk front easing to neutral over %lu ms", (unsigned long)ease_ms);
    err = ease_between(pose, neutral, ease_ms);
    if (err != ESP_OK && !s_stop) {
        s_accept_stop = false;
        restore_neutral_speed();
        return;
    }
    if (s_stop) {
        if (err != ESP_OK &&
            sirena_dxl_read_positions(read_pose, NINO_JOINTS, NINO_MOVE_WAIT) == ESP_OK) {
            for (int i = 0; i < NINO_JOINTS; i++) {
                pose[i] = read_pose[i].position;
            }
            ease_home(pose, neutral);
        }
        s_accept_stop = false;
        restore_neutral_speed();
        ESP_LOGI(TAG, "walk front stopped at neutral");
        return;
    }

    ESP_LOGI(TAG, "walk front easing to line 1 over %u ms", NINO_START_EASE_MS);
    err = ease_between(neutral, s_walk[0], NINO_START_EASE_MS);
    if (err != ESP_OK) {
        if (sirena_dxl_read_positions(read_pose, NINO_JOINTS, NINO_MOVE_WAIT) == ESP_OK) {
            for (int i = 0; i < NINO_JOINTS; i++) {
                pose[i] = read_pose[i].position;
            }
            ease_home(pose, neutral);
        } else {
            s_accept_stop = false;
        }
        restore_neutral_speed();
        return;
    }

    if (nino_ir_blocked()) {
        ESP_LOGW(TAG, "walk front held: IR within 15 cm");
        ease_home(s_walk[0], neutral);
        restore_neutral_speed();
        s_accept_stop = false;
        return;
    }

    ESP_LOGI(TAG, "walk front walking, %d lines every %u ms. type stop", lines, NINO_LINE_MS);
    s_walk_active = true;
    TickType_t started = xTaskGetTickCount();
    int sent = 1;
    bool finish_cycle = false;
    memcpy(pose, s_walk[0], sizeof(pose));
    while (!poll_stop()) {
        if (!finish_cycle && nino_ir_blocked()) {
            finish_cycle = true;
            ESP_LOGI(TAG, "walk front IR within 15 cm, finishing this cycle");
        }
        int line = sent % lines;
        TickType_t deadline = started + pdMS_TO_TICKS((uint32_t)sent * NINO_LINE_MS);
        TickType_t now = xTaskGetTickCount();
        if ((int32_t)(now - deadline) > (int32_t)pdMS_TO_TICKS(NINO_LINE_MS)) {
            int late = (int)((now - started) / pdMS_TO_TICKS(NINO_LINE_MS));
            if (late > sent) {
                if (finish_cycle) {
                    int into = sent % lines;
                    int cycle_last = (into == 0) ? sent : sent + (lines - into);
                    if (late > cycle_last) {
                        late = cycle_last;
                    }
                }
                sent = late;
            }
            if (!(finish_cycle && (sent % lines) == 0)) {
                continue;
            }
        }
        wait_until(deadline);
        if (s_stop) {
            break;
        }
        err = send_walk_line(s_walk[line]);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "walk front line %d failed: %s", line + 1, esp_err_to_name(err));
            break;
        }
        memcpy(pose, s_walk[line], sizeof(pose));
        sent++;
        /* A cycle is `lines` steps and ends on line 1 (index 0). */
        if (finish_cycle && (sent % lines) == 1) {
            break;
        }
    }
    s_walk_active = false;

    ease_home(pose, neutral);
    restore_neutral_speed();
    s_accept_stop = false;
    ESP_LOGI(TAG, "walk front done");
}

static void trim_line(char *line)
{
    size_t length = strlen(line);
    while (length > 0 && (line[length - 1] == '\n' || line[length - 1] == '\r' ||
                          line[length - 1] == ' ' || line[length - 1] == '\t')) {
        line[--length] = '\0';
    }
    char *start = line;
    while (*start == ' ' || *start == '\t') {
        start++;
    }
    if (start != line) {
        memmove(line, start, strlen(start) + 1);
    }
}

static void show_prompt(void)
{
    printf("\nnino> ");
    fflush(stdout);
}

static int read_key(void)
{
    uint8_t byte = 0;

    if (usb_serial_jtag_is_driver_installed() &&
        usb_serial_jtag_read_bytes(&byte, 1, 0) == 1) {
        return byte;
    }

    int ch = getchar();
    if (ch == EOF) {
        return -1;
    }
    return ch;
}

static bool ipv4_ok(const char *text)
{
    unsigned a = 0;
    unsigned b = 0;
    unsigned c = 0;
    unsigned d = 0;
    char tail = 0;
    if (sscanf(text, "%u.%u.%u.%u%c", &a, &b, &c, &d, &tail) != 4) {
        return false;
    }
    return a <= 255 && b <= 255 && c <= 255 && d <= 255;
}

static const char *skip_space(const char *text)
{
    while (*text == ' ' || *text == '\t') {
        text++;
    }
    return text;
}

/* A token is a bare word, or a "quoted string" that may contain spaces. */
static bool take_token(const char **cursor, char *out, size_t out_len)
{
    const char *text = skip_space(*cursor);
    if (*text == '\0' || out_len == 0) {
        return false;
    }
    size_t n = 0;
    if (*text == '"') {
        text++;
        while (*text != '\0' && *text != '"') {
            if (n + 1 >= out_len) {
                return false;
            }
            out[n++] = *text++;
        }
        if (*text != '"') {
            return false;
        }
        text++;
    } else {
        while (*text != '\0' && *text != ' ' && *text != '\t') {
            if (n + 1 >= out_len) {
                return false;
            }
            out[n++] = *text++;
        }
    }
    out[n] = '\0';
    *cursor = text;
    return n > 0 || out_len > 1;
}

static bool take_word(const char **cursor, char *out, size_t out_len)
{
    const char *text = skip_space(*cursor);
    if (*text == '\0' || out_len == 0) {
        return false;
    }
    size_t n = 0;
    while (*text != '\0' && *text != ' ' && *text != '\t') {
        if (n + 1 >= out_len) {
            return false;
        }
        out[n++] = *text++;
    }
    out[n] = '\0';
    *cursor = text;
    return true;
}

static bool starts_text(const char *typed, const char *prefix)
{
    while (*prefix != '\0') {
        if (*typed == '\0' || tolower((unsigned char)*typed) != tolower((unsigned char)*prefix)) {
            return false;
        }
        typed++;
        prefix++;
    }
    return true;
}

static void print_voice_status(void)
{
    char url[160];
    bool up = false;
    bool local = false;
    char mac[13];
    nino_server_link_status(url, sizeof url, &up, &local);
    nino_wifi_sta_mac_hex(mac);
    printf("device_id: %s\n", mac);
    printf("server mode: %s\n", local ? "local" : "remote");
    printf("voice url: \"%s\"\n", url[0] != '\0' ? url : "(not set)");
    printf("control: %s\n", up ? "up" : "down");
}

static void print_wifi_status(void)
{
    char mode[8];
    char ap_ip[16];
    char sta_ip[16];
    char ssid[33];
    bool connected = false;
    nino_wifi_link_status(mode, sizeof mode, ap_ip, sizeof ap_ip, sta_ip, sizeof sta_ip,
                          ssid, sizeof ssid, &connected);
    printf("Mode: %s\n", mode);
    if (strcmp(ap_ip, "0.0.0.0") != 0) {
        printf("AP IP: %s\n", ap_ip);
    }
    if (!same_text(mode, "AP")) {
        printf("STA: %s\n", connected ? "connected" : "disconnected");
        if (strcmp(sta_ip, "0.0.0.0") != 0) {
            printf("STA IP: %s\n", sta_ip);
        }
        if (ssid[0] != '\0') {
            printf("STA SSID: %s\n", ssid);
        }
    }
}

static bool handle_wifi_line(const char *line)
{
    if (!starts_text(line, "wifi")) {
        return false;
    }
    const char *rest = line + 4;
    if (*rest != '\0' && *rest != ' ' && *rest != '\t') {
        return false;
    }
    rest = skip_space(rest);
    char word[16];
    if (!take_word(&rest, word, sizeof word)) {
        printf("Usage: wifi mode <ap|sta|both> | wifi connect \"ssid\" [\"password\"] | wifi "
               "disconnect | wifi status | wifi setup\n");
        return true;
    }
    if (same_text(word, "status")) {
        if (skip_space(rest)[0] != '\0') {
            printf("Usage: wifi status\n");
            return true;
        }
        print_wifi_status();
        return true;
    }
    if (same_text(word, "mode")) {
        char which[8];
        if (!take_word(&rest, which, sizeof which) || skip_space(rest)[0] != '\0') {
            printf("Usage: wifi mode <ap|sta|both>\n");
            return true;
        }
        if (!same_text(which, "ap") && !same_text(which, "sta") && !same_text(which, "both")) {
            printf("Invalid mode. Use: ap, sta, or both\n");
            return true;
        }
        printf("%s\n", nino_wifi_set_mode(which) == ESP_OK ? "OK" : "Failed");
        return true;
    }
    if (same_text(word, "connect")) {
        char ssid[33];
        char pass[65];
        if (!take_token(&rest, ssid, sizeof ssid)) {
            printf("Usage: wifi connect \"ssid\" [\"password\"]\n");
            return true;
        }
        pass[0] = '\0';
        if (skip_space(rest)[0] != '\0' && !take_token(&rest, pass, sizeof pass)) {
            printf("Invalid password\n");
            return true;
        }
        if (skip_space(rest)[0] != '\0') {
            printf("Usage: wifi connect \"ssid\" [\"password\"]\n");
            return true;
        }
        if (nino_wifi_connect(ssid, pass) != ESP_OK) {
            printf("Invalid SSID\n");
            return true;
        }
        printf("Connecting...\n");
        printf("Connecting to %s...\n", ssid);
        return true;
    }
    if (same_text(word, "disconnect")) {
        if (skip_space(rest)[0] != '\0') {
            printf("Usage: wifi disconnect\n");
            return true;
        }
        if (nino_wifi_disconnect() != ESP_OK) {
            printf("Failed\n");
            return true;
        }
        printf("Disconnected\n");
        return true;
    }
    if (same_text(word, "setup")) {
        if (skip_space(rest)[0] != '\0') {
            printf("Usage: wifi setup\n");
            return true;
        }
        printf("Erasing Wi-Fi credentials and rebooting into setup (AP + BLE)...\n");
        fflush(stdout);
        if (nino_wifi_setup() != ESP_OK) {
            printf("Setup mode failed\n");
        }
        return true;
    }
    printf("Usage: wifi mode <ap|sta|both> | wifi connect \"ssid\" [\"password\"] | wifi "
           "disconnect | wifi status | wifi setup\n");
    return true;
}

static bool handle_device_line(const char *line)
{
    if (!starts_text(line, "device")) {
        return false;
    }
    const char *rest = line + 6;
    if (*rest != '\0' && *rest != ' ' && *rest != '\t') {
        return false;
    }
    rest = skip_space(rest);
    char word[16];
    char mac[13];
    nino_wifi_sta_mac_hex(mac);
    if (!take_word(&rest, word, sizeof word) || !same_text(word, "id")) {
        printf("Usage: device id\n");
        return true;
    }
    if (skip_space(rest)[0] != '\0') {
        printf("device_id is the Wi-Fi STA MAC and cannot be changed (%s)\n", mac);
        return true;
    }
    printf("device_id: %s\n", mac);
    return true;
}

static bool handle_voice_line(const char *line)
{
    if (!starts_text(line, "voice")) {
        return false;
    }
    const char *rest = line + 5;
    if (*rest != '\0' && *rest != ' ' && *rest != '\t') {
        return false;
    }
    rest = skip_space(rest);
    char word[16];
    if (!take_word(&rest, word, sizeof word)) {
        printf("Usage: voice connect <IPv4> [port] | voice mode [local|remote] | voice status | voice start\n");
        return true;
    }
    if (same_text(word, "start")) {
        if (skip_space(rest)[0] != '\0') {
            printf("Usage: voice start\n");
            return true;
        }
        nino_server_link_open_voice();
        printf("voice socket requested\n");
        return true;
    }
    if (same_text(word, "status")) {
        print_voice_status();
        return true;
    }
    if (same_text(word, "connect")) {
        char ip[16];
        char port_word[8];
        int port = CONFIG_NINO_LOCAL_PORT;
        if (!take_word(&rest, ip, sizeof ip) || !ipv4_ok(ip)) {
            printf("Usage: voice connect <IPv4> [port]   (default port %d)\n", CONFIG_NINO_LOCAL_PORT);
            return true;
        }
        if (take_word(&rest, port_word, sizeof port_word)) {
            char *end = NULL;
            long value = strtol(port_word, &end, 10);
            if (end == port_word || *end != '\0' || value < 1 || value > 65535 || skip_space(rest)[0] != '\0') {
                printf("Invalid port\n");
                return true;
            }
            port = (int)value;
        }
        char uri[160];
        snprintf(uri, sizeof uri, "ws://%s:%d/voice-query", ip, port);
        if (nino_server_set_local_url(uri) != ESP_OK) {
            printf("Could not save local URL\n");
            return true;
        }
        printf("Saved local voice url %s\n", uri);
        if (!nino_server_mode_is_local()) {
            printf("Remote mode is active. Type: voice mode local\n");
        } else {
            printf("Type voice start to open a conversation\n");
        }
        return true;
    }
    if (same_text(word, "local") || same_text(word, "remote")) {
        const char *uri = skip_space(rest);
        bool local = same_text(word, "local");
        if (uri[0] == '\0') {
            printf("Usage: voice %s <ws-uri>\n", word);
            print_voice_status();
            return true;
        }
        esp_err_t err = local ? nino_server_set_local_url(uri) : nino_server_set_remote_url(uri);
        if (err != ESP_OK) {
            printf("Could not save %s URL\n", word);
            return true;
        }
        printf("Saved %s URL %s\n", word, uri);
        if (local && !nino_server_mode_is_local()) {
            printf("Remote mode is active. Type: voice mode local\n");
        } else if (!local && nino_server_mode_is_local()) {
            printf("Local mode is active. Type: voice mode remote\n");
        }
        return true;
    }
    if (same_text(word, "url")) {
        const char *uri = skip_space(rest);
        if (uri[0] == '\0') {
            print_voice_status();
            return true;
        }
        if (nino_server_set_voice_url(uri) != ESP_OK) {
            printf("Could not save voice URL\n");
            return true;
        }
        print_voice_status();
        return true;
    }
    if (same_text(word, "mode")) {
        char which[16];
        if (skip_space(rest)[0] == '\0') {
            print_voice_status();
            return true;
        }
        if (!take_word(&rest, which, sizeof which) || skip_space(rest)[0] != '\0') {
            printf("Usage: voice mode [local|remote]\n");
            return true;
        }
        if (same_text(which, "local")) {
            nino_server_set_mode(true);
        } else if (same_text(which, "remote")) {
            nino_server_set_mode(false);
        } else {
            printf("Usage: voice mode [local|remote]\n");
            return true;
        }
        print_voice_status();
        return true;
    }
    printf("Usage: voice connect <IPv4> [port] | voice mode [local|remote] | voice status | voice start\n");
    return true;
}

static void cli_task(void *arg)
{
    (void)arg;
    char line[160];
    size_t length = 0;

    if (!usb_serial_jtag_is_driver_installed()) {
        usb_serial_jtag_driver_config_t cfg = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
        usb_serial_jtag_driver_install(&cfg);
    }
    int flags = fcntl(STDIN_FILENO, F_GETFL, 0);
    if (flags >= 0) {
        fcntl(STDIN_FILENO, F_SETFL, flags | O_NONBLOCK);
    }

    list_actions();
    show_prompt();
    while (true) {
        int ch = read_key();
        if (ch < 0) {
            char requested[32];
            if (length == 0 && take_app_action(requested, sizeof requested)) {
                run_app_action(requested);
                show_prompt();
                continue;
            }
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
        if (ch == '\r' || ch == '\n') {
            putchar('\n');
            fflush(stdout);
            if (length == 0) {
                show_prompt();
                continue;
            }
            line[length] = '\0';
            length = 0;
            trim_line(line);
            if (line[0] == '\0') {
                show_prompt();
                continue;
            }

            int volume = 0;
            if (parse_speaker_volume(line, &volume)) {
                if (volume < 0 || volume > 100) {
                    ESP_LOGW(TAG, "speaker volume must be 0..100");
                } else if (nino_speaker_set_volume(volume) == ESP_OK) {
                    ESP_LOGI(TAG, "speaker volume %d", volume);
                }
                show_prompt();
                continue;
            }
            if (nino_battery_handle_line(line) || sirena_sensors_handle_line(line)) {
                show_prompt();
                continue;
            }
            if (same_text(line, "stop")) {
                ESP_LOGI(TAG, "walk front is not running");
                show_prompt();
                continue;
            }
            if (same_text(line, "temp servo")) {
                print_servo_temperatures();
                show_prompt();
                continue;
            }
            if (same_text(line, "walk front")) {
                s_walk_from_app = false;
                play_walk_front();
                show_prompt();
                continue;
            }
            if (handle_voice_line(line) || handle_wifi_line(line) || handle_device_line(line)) {
                show_prompt();
                continue;
            }

            const nino_action_t *match = NULL;
            for (size_t i = 0; i < sizeof(s_actions) / sizeof(s_actions[0]); i++) {
                if (same_text(line, s_actions[i].name)) {
                    match = &s_actions[i];
                    break;
                }
            }
            if (match == NULL) {
                ESP_LOGW(TAG, "unknown action '%s'", line);
                list_actions();
                show_prompt();
                continue;
            }
            play_action(match);
            show_prompt();
            continue;
        }
        if (ch == '\b' || ch == 127) {
            if (length > 0) {
                length--;
                printf("\b \b");
                fflush(stdout);
            }
            continue;
        }
        if (ch < 32 || ch > 126) {
            continue;
        }
        if (length < sizeof(line) - 1) {
            line[length++] = (char)ch;
            putchar(ch);
            fflush(stdout);
        }
    }
}

void nino_cli_start(void)
{
    if (xTaskCreatePinnedToCore(cli_task, "nino_cli", 8192, NULL, 3, NULL, 0) != pdPASS) {
        ESP_LOGE(TAG, "action console was not created");
    }
}
