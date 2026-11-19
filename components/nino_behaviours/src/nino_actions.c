/*
 * Pose files in txt/ played from the serial monitor.
 * "bow" plays txt/v3 bow.txt. Each delay is a min-jerk ease, one sync-write
 * of every servo at 100 Hz, then that frame's pause. Moving speed stays 0
 * so the stream sets the pace, the same way vel/nino_hw.py plays a file.
 */
#include <ctype.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/usb_serial_jtag.h"
#include "esp_log.h"

#include "nino_actions.h"
#include "nino_speaker.h"
#include "sirena_dxl.h"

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

static const char *TAG = "nino";

#define NINO_FRAME_MAX   12
#define NINO_JOINTS      20
#define NINO_MOVE_WAIT   3000
#define NINO_CLAP_SPEED  100
#define NINO_GOAL_MS     10
#define NINO_START_EASE_MS 2000
#define NINO_MIN_MOVE_MS 50
#define NINO_WALK_MAX    64
/* 60 lines cover the 0.6 s cycle. Line 1 is the ease target, not a timed row. */
#define NINO_LINE_MS     10
/* MX-28 Moving Speed. 0 is uncapped. This file was tuned at 200 (~23 rpm):
   the knee goals are faster than the servo, and the cap is the step that walks. */
#define NINO_WALK_SPEED  200
/* txt/front.txt holds the chest behind the soles: with no shift the robot
   sits back. 43 ticks fell forward, and 20 still did. 18 is a step under
   that. The ankles move by the same amount so the soles are not tipped. */
#define NINO_WALK_HIP_FORWARD    25
#define NINO_WALK_ANKLE_FORWARD  12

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
    {"both arms wave", nino_wave_start, nino_wave_end, 0},
    {"bow", nino_bow_start, nino_bow_end, 0},
    {"clap", nino_clap_start, nino_clap_end, NINO_CLAP_SPEED},
    {"clap_sim", nino_clap_sim_start, nino_clap_sim_end, NINO_CLAP_SPEED},
    {"flex", nino_flex_start, nino_flex_end, 0},
    {"flying kiss", nino_kiss_start, nino_kiss_end, 0},
    {"forward getup", nino_getup_start, nino_getup_end, 0},
    {"genact 3", nino_genact_start, nino_genact_end, 0},
    {"intentional fall", nino_fall_start, nino_fall_end, 0},
    {"neutral", nino_neutral_start, nino_neutral_end, 0},
    {"sit sleep", nino_sleep_start, nino_sleep_end, 0},
    {"squat", nino_squat_start, nino_squat_end, 0},
    {"stand to sit", nino_sit_start, nino_sit_end, 0},
};

static nino_frame_t s_frames[NINO_FRAME_MAX];
static size_t s_frame_count;
static uint16_t s_walk[NINO_WALK_MAX][NINO_JOINTS];
static size_t s_walk_count;
static char s_walk_text[512];
static bool s_accept_stop;
static bool s_stop;
static char s_typed[16];
static size_t s_typed_len;

static int read_key(void);
static bool poll_stop(void);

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
    ESP_LOGI(TAG, "actions: both arms wave, bow, clap, clap_sim, flex, flying kiss, forward getup, genact 3, intentional fall, neutral, sit sleep, squat, stand to sit, walk front");
    ESP_LOGI(TAG, "stop ends walk front and returns to neutral");
    ESP_LOGI(TAG, "speaker volume <0-100> sets the speaker level");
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

static bool poll_stop(void)
{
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
        if (s_accept_stop && s_stop) {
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
        if (s_accept_stop && s_stop) {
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

static void play_action(const nino_action_t *action)
{
    s_accept_stop = false;
    int frames = parse_action(action->start, action->end);
    if (frames <= 0) {
        ESP_LOGW(TAG, "%s has no frames", action->name);
        return;
    }

    sirena_dxl_goal_t read_pose[NINO_JOINTS];
    ids_of(read_pose);
    esp_err_t err = sirena_dxl_read_positions(read_pose, NINO_JOINTS, NINO_MOVE_WAIT);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "%s could not read the pose: %s", action->name, esp_err_to_name(err));
        return;
    }
    err = sirena_dxl_set_speed(read_pose, NINO_JOINTS, 0, NINO_MOVE_WAIT);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "%s could not set speed: %s", action->name, esp_err_to_name(err));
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
            return;
        }
        memcpy(pose, target, sizeof(pose));
        if (frame->pause_ms > 0) {
            vTaskDelay(pdMS_TO_TICKS(frame->pause_ms));
        }
    }
    restore_neutral_speed();
    ESP_LOGI(TAG, "%s done", action->name);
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
static volatile bool s_walk_active;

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

static void cli_task(void *arg)
{
    (void)arg;
    char line[48];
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
            if (same_text(line, "stop")) {
                ESP_LOGI(TAG, "walk front is not running");
                show_prompt();
                continue;
            }
            if (same_text(line, "walk front")) {
                play_walk_front();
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
