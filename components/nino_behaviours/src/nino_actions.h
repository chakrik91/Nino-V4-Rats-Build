#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

/* Starts the motion task and the serial console. Call once bring-up has finished. */
void nino_cli_start(void);

/* True while the latest IR reading is within 15 cm. The body task updates it. */
bool nino_ir_blocked(void);

/* True while walk front is sending gait lines. */
bool nino_walk_active(void);

/*
 * Motion for Sirena Link (nino_link.c) and the console. Requests are queued to
 * the motion task and return at once. One action plays at a time: play while
 * another plays is ESP_ERR_INVALID_STATE.
 */
size_t nino_action_count(void);
const char *nino_action_name(size_t index);
bool nino_action_loops(const char *name);   /* walk front, and a looping clip */
esp_err_t nino_action_play(const char *name); /* also "walk front" and "clip" */
esp_err_t nino_action_stop(void);             /* holds the pose reached */
esp_err_t nino_action_stop_neutral(void);
esp_err_t nino_action_relax(void);            /* arms and head only */
int nino_action_state(void);                  /* 0 arms relaxed, 1 standing, 2 moving */
int nino_action_speed(void);
esp_err_t nino_action_set_speed(uint8_t percent); /* 10..100 */

size_t nino_action_joints(uint8_t *ids, int *ticks, size_t max);
esp_err_t nino_action_servo_torque(uint8_t id, bool on);
int nino_action_servo_torque_on(uint8_t id);
esp_err_t nino_action_servo_move(uint8_t id, uint16_t ticks, uint16_t speed);
esp_err_t nino_action_stream(const int *ticks, size_t count, uint16_t time_ms);

esp_err_t nino_action_clip_clear(bool loop);
esp_err_t nino_action_clip_add(const char *row); /* move_ms,hold_ms,20 ticks */
size_t nino_action_clip_rows(void);
