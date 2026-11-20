#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

/* Protocol 1.0 bus speed for the AX-18 and MX-28 servos on this robot. */
#define SIRENA_DXL_BAUD 222222

typedef struct {
    uint8_t id;
    uint16_t position;
} sirena_dxl_goal_t;

/* Install the USB host and start the bus tasks. Safe to call once. */
esp_err_t sirena_dxl_start(void);

/*
 * Ping each id and read its present position, log those positions, then write
 * its goal. Blocks the caller until the USB task finishes. IDs 1-12 are MX-28
 * (0..4095); IDs 13-20 are AX-18 (0..1023). Returns ESP_OK only when every
 * goal was written, after a short settle.
 */
esp_err_t sirena_dxl_ping_and_pose(const sirena_dxl_goal_t *goals, size_t count, uint32_t timeout_ms);

/* Write goal positions on a bus that is already pinged and holding torque. */
esp_err_t sirena_dxl_move(const sirena_dxl_goal_t *goals, size_t count, uint32_t timeout_ms);

/* Same as sirena_dxl_move, after writing this moving speed on each servo. */
esp_err_t sirena_dxl_move_at(const sirena_dxl_goal_t *goals, size_t count, uint16_t speed, uint32_t timeout_ms);

/* Moving speed left by the neutral pose. */
#define SIRENA_DXL_NEUTRAL_SPEED 50

/* Write moving speed only. Positions are left where they are.
 * A speed of 0 is the servo's maximum, which a timed gait needs. */
esp_err_t sirena_dxl_set_speed(const sirena_dxl_goal_t *goals, size_t count, uint16_t speed, uint32_t timeout_ms);

/* One broadcast packet with every goal. The broadcast does not reply, and speed is unchanged. */
esp_err_t sirena_dxl_sync_move(const sirena_dxl_goal_t *goals, size_t count, uint32_t timeout_ms);

/* Read present position into each goal. The id fields select the servos. */
esp_err_t sirena_dxl_read_positions(sirena_dxl_goal_t *goals, size_t count, uint32_t timeout_ms);

/* Calls from different tasks are run one at a time. */

/* Position of a servo that did not answer a read. */
#define SIRENA_DXL_NO_ANSWER 0xFFFF

/* Like sirena_dxl_read_positions, but a servo that does not answer gets
 * SIRENA_DXL_NO_ANSWER and the rest are still read. ESP_FAIL if none answered. */
esp_err_t sirena_dxl_read_some(sirena_dxl_goal_t *goals, size_t count, uint32_t timeout_ms);

/* Torque on or off for each id. Positions are ignored. Torque on holds the
 * joint where it is (the goal register follows the joint while torque is off). */
esp_err_t sirena_dxl_torque(const sirena_dxl_goal_t *goals, size_t count, bool on, uint32_t timeout_ms);

/* Torque Enable of each id into position: 1, 0 or SIRENA_DXL_NO_ANSWER. */
esp_err_t sirena_dxl_read_torque(sirena_dxl_goal_t *goals, size_t count, uint32_t timeout_ms);
