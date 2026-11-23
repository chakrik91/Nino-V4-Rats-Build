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

/*
 * Call before sirena_dxl_start(). The header FS PHY (GPIO 24/25) is already
 * up, so the host keeps both ports: the mic on the header and the U2D2 on J18.
 */
void sirena_dxl_use_header_usb(bool header_phy);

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

/* Present temperature, degrees C, into each goal's position. 0xFFFF means no reply.
 * Address 43 on both the MX-28 and the AX-18. A missed servo does not fail the call. */
esp_err_t sirena_dxl_read_temperatures(sirena_dxl_goal_t *goals, size_t count, uint32_t timeout_ms);
