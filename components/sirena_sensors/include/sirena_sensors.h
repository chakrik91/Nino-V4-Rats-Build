/*
 * I2C sensors on the bus described in sensor-integration.md.
 * The caller task is the only task that may use this bus.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "driver/i2c_master.h"
#include "esp_err.h"

typedef struct {
    int sda_gpio;
    int scl_gpio;
    uint32_t scl_hz;
} sirena_sensors_config_t;

typedef struct {
    bool imu_ok;
    float accel_g[3];
    float gyro_dps[3];
    float roll_deg;
    float pitch_deg;
    float yaw_deg;
    float accel_roll_deg;
    float accel_pitch_deg;
    float temp_c;

    bool touch_ok;
    uint16_t touch_keys; /* bit n is QT2120 key n, keys 0–11 */

    bool ir_ok;
    bool ir_in_range; /* false at or beyond 50 cm */
    float distance_cm;
} sirena_sensors_reading_t;

/* Create the bus. Does not talk to the sensor chips yet. */
esp_err_t sirena_sensors_init(const sirena_sensors_config_t *config);

i2c_master_bus_handle_t sirena_sensors_bus(void);

/* Scan the bus, then identify MPU9250, QT2120 and GP2Y0E03. */
esp_err_t sirena_sensors_probe(void);

esp_err_t sirena_sensors_read(sirena_sensors_reading_t *out);

/* Last sample from the I2C owner task. Safe to call from the console. */
bool sirena_sensors_last(sirena_sensors_reading_t *out);
void sirena_sensors_print(void);
void sirena_sensors_reset_orientation(void);
int sirena_sensors_handle_line(const char *line);
