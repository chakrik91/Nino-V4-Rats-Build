#pragma once

#include "nino_net.h"

typedef enum {
    NINO_BATT_EVENT_NONE = 0,
    NINO_BATT_EVENT_WARN,
    NINO_BATT_EVENT_STAND_SIT,
    NINO_BATT_EVENT_SIT_SLEEP,
} nino_battery_event_t;

esp_err_t nino_battery_adc_init(void);
bool nino_battery_adc_ready(void);
bool nino_battery_low_alert_active(void);
nino_battery_event_t nino_battery_take_event(void);
void nino_battery_print(void);
int nino_battery_handle_line(const char *line);
