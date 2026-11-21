#pragma once

#include "nino_net.h"

esp_err_t nino_battery_adc_init(void);
bool nino_battery_adc_ready(void);
bool nino_battery_low_alert_active(void);
void nino_battery_print(void);
int nino_battery_handle_line(const char *line);
