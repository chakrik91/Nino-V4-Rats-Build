#pragma once

#include "esp_err.h"

/* SSD1351 idle oval on HP0. Starts a task; returns at once. */
esp_err_t nino_eye_start(void);
