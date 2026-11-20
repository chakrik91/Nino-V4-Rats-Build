#pragma once

#include "esp_err.h"

/* Starts the Sirena Link control channel with Nino's motion. Call after sirena_net_start(). */
esp_err_t nino_link_start(void);
