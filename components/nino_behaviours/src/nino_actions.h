#pragma once

#include <stdbool.h>

/* Serial commands for the pose files in txt/. Call once bring-up has finished. */
void nino_cli_start(void);

/* True while the latest IR reading is within 15 cm. The body task updates it. */
bool nino_ir_blocked(void);

/* True while walk front is sending gait lines. */
bool nino_walk_active(void);
