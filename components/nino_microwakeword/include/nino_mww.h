#pragma once

#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Start Ok Nino microWakeWord inference (16 kHz mono int16 feed). */
esp_err_t nino_mww_start(const uint8_t *model_start, size_t model_bytes, float probability_cutoff,
                         size_t sliding_window_size, size_t feature_step_ms, size_t tensor_arena_bytes);

void nino_mww_stop(void);

bool nino_mww_is_running(void);

/** Feed PCM; call from one reader task (e.g. wake task). */
esp_err_t nino_mww_feed_pcm(const int16_t *samples, size_t count);

/** True once after a detection; clears the latch. */
bool nino_mww_take_detected(void);

/** Drop the score window and any latched detection so playback cannot re-wake. */
void nino_mww_rearm(void);

/** Reset the mic frontend and the streaming model after a stretch of quiet.
 *  The noise gain otherwise climbs until a click scores as Ok Nino. */
void nino_mww_quiesce(void);

void nino_mww_set_paused(bool paused);

#ifdef __cplusplus
}
#endif
