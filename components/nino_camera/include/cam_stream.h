#pragma once

#include "esp_err.h"

/** Start the IMX219 capture task. JPEG frames land in a 3-slot ring. */
esp_err_t cam_stream_start(void);

/**
 * Register GET /, /stream, /jpg and /snapshot.jpg on the robot HTTP server (port 80).
 * The server listens on the STA address DHCP assigned. Call once that server exists.
 */
esp_err_t cam_http_attach(void *server);

/**
 * Copy the newest JPEG if its sequence is not *out_seq.
 * Returns false when the camera is down, the buffer is short, or the frame
 * is the one the caller already has.
 */
bool cam_stream_copy_latest(uint8_t *dst, size_t dst_cap, size_t *out_len, uint32_t *out_seq);

/** CSI stays idle until a voice session asks for frames, then stops again. */
void cam_stream_set_session_active(bool active);

bool cam_stream_session_is_active(void);

bool cam_stream_is_streaming(void);
