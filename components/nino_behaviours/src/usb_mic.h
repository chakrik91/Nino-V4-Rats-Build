#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Software gain applied to USB PCM. AEC undoes this before the filter. */
#ifndef USB_MIC_SW_GAIN_NUM
#define USB_MIC_SW_GAIN_NUM 8
#endif
#ifndef USB_MIC_SW_GAIN_DEN
#define USB_MIC_SW_GAIN_DEN 1
#endif

/**
 * How many times louder USB capture is than the idle level the speech gate
 * was tuned for. 1 until a ReSpeaker gain hold is applied.
 */
uint32_t usb_mic_pcm_boost(void);

/** Install UAC host client and background tasks (call once after usb_host_install). */
esp_err_t usb_mic_start(void);

/** Init FS PHY on GPIO header (call before usb_host_install when using header mic). */
esp_err_t usb_mic_phy_init_for_header(void);

bool usb_mic_ready(void);
bool usb_mic_uac_open(void);

/** Read 16 kHz mono PCM; blocks up to USB_MIC_READ_TIMEOUT_MS when ring is empty. */
esp_err_t usb_mic_read(int16_t *samples, int sample_count);

/**
 * Same stream as usb_mic_read, before the 8x software gain.
 * The wake model uses this so a loud ReSpeaker frame is not clipped.
 */
esp_err_t usb_mic_read_wake(int16_t *samples, int sample_count);

/** Drop queued pre-gain samples. Does not touch the conversation ring. */
void usb_mic_flush_wake(void);

/** Bytes of captured PCM waiting in the ring. Zero when the mic is closed. */
size_t usb_mic_pcm_pending(void);

/**
 * Copy speaker PCM to the ReSpeaker USB playback stream.
 * That stream is the 3.5 mm jack output and the XVF-3000 AEC reference. Mono int16.
 * Safe to call when playback is not open; drops if the USB buffer is full.
 */
void usb_mic_write_ref(const int16_t *mono, size_t sample_count, uint32_t sample_rate_hz);

/** Apply the robot volume (0–100) to the ReSpeaker jack. */
void usb_mic_set_playback_volume(int percent);

/** Log the playback rates the ReSpeaker is advertising. */
void usb_mic_log_playback_alts(void);

/**
 * Restart the jack at @p hz. Restores 16 kHz and returns ESP_ERR_NOT_FOUND
 * when the device does not list that rate.
 */
esp_err_t usb_mic_playback_set_rate(uint32_t hz);

/** Play a 150 Hz–8 kHz tone sweep on the jack. Blocks for the duration. */
void usb_mic_play_sweep(uint32_t rate_hz, uint32_t duration_ms);

/** True once the ReSpeaker playback interface is streaming. */
bool usb_mic_ref_ready(void);

/** Halt the 3.5 mm jack immediately and keep it halted until the next reply. */
void usb_mic_playback_halt(void);

/** Open the jack again. Ignored while a barge-in hold is latched. */
void usb_mic_playback_resume(void);

/** Clear the barge-in hold and open the jack for a new server reply. */
void usb_mic_playback_arm_reply(void);

/**
 * Latest mean-absolute levels from the ReSpeaker 6-channel stream.
 * ch0 is the processed channel, ch1 one raw mic, ch5 the playback reference.
 * Values stay 0 until a 6-channel chunk arrives.
 */
void usb_mic_board_levels(uint32_t *ch0, uint32_t *ch1, uint32_t *ch5);

void usb_mic_flush(void);

/** Prevent UAC from opening a non-header USB audio interface. */
void usb_mic_block_dev_addr(uint8_t dev_addr);

/** Open the last known header mic if the stream dropped. Safe to call often. */
void usb_mic_reopen(void);

void usb_mic_print_status(void);
void usb_mic_print_usb_devices(void);

#ifdef __cplusplus
}
#endif
