#pragma once

#include <stdbool.h>

/*
 * Idle eye: centered black oval on white, slow blink.
 *
 * This file is the idle expression. Copy nino_eye_idle.c and this header
 * into another project that already has the SSD1351 driver, then:
 *
 *     ssd1351_init();
 *     nino_eye_idle_run(NULL);            // block on this task forever
 *     nino_eye_idle_run(&keep_running);   // return when keep_running is false
 *
 * Inside this demo, nino_eye_idle() still switches the emotion engine.
 * The engine draws idle by calling nino_eye_idle_animate().
 */

#define NINO_EYE_IDLE_RX          24
#define NINO_EYE_IDLE_RY          30
/* Open time before each blink is half of this (same as the old shared blink). */
#define NINO_EYE_IDLE_HOLD_MS     10000
#define NINO_EYE_IDLE_CLOSED_MS   240
#define NINO_EYE_IDLE_BLINK_STEP  3
#define NINO_EYE_IDLE_BLINK_MS    45

/* Clear to white and loop until *run is false. NULL runs forever. */
void nino_eye_idle_run(const volatile bool *run);

/*
 * One idle loop for the emotion engine. Does not clear the screen.
 * keep_going == NULL runs forever. on_open == NULL is ignored; otherwise it
 * is called each time the full open oval is on screen, so the next emotion
 * can erase that exact shape.
 */
void nino_eye_idle_animate(bool (*keep_going)(void),
                           void (*on_open)(int cx, int rx, int ry, int top, int bottom));
