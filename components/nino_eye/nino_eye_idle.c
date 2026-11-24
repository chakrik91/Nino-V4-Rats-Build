#include "nino_eye_idle.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "ssd1351.h"

/* Panel is 128x160 and mounted upside down. The scan is rotated 180 in the
   driver, so the oval stays on the glass center with no extra vertical shift. */
#define IDLE_WIDTH      OLED_WIDTH
#define IDLE_HEIGHT     OLED_HEIGHT
#define IDLE_CX         (IDLE_WIDTH / 2)
#define IDLE_VOFFSET    0
#define IDLE_CY         (IDLE_HEIGHT / 2 + IDLE_VOFFSET)

#define IDLE_CLIP_HALF_W  46
#define IDLE_CLIP_Y0      (IDLE_CY - 52)
#define IDLE_CLIP_Y1      (IDLE_CY + 52)

#define IDLE_RX         NINO_EYE_IDLE_RX
#define IDLE_RY         NINO_EYE_IDLE_RY

static const volatile bool *s_run_flag;

static uint16_t idle_bg(void)
{
    return ssd1351_color(255, 255, 255);
}

static uint16_t idle_fg(void)
{
    return ssd1351_color(0, 0, 0);
}

static int idle_half_width(int rx, int ry, int dy)
{
    int dy2 = dy * dy;
    int ry2 = ry * ry;
    if (dy2 > ry2) {
        return -1;
    }

    int64_t target = (int64_t)rx * rx * (ry2 - dy2);
    int dx = 0;
    while ((int64_t)(dx + 1) * (dx + 1) * ry2 <= target) {
        dx++;
    }
    return dx;
}

static void idle_hline(int x, int y, int width, uint16_t color)
{
    if (y < IDLE_CLIP_Y0 || y > IDLE_CLIP_Y1 || width <= 0) {
        return;
    }

    const int clip_x0 = IDLE_CX - IDLE_CLIP_HALF_W;
    const int clip_x1 = IDLE_CX + IDLE_CLIP_HALF_W;
    if (x + width <= clip_x0 || x > clip_x1) {
        return;
    }
    if (x < clip_x0) {
        width -= (clip_x0 - x);
        x = clip_x0;
    }
    if (x + width - 1 > clip_x1) {
        width = clip_x1 - x + 1;
    }
    if (width <= 0 || y < 0 || y >= IDLE_HEIGHT) {
        return;
    }

    if (x < 0) {
        width += x;
        x = 0;
    }
    if (x + width > IDLE_WIDTH) {
        width = IDLE_WIDTH - x;
    }
    if (width <= 0) {
        return;
    }

    ssd1351_fill_rect(x, y, width, 1, color);
}

static void idle_rows(int center_x, int rx, int ry, int top, int bottom, uint16_t fill)
{
    if (top < 0) {
        top = 0;
    }
    if (bottom >= IDLE_HEIGHT) {
        bottom = IDLE_HEIGHT - 1;
    }
    if (top > bottom) {
        return;
    }

    for (int y = top; y <= bottom; y++) {
        int dx = idle_half_width(rx, ry, y - IDLE_CY);
        if (dx < 0) {
            continue;
        }
        idle_hline(center_x - dx, y, (dx * 2) + 1, fill);
    }
}

static void idle_note(void (*on_open)(int cx, int rx, int ry, int top, int bottom))
{
    if (on_open != NULL) {
        on_open(IDLE_CX, IDLE_RX, IDLE_RY, IDLE_CY - IDLE_RY, IDLE_CY + IDLE_RY);
    }
}

static bool idle_wait(int total_ms, bool (*keep_going)(void))
{
    int elapsed = 0;
    while (elapsed < total_ms) {
        if (keep_going != NULL && !keep_going()) {
            return false;
        }

        int slice_ms = total_ms - elapsed;
        if (slice_ms > 25) {
            slice_ms = 25;
        }
        vTaskDelay(pdMS_TO_TICKS(slice_ms));
        elapsed += slice_ms;
    }

    return keep_going == NULL || keep_going();
}

/* Hold open, close, pause shut, reopen. Returns false if keep_going drops out. */
static bool idle_blink(bool (*keep_going)(void),
                       void (*on_open)(int cx, int rx, int ry, int top, int bottom))
{
    const int rx = IDLE_RX;
    const int ry = IDLE_RY;
    const int step = NINO_EYE_IDLE_BLINK_STEP;
    const int frame_ms = NINO_EYE_IDLE_BLINK_MS;

    if (!idle_wait(NINO_EYE_IDLE_HOLD_MS / 2, keep_going)) {
        return false;
    }

    int previous_open = ry;
    for (int open = ry - step; open >= 0; open -= step) {
        if (keep_going != NULL && !keep_going()) {
            return false;
        }
        idle_rows(IDLE_CX, rx, ry, IDLE_CY - previous_open, IDLE_CY - open - 1, idle_bg());
        idle_rows(IDLE_CX, rx, ry, IDLE_CY + open + 1, IDLE_CY + previous_open, idle_bg());
        previous_open = open;
        if (!idle_wait(frame_ms, keep_going)) {
            return false;
        }
    }

    idle_rows(IDLE_CX, rx, ry, IDLE_CY - ry, IDLE_CY + ry, idle_bg());
    if (!idle_wait(NINO_EYE_IDLE_CLOSED_MS, keep_going)) {
        return false;
    }

    int previous_reveal = 0;
    idle_rows(IDLE_CX, rx, ry, IDLE_CY, IDLE_CY, idle_fg());
    for (int open = step; open <= ry; open += step) {
        if (keep_going != NULL && !keep_going()) {
            return false;
        }
        idle_rows(IDLE_CX, rx, ry, IDLE_CY - open, IDLE_CY - previous_reveal - 1, idle_fg());
        idle_rows(IDLE_CX, rx, ry, IDLE_CY + previous_reveal + 1, IDLE_CY + open, idle_fg());
        previous_reveal = open;
        if (!idle_wait(frame_ms, keep_going)) {
            return false;
        }
    }

    if (previous_reveal < ry) {
        idle_rows(IDLE_CX, rx, ry, IDLE_CY - ry, IDLE_CY - previous_reveal - 1, idle_fg());
        idle_rows(IDLE_CX, rx, ry, IDLE_CY + previous_reveal + 1, IDLE_CY + ry, idle_fg());
    }

    idle_note(on_open);
    return true;
}

void nino_eye_idle_animate(bool (*keep_going)(void),
                           void (*on_open)(int cx, int rx, int ry, int top, int bottom))
{
    idle_rows(IDLE_CX, IDLE_RX, IDLE_RY, IDLE_CY - IDLE_RY, IDLE_CY + IDLE_RY, idle_fg());
    idle_note(on_open);

    while (keep_going == NULL || keep_going()) {
        if (!idle_blink(keep_going, on_open)) {
            return;
        }
    }
}

static bool idle_run_still_going(void)
{
    return s_run_flag == NULL || *s_run_flag;
}

void nino_eye_idle_run(const volatile bool *run)
{
    s_run_flag = run;
    ssd1351_fill_screen(idle_bg());
    nino_eye_idle_animate(idle_run_still_going, NULL);
}
