#pragma once

#include <stdint.h>
#include "esp_err.h"

/*
 * ST7735 SPI TFT (128x160). Pin names match the module: CS, RESET, A0, SDA, SCK, LED.
 * GPIO20 is the battery ADC. Do not use it here.
 */
#define OLED_PIN_SCLK   23   /* SCK */
#define OLED_PIN_MOSI   22   /* SDA / MOSI */
#define OLED_PIN_DC     21   /* A0 / DC */
#define OLED_PIN_RST    4    /* RESET */
#define OLED_PIN_CS0    26   /* CS */
#define OLED_PIN_BL     5    /* LED backlight, held high */

#define OLED_COUNT      1
#define SSD1351_TARGET_ALL   (-1)
#define SSD1351_TARGET_LEFT  0
#define SSD1351_TARGET_RIGHT 1

#define OLED_WIDTH      128
#define OLED_HEIGHT     160

#ifndef SSD1351_SWAP_RB
#define SSD1351_SWAP_RB 0
#endif

esp_err_t ssd1351_init(void);
void ssd1351_target(int target);
int  ssd1351_get_target(void);
void ssd1351_fill_screen(uint16_t color);
void ssd1351_fill_rect(int x, int y, int w, int h, uint16_t color);
void ssd1351_draw_pixel(int x, int y, uint16_t color);
void ssd1351_draw_bitmap(int x, int y, int w, int h, const uint16_t *colors);

static inline uint16_t ssd1351_color(uint8_t r, uint8_t g, uint8_t b)
{
#if SSD1351_SWAP_RB
    uint8_t t = r;
    r = b;
    b = t;
#endif
    return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}
