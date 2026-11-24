/*
 * ST7735 128x160 SPI TFT. The ssd1351_* names stay so the idle eye can draw.
 */
#include "ssd1351.h"

#include <string.h>
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "st7735";

#define ST7735_SWRESET  0x01
#define ST7735_SLPOUT   0x11
#define ST7735_NORON    0x13
#define ST7735_INVOFF   0x20
#define ST7735_DISPOFF  0x28
#define ST7735_DISPON   0x29
#define ST7735_CASET    0x2A
#define ST7735_RASET    0x2B
#define ST7735_RAMWR    0x2C
#define ST7735_MADCTL   0x36
#define ST7735_COLMOD   0x3A
#define ST7735_FRMCTR1  0xB1
#define ST7735_FRMCTR2  0xB2
#define ST7735_FRMCTR3  0xB3
#define ST7735_INVCTR   0xB4
#define ST7735_PWCTR1   0xC0
#define ST7735_PWCTR2   0xC1
#define ST7735_PWCTR3   0xC2
#define ST7735_PWCTR4   0xC3
#define ST7735_PWCTR5   0xC4
#define ST7735_VMCTR1   0xC5
#define ST7735_GMCTRP1  0xE0
#define ST7735_GMCTRN1  0xE1

#define SPI_HOST_ID     SPI2_HOST
#define SPI_CLOCK_HZ    (20 * 1000 * 1000)
#define CHUNK_PIXELS    2048
#define COL_OFFSET      0
#define ROW_OFFSET      0

static spi_device_handle_t s_spi;
static int s_target = SSD1351_TARGET_ALL;
static uint8_t s_color_chunk[CHUNK_PIXELS * 2];

static void write_cmd(uint8_t cmd)
{
    gpio_set_level(OLED_PIN_DC, 0);
    spi_transaction_t trans = {
        .length = 8,
        .tx_buffer = &cmd,
    };
    ESP_ERROR_CHECK(spi_device_polling_transmit(s_spi, &trans));
}

static void write_data(const uint8_t *data, size_t len)
{
    if (len == 0) {
        return;
    }
    gpio_set_level(OLED_PIN_DC, 1);
    spi_transaction_t trans = {
        .length = len * 8,
        .tx_buffer = data,
    };
    ESP_ERROR_CHECK(spi_device_polling_transmit(s_spi, &trans));
}

static void write_data_byte(uint8_t value)
{
    write_data(&value, 1);
}

static void set_window(int x0, int y0, int x1, int y1)
{
    uint8_t col[4] = {
        (uint8_t)((x0 + COL_OFFSET) >> 8),
        (uint8_t)(x0 + COL_OFFSET),
        (uint8_t)((x1 + COL_OFFSET) >> 8),
        (uint8_t)(x1 + COL_OFFSET),
    };
    uint8_t row[4] = {
        (uint8_t)((y0 + ROW_OFFSET) >> 8),
        (uint8_t)(y0 + ROW_OFFSET),
        (uint8_t)((y1 + ROW_OFFSET) >> 8),
        (uint8_t)(y1 + ROW_OFFSET),
    };
    write_cmd(ST7735_CASET);
    write_data(col, sizeof col);
    write_cmd(ST7735_RASET);
    write_data(row, sizeof row);
    write_cmd(ST7735_RAMWR);
}

void ssd1351_target(int target)
{
    (void)target;
    s_target = SSD1351_TARGET_ALL;
}

int ssd1351_get_target(void)
{
    return s_target;
}

static void hardware_reset(void)
{
    gpio_set_level(OLED_PIN_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(10));
    gpio_set_level(OLED_PIN_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(20));
    gpio_set_level(OLED_PIN_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(120));
}

static void init_panel(void)
{
    write_cmd(ST7735_SWRESET);
    vTaskDelay(pdMS_TO_TICKS(150));
    write_cmd(ST7735_SLPOUT);
    vTaskDelay(pdMS_TO_TICKS(150));

    write_cmd(ST7735_FRMCTR1);
    write_data_byte(0x01);
    write_data_byte(0x2C);
    write_data_byte(0x2D);
    write_cmd(ST7735_FRMCTR2);
    write_data_byte(0x01);
    write_data_byte(0x2C);
    write_data_byte(0x2D);
    write_cmd(ST7735_FRMCTR3);
    write_data_byte(0x01);
    write_data_byte(0x2C);
    write_data_byte(0x2D);
    write_data_byte(0x01);
    write_data_byte(0x2C);
    write_data_byte(0x2D);

    write_cmd(ST7735_INVCTR);
    write_data_byte(0x07);

    write_cmd(ST7735_PWCTR1);
    write_data_byte(0xA2);
    write_data_byte(0x02);
    write_data_byte(0x84);
    write_cmd(ST7735_PWCTR2);
    write_data_byte(0xC5);
    write_cmd(ST7735_PWCTR3);
    write_data_byte(0x0A);
    write_data_byte(0x00);
    write_cmd(ST7735_PWCTR4);
    write_data_byte(0x8A);
    write_data_byte(0x2A);
    write_cmd(ST7735_PWCTR5);
    write_data_byte(0x8A);
    write_data_byte(0xEE);
    write_cmd(ST7735_VMCTR1);
    write_data_byte(0x0E);

    write_cmd(ST7735_INVOFF);
    /* The module is mounted upside down. 0xC8 was MY|MX|BGR. Clearing MY and MX
       rotates the picture 180 degrees around the panel center, so the eyes stay
       in the same place and read the right way up. */
    write_cmd(ST7735_MADCTL);
    write_data_byte(0x08);
    write_cmd(ST7735_COLMOD);
    write_data_byte(0x05);

    static const uint8_t gmctrp[] = {
        0x02, 0x1C, 0x07, 0x12, 0x37, 0x32, 0x29, 0x2D,
        0x29, 0x25, 0x2B, 0x39, 0x00, 0x01, 0x03, 0x10,
    };
    static const uint8_t gmctrn[] = {
        0x03, 0x1D, 0x07, 0x06, 0x2E, 0x2C, 0x29, 0x2D,
        0x2E, 0x2E, 0x37, 0x3F, 0x00, 0x00, 0x02, 0x10,
    };
    write_cmd(ST7735_GMCTRP1);
    write_data(gmctrp, sizeof gmctrp);
    write_cmd(ST7735_GMCTRN1);
    write_data(gmctrn, sizeof gmctrn);

    write_cmd(ST7735_NORON);
    vTaskDelay(pdMS_TO_TICKS(10));
    write_cmd(ST7735_DISPON);
    vTaskDelay(pdMS_TO_TICKS(100));
}

esp_err_t ssd1351_init(void)
{
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << OLED_PIN_DC) | (1ULL << OLED_PIN_RST) | (1ULL << OLED_PIN_BL),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io));
    gpio_set_level(OLED_PIN_DC, 1);
    gpio_set_level(OLED_PIN_RST, 1);
    gpio_set_level(OLED_PIN_BL, 1);

    spi_bus_config_t buscfg = {
        .mosi_io_num = OLED_PIN_MOSI,
        .miso_io_num = -1,
        .sclk_io_num = OLED_PIN_SCLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = OLED_WIDTH * OLED_HEIGHT * 2,
    };
    esp_err_t err = spi_bus_initialize(SPI_HOST_ID, &buscfg, SPI_DMA_CH_AUTO);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "SPI bus init failed: %s", esp_err_to_name(err));
        return err;
    }

    spi_device_interface_config_t devcfg = {
        .clock_speed_hz = SPI_CLOCK_HZ,
        .mode = 0,
        .spics_io_num = OLED_PIN_CS0,
        .queue_size = 1,
        .flags = SPI_DEVICE_NO_DUMMY,
    };
    err = spi_bus_add_device(SPI_HOST_ID, &devcfg, &s_spi);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "SPI device add failed: %s", esp_err_to_name(err));
        return err;
    }

    hardware_reset();
    init_panel();
    ssd1351_fill_screen(0x0000);
    ESP_LOGI(TAG, "ST7735 ready %dx%d  SCK=%d SDA=%d A0=%d RST=%d CS=%d LED=%d",
             OLED_WIDTH, OLED_HEIGHT, OLED_PIN_SCLK, OLED_PIN_MOSI, OLED_PIN_DC,
             OLED_PIN_RST, OLED_PIN_CS0, OLED_PIN_BL);
    return ESP_OK;
}

void ssd1351_fill_rect(int x, int y, int w, int h, uint16_t color)
{
    if (w <= 0 || h <= 0) {
        return;
    }
    if (x < 0) {
        w += x;
        x = 0;
    }
    if (y < 0) {
        h += y;
        y = 0;
    }
    if (x + w > OLED_WIDTH) {
        w = OLED_WIDTH - x;
    }
    if (y + h > OLED_HEIGHT) {
        h = OLED_HEIGHT - y;
    }
    if (w <= 0 || h <= 0) {
        return;
    }

    const uint8_t hi = (uint8_t)(color >> 8);
    const uint8_t lo = (uint8_t)(color & 0xFF);
    const size_t total = (size_t)w * (size_t)h;
    size_t prefill = total > CHUNK_PIXELS ? CHUNK_PIXELS : total;
    for (size_t i = 0; i < prefill; i++) {
        s_color_chunk[i * 2] = hi;
        s_color_chunk[(i * 2) + 1] = lo;
    }

    set_window(x, y, x + w - 1, y + h - 1);
    size_t remaining = total;
    while (remaining > 0) {
        size_t batch = remaining > CHUNK_PIXELS ? CHUNK_PIXELS : remaining;
        write_data(s_color_chunk, batch * 2);
        remaining -= batch;
    }
}

void ssd1351_fill_screen(uint16_t color)
{
    ssd1351_fill_rect(0, 0, OLED_WIDTH, OLED_HEIGHT, color);
}

void ssd1351_draw_pixel(int x, int y, uint16_t color)
{
    if (x < 0 || y < 0 || x >= OLED_WIDTH || y >= OLED_HEIGHT) {
        return;
    }
    const uint8_t bytes[2] = { (uint8_t)(color >> 8), (uint8_t)(color & 0xFF) };
    set_window(x, y, x, y);
    write_data(bytes, sizeof bytes);
}

void ssd1351_draw_bitmap(int x, int y, int w, int h, const uint16_t *colors)
{
    if (colors == NULL || w <= 0 || h <= 0) {
        return;
    }
    if (x < 0 || y < 0 || x + w > OLED_WIDTH || y + h > OLED_HEIGHT) {
        return;
    }

    set_window(x, y, x + w - 1, y + h - 1);
    size_t remaining = (size_t)w * (size_t)h;
    size_t source_offset = 0;
    while (remaining > 0) {
        size_t batch = remaining > CHUNK_PIXELS ? CHUNK_PIXELS : remaining;
        for (size_t i = 0; i < batch; i++) {
            uint16_t color = colors[source_offset + i];
            s_color_chunk[i * 2] = (uint8_t)(color >> 8);
            s_color_chunk[(i * 2) + 1] = (uint8_t)(color & 0xFF);
        }
        write_data(s_color_chunk, batch * 2);
        source_offset += batch;
        remaining -= batch;
    }
}
