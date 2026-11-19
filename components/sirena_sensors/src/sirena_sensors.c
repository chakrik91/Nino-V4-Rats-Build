#include "sirena_sensors.h"

#include <string.h>

#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "sensors";

#define MPU9250_ADDR      0x68
#define QT2120_ADDR       0x1C
#define GP2Y0E03_ADDR     0x40

#define MPU9250_WHO_AM_I  0x75
#define MPU9250_WHO_VALUE 0x71
#define MPU9250_PWR_MGMT  0x6B
#define MPU9250_USER_CTRL 0x6A
#define MPU9250_INT_PIN   0x37
#define MPU9250_GYRO_CFG  0x1B
#define MPU9250_ACCEL_CFG 0x1C
#define MPU9250_ACCEL_OUT 0x3B

#define QT2120_CHIP_ID    0x00
#define QT2120_CHIP_VALUE 0x3E
#define QT2120_DETECT     0x02
#define QT2120_CALIBRATE  0x06
#define QT2120_DI         0x0B
#define QT2120_DTHR0      0x10
#define QT2120_KEYS       12
/* Same touch setup as the QT2120 reference: integrator 10, 50 counts per key. */
#define QT2120_DI_VALUE   10
#define QT2120_DTHR       50

#define GP2Y_SHIFT        0x35
#define GP2Y_DISTANCE     0x5E
#define GP2Y_OUT_OF_RANGE_CM 50.0f

#define I2C_TIMEOUT_MS    100

/* ±2 g → 16384 LSB/g, ±250 °/s → 131 LSB per °/s. MPU-9250 temperature formula. */
#define ACCEL_LSB_PER_G   16384.0f
#define GYRO_LSB_PER_DPS  131.0f

typedef struct {
    uint8_t addr;
    const char *hint;
} bus_hint_t;

static const bus_hint_t s_hints[] = {
    {0x13, "VCNL4010 proximity"},
    {0x29, "VL53L0X distance"},
    {0x33, "MLX90640 thermal"},
    {0x39, "APDS-9960 gesture"},
    {0x40, "GP2Y0E03 distance"},
    {0x5A, "MLX90614 temperature"},
    {0x60, "VCNL4040 proximity"},
    {0x69, "AMG8833 thermal"},
};

static i2c_master_bus_handle_t s_bus;
static i2c_master_dev_handle_t s_mpu;
static i2c_master_dev_handle_t s_touch;
static i2c_master_dev_handle_t s_ir;
static uint32_t s_scl_hz;
static bool s_mpu_ok;
static bool s_touch_ok;
static bool s_ir_ok;

static esp_err_t add_device(uint8_t addr, i2c_master_dev_handle_t *out)
{
    i2c_device_config_t dev = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = s_scl_hz,
    };
    return i2c_master_bus_add_device(s_bus, &dev, out);
}

static esp_err_t write_reg(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t value)
{
    uint8_t buf[2] = {reg, value};
    return i2c_master_transmit(dev, buf, sizeof(buf), I2C_TIMEOUT_MS);
}

static esp_err_t read_regs(i2c_master_dev_handle_t dev, uint8_t reg, uint8_t *data, size_t len)
{
    return i2c_master_transmit_receive(dev, &reg, 1, data, len, I2C_TIMEOUT_MS);
}

static int16_t be_i16(const uint8_t *p)
{
    return (int16_t)(((uint16_t)p[0] << 8) | p[1]);
}

static const char *hint_for(uint8_t addr)
{
    for (size_t i = 0; i < sizeof(s_hints) / sizeof(s_hints[0]); i++) {
        if (s_hints[i].addr == addr) {
            return s_hints[i].hint;
        }
    }
    return NULL;
}

static void scan_bus(void)
{
    /* sensor-integration.md: ping 0x03–0x77 once, skip the parts this driver owns
     * plus the AK8963 behind the MPU. An ACK elsewhere is only a hint. */
    for (uint8_t addr = 0x03; addr <= 0x77; addr++) {
        if (addr == MPU9250_ADDR || addr == 0x0C || addr == QT2120_ADDR) {
            continue;
        }
        if (i2c_master_probe(s_bus, addr, 10) != ESP_OK) {
            continue;
        }
        const char *hint = hint_for(addr);
        if (hint != NULL) {
            ESP_LOGI(TAG, "bus 0x%02X ack, hint: %s", addr, hint);
        } else {
            ESP_LOGI(TAG, "bus 0x%02X ack, no listed part", addr);
        }
    }
}

static void probe_mpu(void)
{
    s_mpu_ok = false;
    if (i2c_master_probe(s_bus, MPU9250_ADDR, 20) != ESP_OK) {
        ESP_LOGW(TAG, "MPU9250 not on the bus");
        return;
    }
    if (add_device(MPU9250_ADDR, &s_mpu) != ESP_OK) {
        ESP_LOGE(TAG, "MPU9250 device add failed");
        return;
    }

    uint8_t who = 0;
    if (read_regs(s_mpu, MPU9250_WHO_AM_I, &who, 1) != ESP_OK || who != MPU9250_WHO_VALUE) {
        ESP_LOGW(TAG, "MPU9250 WHO_AM_I 0x%02X, expected 0x%02X", who, MPU9250_WHO_VALUE);
        return;
    }

    if (write_reg(s_mpu, MPU9250_PWR_MGMT, 0x00) != ESP_OK) {
        ESP_LOGW(TAG, "MPU9250 wake failed");
        return;
    }
    vTaskDelay(pdMS_TO_TICKS(50));
    if (write_reg(s_mpu, MPU9250_USER_CTRL, 0x00) != ESP_OK ||
        write_reg(s_mpu, MPU9250_INT_PIN, 0x02) != ESP_OK ||
        write_reg(s_mpu, MPU9250_GYRO_CFG, 0x00) != ESP_OK ||
        write_reg(s_mpu, MPU9250_ACCEL_CFG, 0x00) != ESP_OK) {
        ESP_LOGW(TAG, "MPU9250 config failed");
        return;
    }
    s_mpu_ok = true;
    ESP_LOGI(TAG, "MPU9250 ready, WHO_AM_I 0x%02X", who);
}

static void probe_touch(void)
{
    s_touch_ok = false;
    if (i2c_master_probe(s_bus, QT2120_ADDR, 20) != ESP_OK) {
        ESP_LOGW(TAG, "QT2120 not on the bus");
        return;
    }
    if (add_device(QT2120_ADDR, &s_touch) != ESP_OK) {
        ESP_LOGE(TAG, "QT2120 device add failed");
        return;
    }

    uint8_t id = 0;
    if (read_regs(s_touch, QT2120_CHIP_ID, &id, 1) != ESP_OK || id != QT2120_CHIP_VALUE) {
        ESP_LOGW(TAG, "QT2120 chip id 0x%02X, expected 0x%02X", id, QT2120_CHIP_VALUE);
        return;
    }
    if (write_reg(s_touch, QT2120_DI, QT2120_DI_VALUE) != ESP_OK) {
        ESP_LOGW(TAG, "QT2120 integrator write failed");
        return;
    }
    for (int key = 0; key < QT2120_KEYS; key++) {
        if (write_reg(s_touch, (uint8_t)(QT2120_DTHR0 + key), QT2120_DTHR) != ESP_OK) {
            ESP_LOGW(TAG, "QT2120 threshold write failed");
            return;
        }
    }
    if (write_reg(s_touch, QT2120_CALIBRATE, 1) != ESP_OK) {
        ESP_LOGW(TAG, "QT2120 calibrate failed");
        return;
    }
    s_touch_ok = true;
    ESP_LOGI(TAG, "QT2120 ready, chip id 0x%02X, threshold %u, integrator %u",
             id, QT2120_DTHR, QT2120_DI_VALUE);
}

static void probe_ir(void)
{
    s_ir_ok = false;
    if (i2c_master_probe(s_bus, GP2Y0E03_ADDR, 20) != ESP_OK) {
        ESP_LOGW(TAG, "GP2Y0E03 not on the bus");
        return;
    }
    if (add_device(GP2Y0E03_ADDR, &s_ir) != ESP_OK) {
        ESP_LOGE(TAG, "GP2Y0E03 device add failed");
        return;
    }
    uint8_t shift = 0;
    if (read_regs(s_ir, GP2Y_SHIFT, &shift, 1) != ESP_OK) {
        ESP_LOGW(TAG, "GP2Y0E03 shift register unreadable");
        return;
    }
    s_ir_ok = true;
    ESP_LOGI(TAG, "GP2Y0E03 ready, shift %u", (unsigned)(shift & 0x07));
}

esp_err_t sirena_sensors_init(const sirena_sensors_config_t *config)
{
    ESP_RETURN_ON_FALSE(config != NULL, ESP_ERR_INVALID_ARG, TAG, "no config");
    ESP_RETURN_ON_FALSE(config->scl_hz > 0, ESP_ERR_INVALID_ARG, TAG, "clock is 0");
    if (s_bus != NULL) {
        return ESP_OK;
    }

    i2c_master_bus_config_t bus = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = config->sda_gpio,
        .scl_io_num = config->scl_gpio,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    esp_err_t err = i2c_new_master_bus(&bus, &s_bus);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "I2C bus failed: %s", esp_err_to_name(err));
        return err;
    }
    s_scl_hz = config->scl_hz;
    ESP_LOGI(TAG, "I2C SDA %d SCL %d, %lu Hz", config->sda_gpio, config->scl_gpio,
             (unsigned long)config->scl_hz);
    return ESP_OK;
}

i2c_master_bus_handle_t sirena_sensors_bus(void)
{
    return s_bus;
}

esp_err_t sirena_sensors_probe(void)
{
    ESP_RETURN_ON_FALSE(s_bus != NULL, ESP_ERR_INVALID_STATE, TAG, "bus not open");
    scan_bus();
    probe_mpu();
    probe_touch();
    probe_ir();
    return ESP_OK;
}

esp_err_t sirena_sensors_read(sirena_sensors_reading_t *out)
{
    ESP_RETURN_ON_FALSE(out != NULL, ESP_ERR_INVALID_ARG, TAG, "no output");
    ESP_RETURN_ON_FALSE(s_bus != NULL, ESP_ERR_INVALID_STATE, TAG, "bus not open");
    memset(out, 0, sizeof(*out));

    if (s_mpu_ok) {
        uint8_t raw[14];
        if (read_regs(s_mpu, MPU9250_ACCEL_OUT, raw, sizeof(raw)) == ESP_OK) {
            out->imu_ok = true;
            out->accel_g[0] = be_i16(&raw[0]) / ACCEL_LSB_PER_G;
            out->accel_g[1] = be_i16(&raw[2]) / ACCEL_LSB_PER_G;
            out->accel_g[2] = be_i16(&raw[4]) / ACCEL_LSB_PER_G;
            out->temp_c = (be_i16(&raw[6]) / 333.87f) + 21.0f;
            out->gyro_dps[0] = be_i16(&raw[8]) / GYRO_LSB_PER_DPS;
            out->gyro_dps[1] = be_i16(&raw[10]) / GYRO_LSB_PER_DPS;
            out->gyro_dps[2] = be_i16(&raw[12]) / GYRO_LSB_PER_DPS;
        }
    }

    if (s_touch_ok) {
        uint8_t raw[3];
        if (read_regs(s_touch, QT2120_DETECT, raw, sizeof(raw)) == ESP_OK) {
            out->touch_ok = true;
            /* Second byte is keys 0–7, third byte is keys 8–11. */
            out->touch_keys = (uint16_t)raw[1] | (uint16_t)((raw[2] & 0x0F) << 8);
        }
    }

    if (s_ir_ok) {
        uint8_t shift = 0;
        uint8_t raw[2];
        if (read_regs(s_ir, GP2Y_SHIFT, &shift, 1) == ESP_OK &&
            read_regs(s_ir, GP2Y_DISTANCE, raw, sizeof(raw)) == ESP_OK) {
            uint16_t code = ((uint16_t)raw[0] << 4) | (raw[1] >> 4);
            shift &= 0x07;
            float cm = (code / 16.0f) / (float)(1u << shift);
            out->ir_ok = true;
            out->distance_cm = cm;
            out->ir_in_range = cm > 0.0f && cm < GP2Y_OUT_OF_RANGE_CM;
        }
    }
    return ESP_OK;
}
