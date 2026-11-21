# Sensor integration

All sensors share one I2C bus on ESP32-P4.

| Signal | GPIO | Notes |
| --- | --- | --- |
| SDA | GPIO 7 | internal pull-up enabled |
| SCL | GPIO 8 | internal pull-up enabled |
| Clock | 100 kHz | 7-bit addresses |
| Read period | 300 ms | MPU9250, QT2120, and GP2Y0E03 |

## Sensors

| Sensor | I2C address | Chip ID | What it provides |
| --- | --- | --- | --- |
| MPU9250 | `0x68` | WHO_AM_I `0x71` (reg `0x75`) | Accelerometer (g), gyroscope (°/s), roll/pitch from tilt, yaw from gyro Z, die temperature (°C) |
| QT2120 | `0x1C` | chip ID `0x3E` (reg `0x00`) | Capacitive touch, keys 0–11 |
| GP2Y0E03 | `0x40` | — | IR distance (cm). Shift factor from register `0x35` |

## Registers used

**MPU9250** (`0x68`)

| Register | Address | Use |
| --- | --- | --- |
| GYRO_CONFIG | `0x1B` | ±250 °/s |
| ACCEL_CONFIG | `0x1C` | ±2 g |
| INT_PIN_CFG | `0x37` | `0x02` I2C bypass |
| ACCEL_XOUT_H | `0x3B` | 14-byte burst: accel, temperature, gyro |
| USER_CTRL | `0x6A` | I2C master off |
| PWR_MGMT_1 | `0x6B` | wake |
| WHO_AM_I | `0x75` | expect `0x71` |

**QT2120** (`0x1C`)

| Register | Address | Use |
| --- | --- | --- |
| CHIP_ID | `0x00` | expect `0x3E` |
| DETECTION_STATUS | `0x02` | 3 bytes; key bits are in the second and third bytes |

**GP2Y0E03** (`0x40`)

| Register | Address | Use |
| --- | --- | --- |
| SHIFT | `0x35` | distance scale, `1 << shift` |
| DISTANCE | `0x5E` | 12-bit distance code (`0x5E` is D[11:4], `0x5F` high nibble is D[3:0]) |

Distance in centimetres is `(code / 16) / (1 << shift)`. Readings at or above 50 cm are reported as out of range.

## Bus scan hints

Startup pings `0x03`–`0x77` once and skips `0x68`, `0x0C`, and `0x1C`. An ACK at one of these addresses is only a hint; the firmware does not drive these parts.

| Address | Hint |
| --- | --- |
| `0x13` | VCNL4010 proximity |
| `0x29` | VL53L0X distance |
| `0x33` | MLX90640 thermal |
| `0x39` | APDS-9960 gesture |
| `0x40` | GP2Y0E03 distance (this is the sensor that is read) |
| `0x5A` | MLX90614 temperature |
| `0x60` | VCNL4040 proximity |
| `0x69` | AMG8833 thermal |
