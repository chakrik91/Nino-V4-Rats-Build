# `sirena_sensors`

I2C sensors. The caller passes the pins and clock and is the only task that uses the bus.

On this board, `sensor-integration.md` puts every sensor on one bus: SDA GPIO 7, SCL GPIO 8, 100 kHz, read every 300 ms.

| Chip | Address | What it provides |
| --- | --- | --- |
| MPU9250 | `0x68` | Acceleration (g), rotation (°/s), roll/pitch/yaw (deg), die temperature |
| QT2120 | `0x1C` | Capacitive keys 0–11 |
| GP2Y0E03 | `0x40` | IR distance (cm). 50 cm and beyond is out of range |

- **Runs on:** HP0, on the task that calls it.
- **Shared:** the same component is on every robot branch. It is advised to keep it identical; shared changes are synced across robots.

## Files

| File | Role |
| --- | --- |
| `include/sirena_sensors.h` | Bus init, probe, and one reading |
| `src/sirena_sensors.c` | Register map from `sensor-integration.md` |

## Rule

The I2C bus belongs to one HP0 task.
