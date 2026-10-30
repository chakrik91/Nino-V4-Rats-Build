# `sirena_sensors`

Sensors: the IMU on HP1 over SPI; touch, ToF, IR and power on HP0 over I2C.

- **Runs on:** Split.
- **Shared:** the same component is on every robot branch. It is advised to keep it identical; shared changes are synced across robots.
- **State:** placeholder, no code yet (only the build entry).

## Files

| File | Role |
| --- | --- |
| `CMakeLists.txt` | Build entry |

## Rule

The I2C bus belongs to one HP0 task.
