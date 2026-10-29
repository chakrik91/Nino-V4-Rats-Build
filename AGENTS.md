# Guide for AI coding assistants: `Nino` branch

This branch is the ESP-IDF firmware for Nino on the ESP32-P4. Read this
before changing code.

## Where code goes

| Folder | Core | What runs there |
| --- | --- | --- |
| `main/` | HP0 | Start-up and the development console |
| `components/sirena_net/` | HP0 | Wi-Fi and BLE setup |
| `components/sirena_profile/` | HP0 (at boot) | Robot type, serial and PIN; read once, then read-only |
| `components/sirena_link/` | HP0 | App control; turns requests into commands for HP1 |
| `components/sirena_cloud/` | HP0 | Cloud relay and OTA |
| `components/sirena_behaviour/` | HP0 | Behaviour manager and command queue |
| `components/sirena_telemetry/` | HP1 writes · HP0 drains | Lock-free ring buffer from HP1, logging on HP0 |
| `components/sirena_sensors/` | Split | IMU on HP1 (SPI); touch, ToF, IR, power on HP0 (I²C) |
| `components/sirena_control/` | HP1 | Fixed-rate control loop on a hardware timer |
| `components/sirena_locomotion/` | HP1 | Motion player and locomotion supervisor |
| `components/sirena_policy/` | HP1 | RL policy inside the control loop |
| `components/sirena_safety/` | HP1 · LP | Safety filter on HP1; heartbeat and e-stop to LP |
| `components/sirena_dxl/` | HP1 | Servo bus drivers |
| `lp_core/` | LP | Heartbeat watchdog, battery, e-stop latch, servo relay |
| `policy/` | Data for HP1 | RL policy weights |
| `profile/` | Data, read on HP0 | Joint offsets, limits, directions |
| `tools/, test/, docs/` | None | PC scripts, tests, documentation |
| `components/nino_behaviours/` | HP0 → HP1 | Behaviours decided on HP0; their motion data played on HP1 |

The control loop runs at 200 Hz on this robot.

## Core rules

- **HP1 is real-time.**
  - No Wi-Fi, BLE, sockets, SD, file system, allocation, PSRAM or heavy logging
    in the loop.
  - Never wait on HP0; read commands with zero timeout.
  - Pin tasks with `xTaskCreatePinnedToCore(..., 1)` and drive the loop from a
    hardware timer.
- **HP0 does everything else.**
  - Pin tasks with `xTaskCreatePinnedToCore(..., 0)`.
  - Never drive servos directly; send a command to HP1.
  - The I²C bus belongs to one HP0 task.
- **LP is the independent safety program.**
  - Keep it small, and don't depend on either HP core.
  - Use LP-capable pins for the e-stop and the servo relay.
- **Safety:**
  - Every target passes the safety filter.
  - Anything the app can start must stop by itself if the app goes quiet.

## Repository rules

- Work only on this branch. Keep the common `sirena_*` components the same as on
  the other robot branches; the maintainer carries shared changes across.
- **Never hard-code robot names, serials or PINs.** They come from the
  `sirena_id` partition, written by `tools/provision.py`.
- **Never move or resize the `sirena_id` partition** in `partitions.csv`.
- **Leave ESP-Hosted at 2.13.0 and Wi-Fi Remote at 1.6.5.** They match the C6's
  factory firmware.
- **The dev kits are ESP32-P4 chip revision v1.3;** keep the two `REV` lines in
  `sdkconfig.defaults` unless building for v3.
- **Raise `PROJECT_VER` in `CMakeLists.txt`** when adding a feature.
- **Write hardware test results** in `docs/` with the date.
- **Call the app protocol the "Sirena Link protocol"** (port 7777) and the
  service on port 1800 "discovery".

## Build

```powershell
. C:\esp\esp-idf-v5.5.6\export.ps1
$env:IDF_COMPONENT_CACHE_PATH = 'C:\esp\cmcache'
$env:ESP_IDF_VERSION = '5.5'
idf.py build
```

## More

- `README.md`: how to build, flash and use this branch.
- `docs/code-architecture.md` on `main`: the full core design.
