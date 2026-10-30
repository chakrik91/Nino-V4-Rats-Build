# `sirena_control`

The fixed-rate control loop, driven by a hardware timer (100 Hz on Perro).

- **Runs on:** HP1.
- **Shared:** the same component is on every robot branch. It is advised to keep it identical; shared changes are synced across robots.
- **State:** placeholder, no code yet (only the build entry).

## Files

| File | Role |
| --- | --- |
| `CMakeLists.txt` | Build entry |

## Rule

Real-time: no Wi-Fi, BLE, sockets, file system, allocation, PSRAM or heavy logging in the loop; read commands with zero timeout.
