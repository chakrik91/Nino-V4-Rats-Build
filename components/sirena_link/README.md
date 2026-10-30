# `sirena_link`

The control channel apps, Studio and the terminal tool use: one JSON command in, one JSON reply out, unlocked with the per-boot key from BLE Status. It turns requests into commands for the motion side.

- **Runs on:** HP0.
- **Shared:** the same component is on every robot branch. It is advised to keep it identical; shared changes are synced across robots.
- **State:** placeholder, no code yet (only the build entry).

## Files

| File | Role |
| --- | --- |
| `CMakeLists.txt` | Build entry |

## Rule

Anything that keeps the robot moving must be renewed (walk stops after 1 s without one). Network commands are never accepted over Wi-Fi.
