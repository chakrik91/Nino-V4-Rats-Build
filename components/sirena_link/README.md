# `sirena_link`

The control channel apps, Studio and the terminal tool use: one JSON command in, one JSON reply out, unlocked with the per-boot key from BLE Status. It turns requests into commands for the motion side.

- **Runs on:** HP0.
- **Shared:** the same component is on every robot branch. It is advised to keep it identical; shared changes are synced across robots.
- **State:** working code.

## `include/sirena_link.h`

Wi-Fi control channel for the app. Interim: a small JSON protocol on TCP SIRENA_NET_CONTROL_PORT until the Sirena Link protocol lands on port 7777.

| Function | What it does |
| --- | --- |
| `esp_err_t sirena_link_start(void)` | Starts the listener task. |

## Files

| File | Role |
| --- | --- |
| `CMakeLists.txt` | Build entry |
| `include/sirena_link.h` | Public header |
| `src/control.c` | Code |

## Depends on

- Components: `json`, `log`, `lwip`, `sirena_locomotion`, `sirena_net`

## Rule

Anything that keeps the robot moving must be renewed (walk stops after 1 s without one). Network commands are never accepted over Wi-Fi.
