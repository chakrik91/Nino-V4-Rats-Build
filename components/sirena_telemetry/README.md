# `sirena_telemetry`

A lock-free ring buffer HP1 writes samples into without waiting, drained and logged on HP0.

- **Runs on:** HP1 writes, HP0 drains.
- **Shared:** the same component is on every robot branch. It is advised to keep it identical; shared changes are synced across robots.
- **State:** placeholder, no code yet (only the build entry).

## Files

| File | Role |
| --- | --- |
| `CMakeLists.txt` | Build entry |

## Rule

HP1 must never block on it; drop samples rather than wait.
