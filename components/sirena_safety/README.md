# `sirena_safety`

The safety filter on HP1 (limits, rates) and the heartbeat and e-stop link to the LP core.

- **Runs on:** HP1, LP.
- **Shared:** the same component is on every robot branch. It is advised to keep it identical; shared changes are synced across robots.
- **State:** placeholder, no code yet (only the build entry).

## Files

| File | Role |
| --- | --- |
| `CMakeLists.txt` | Build entry |

## Rule

Must work even when HP0 has stopped.
