# `sirena_behaviour`

The behaviour manager: a command queue that decides what the robot does next and sends motion requests to HP1.

- **Runs on:** HP0.
- **Shared:** the same component is on every robot branch. It is advised to keep it identical; shared changes are synced across robots.
- **State:** placeholder, no code yet (only the build entry).

## Files

| File | Role |
| --- | --- |
| `CMakeLists.txt` | Build entry |

## Rule

Never drive servos from here; send commands to HP1.
