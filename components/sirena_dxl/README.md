# `sirena_dxl`

The Dynamixel servo bus (Protocol 1.0, AX-12A) through a U2D2 adapter on the board's USB host port: reads, writes and sync writes.

- **Runs on:** HP1.
- **Shared:** the same component is on every robot branch. It is advised to keep it identical; shared changes are synced across robots.
- **State:** placeholder, no code yet (only the build entry).

## Files

| File | Role |
| --- | --- |
| `CMakeLists.txt` | Build entry |

## Rule

Only the motion player drives servos; other code sends it commands.
