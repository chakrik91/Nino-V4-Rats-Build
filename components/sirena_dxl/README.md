# `sirena_dxl`

Dynamixel Protocol 1.0 on the board's USB host port. A U2D2 (FTDI) is set to 222222 baud. Bring-up pings each servo, sets its angle limits, and writes a goal. Later actions write goals only. A gait sends every goal in one broadcast sync-write packet, which does not wait for a reply.

IDs 1–12 are MX-28 (goal 0–4095). IDs 13–20 are AX-18 (goal 0–1023).

- **Runs on:** HP1. The USB tasks are pinned to core 1. Other tasks only queue a pose.
- **Shared:** the same component is on every robot branch. It is advised to keep it identical; shared changes are synced across robots.
- **State:** ping and a single pose at boot. Sync writes and the motion player are still to come.

## Files

| File | Role |
| --- | --- |
| `src/sirena_dxl.c` | USB host, FTDI setup, Protocol 1.0 packets |
| `include/sirena_dxl.h` | `sirena_dxl_start()`, `sirena_dxl_ping_and_pose()` |

## Rule

Only this component talks to the servos. Callers pass goals; they do not build packets.
