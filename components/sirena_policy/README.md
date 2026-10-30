# `sirena_policy`

Runs the RL walking policy inside the control loop, using weights from `policy/`.

- **Runs on:** HP1.
- **Shared:** the same component is on every robot branch. It is advised to keep it identical; shared changes are synced across robots.
- **State:** placeholder, no code yet (only the build entry).

## Files

| File | Role |
| --- | --- |
| `CMakeLists.txt` | Build entry |

## Rule

Fixed-time inference only; the safety filter checks every output.
