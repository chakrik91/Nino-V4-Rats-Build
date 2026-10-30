# `sirena_profile`

The robot's identity, read once from the `sirena_id` partition: type, serial (`R0001` R&D, `P0001` production), hardware revision and pairing PIN.

- **Runs on:** HP0, at boot.
- **Shared:** the same component is on every robot branch. It is advised to keep it identical; shared changes are synced across robots.
- **State:** placeholder, no code yet (only the build entry).

## Files

| File | Role |
| --- | --- |
| `CMakeLists.txt` | Build entry |

## Rule

Never hard-code names, serials or PINs; `tools/provision.py` writes them. Never move or resize the `sirena_id` partition.
