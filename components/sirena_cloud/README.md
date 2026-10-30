# `sirena_cloud`

The outgoing connection to the cloud relay, and over-the-air firmware updates.

- **Runs on:** HP0.
- **Shared:** the same component is on every robot branch. It is advised to keep it identical; shared changes are synced across robots.
- **State:** placeholder, no code yet (only the build entry).

## Files

| File | Role |
| --- | --- |
| `CMakeLists.txt` | Build entry |

## Rule

The robot connects out; nothing connects in. Install updates only while idle, and only signed images.
