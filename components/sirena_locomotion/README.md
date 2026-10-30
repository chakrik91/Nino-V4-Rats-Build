# `sirena_locomotion`

The motion player: holds the robot's body description (servo IDs, Neutral pose, named motions) and plays stand, poses and looping gaits on the servo bus, with a speed setting.

- **Runs on:** HP1.
- **Shared:** the same component is on every robot branch. It is advised to keep it identical; shared changes are synced across robots.
- **State:** placeholder, no code yet (only the build entry).

## Files

| File | Role |
| --- | --- |
| `CMakeLists.txt` | Build entry |

## Rule

Every target passes the safety filter; a motion that is not renewed stops.
