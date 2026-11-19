# `components/`

ESP-IDF components for Nino's firmware. Each folder is one component with
its own `CMakeLists.txt`; public headers sit in `include/`, code in `src/`.

| Component | What it does | Core | Shared or robot | State |
| --- | --- | --- | --- | --- |
| `nino_behaviours/` | Boot clip, neutral pose, hello, touch and obstacle clips | HP0 | Nino | In use |
| `sirena_behaviour/` | Behaviour manager and command queue | HP0 | Shared | Placeholder |
| `sirena_cloud/` | Cloud relay connection and OTA updates | HP0 | Shared | Placeholder |
| `sirena_control/` | Fixed-rate control loop on a hardware timer | HP1 | Shared | Placeholder |
| `sirena_dxl/` | Protocol 1.0 ping and goal writes through a U2D2 on the USB host port | HP1 | Shared | In use |
| `sirena_link/` | Control channel for apps, Studio and the terminal tool (Wi-Fi and the USB console); turns requests into commands | HP0 | Shared | Placeholder |
| `sirena_locomotion/` | Keyframe motion player: stand, poses, gaits, speed | HP1 | Shared | Placeholder |
| `sirena_policy/` | Runs the RL walking policy inside the control loop | HP1 | Shared | Placeholder |
| `sirena_profile/` | Robot identity from the `sirena_id` partition: type, serial, hardware revision, PIN | HP0, at boot | Shared | Placeholder |
| `sirena_safety/` | Safety filter on HP1; heartbeat and e-stop to LP | HP1, LP | Shared | Placeholder |
| `sirena_sensors/` | MPU9250, QT2120 and GP2Y0E03 on one I2C bus | HP0 | Shared | In use |
| `sirena_telemetry/` | Lock-free ring buffer from HP1; logging on HP0 | HP1 writes, HP0 drains | Shared | Placeholder |

- **Shared** components (`sirena_*`) are the same on every robot branch. It is
  advised to keep them identical here; shared changes are synced across robots.
- **Placeholder** means the folder and build entry exist but there is no code yet.
- A robot's own component starts its body by overriding the weak
  `sirena_robot_start()` in `main/` and must be registered with `WHOLE_ARCHIVE`.
- The command format every robot answers is in `docs/robot-endpoints.md` on `main`.
