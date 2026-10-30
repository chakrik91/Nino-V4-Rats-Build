# `components/`

ESP-IDF components for Nino's firmware. Each folder is one component with
its own `CMakeLists.txt`; public headers sit in `include/`, code in `src/`.

| Component | What it does | Core | Shared or robot | State |
| --- | --- | --- | --- | --- |
| `nino_behaviours/` | Nino's behaviours | HP0 | Nino | Placeholder |
| `sirena_behaviour/` | Behaviour manager and command queue | HP0 | Shared | Placeholder |
| `sirena_cloud/` | Cloud relay connection and OTA updates | HP0 | Shared | Placeholder |
| `sirena_control/` | Fixed-rate control loop on a hardware timer | HP1 | Shared | Placeholder |
| `sirena_dxl/` | Dynamixel servo bus (Protocol 1.0) through a U2D2 on the USB host port | HP1 | Shared | Placeholder |
| `sirena_link/` | Control channel for apps, Studio and the terminal tool (Wi-Fi and the USB console); turns requests into commands | HP0 | Shared | Placeholder |
| `sirena_locomotion/` | Keyframe motion player: stand, poses, gaits, speed | HP1 | Shared | Placeholder |
| `sirena_policy/` | Runs the RL walking policy inside the control loop | HP1 | Shared | Placeholder |
| `sirena_profile/` | Robot identity from the `sirena_id` partition: type, serial, hardware revision, PIN | HP0, at boot | Shared | Placeholder |
| `sirena_safety/` | Safety filter on HP1; heartbeat and e-stop to LP | HP1, LP | Shared | Placeholder |
| `sirena_sensors/` | IMU on HP1 (SPI); touch, ToF, IR and power on HP0 (I2C) | Split | Shared | Placeholder |
| `sirena_telemetry/` | Lock-free ring buffer from HP1; logging on HP0 | HP1 writes, HP0 drains | Shared | Placeholder |

- **Shared** components (`sirena_*`) are the same on every robot branch. It is
  advised to keep them identical here; shared changes are synced across robots.
- **Placeholder** means the folder and build entry exist but there is no code yet.
- A robot's own component starts its body by overriding the weak
  `sirena_robot_start()` in `main/` and must be registered with `WHOLE_ARCHIVE`.
- The command format every robot answers is in `docs/robot-endpoints.md` on `main`.
