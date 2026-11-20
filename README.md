# Nino: humanoid biped firmware

Nino V3, the humanoid biped. The plan is RL walking and balance, with the proven LS6 gait kept as the fail-safe.

**State (13 November 2026): board boot, speaker, I2C sensors, and the neutral servo pose.**
`main` brings the board up. `nino_behaviours` plays the boot clip, then
`sirena_dxl` pings the AX-18 and MX-28 servos and plays `txt/v3 neutral.txt`.
Hello follows that pose. Touch and obstacle clips follow from the QT2120 and
GP2Y0E03. Wi-Fi and the gait are still to come.

## Getting it to build

1. Check out this branch in its own folder:

   ```bash
   git worktree add firmware-nino Nino
   ```

2. Bring in the shared core from `services` by cherry-picking its commits
   (`git cherry-pick <first>^..<last>`). That gives this branch:
   - `sirena_net`: Wi-Fi and BLE setup
   - `sirena_profile`: robot type and identity
   - the boot code and the development console

   `services` started from `Nino`, so its commits touch `nino_behaviours`. On this branch that is the robot's own component, so keep it.
3. For the servos, also take from `Perro`:
   - `sirena_dxl`: servo bus over a U2D2
   - `sirena_locomotion`: motion player
   - `sirena_link`: app control over Wi-Fi
   - the `sirena_robot_start()` hook in `main/main.c`
4. Set the robot type in `sdkconfig.defaults`:

   ```
   CONFIG_SIRENA_ROBOT_NINO=y
   ```

5. Put this robot's own code in `nino_behaviours` and provide `sirena_robot_start()` there,
   the way `perro_gaits` does on `Perro`.
6. Build and flash:

   ```powershell
   . C:\esp\esp-idf-v5.5.6\export.ps1
   $env:IDF_COMPONENT_CACHE_PATH = 'C:\esp\cmcache'
   $env:ESP_IDF_VERSION = '5.5'
   idf.py set-target esp32p4
   idf.py build
   idf.py -p COM6 flash monitor
   ```

7. Give the board its identity, using the shared registry on `services`:

   ```bash
   python tools/provision.py --port COM6 --type Nino --stage rd --hw-rev P4-v1.3 \
       --registry ../firmware-services/registry/robots.csv
   ```

   The board then appears in the Sirena One app as `Sirena-Nino-R0001`
   (the next free number).

## First job on this branch

Bring in the shared core, then port the stand, sit and get-up moves and the LS6 walk as the fail-safe gait. Use the failsafe review as the checklist for battery, fall and obstacle handling.

## Components

| Component | Where it comes from | Role |
| --- | --- | --- |
| `sirena_net` | `services` | Wi-Fi and BLE setup |
| `sirena_profile` | `services` | Robot type and identity |
| `sirena_dxl` | `Perro` | Servo bus: Dynamixel servos (20 joints on Nino V3) |
| `sirena_link` | `Perro` | App control over Wi-Fi |
| `sirena_locomotion` | `Perro` | Motion player |
| `sirena_policy` | Placeholder | RL policy runner |
| `nino_behaviours` | This branch | Speaker clips and sensor reactions |
| `sirena_sensors` | This branch | MPU9250, QT2120 and GP2Y0E03 on one I2C bus |
| `sirena_safety`, `sirena_control`, `sirena_behaviour`, `sirena_telemetry`, `sirena_cloud` | Placeholders | Later phases |

## Rules

- **Shared components stay the same on every robot branch.** Fix them on
  `services` (or on `Perro`, for the servo and motion parts), then carry the fix
  to this branch. Don't change them only here.
- **The robot owns safety.** Anything the app or Studio can start must stop on
  its own if the app goes quiet, the way Perro's walk does.
- **Robot names and PINs** come from the provisioning tool and the shared
  registry. Never hard-code them.

## Which core runs what

The ESP32-P4 has three processors:

- **HP0:** connectivity, apps and behaviour.
- **HP1:** the real-time control loop, at 200 Hz on Nino.
- **LP:** the independent safety program.

Put each piece of code on its core:

| Folder | Core | What runs there |
| --- | --- | --- |
| `main/` | HP0 | Start-up and the development console |
| `components/sirena_net/` | HP0 | Wi-Fi and BLE setup |
| `components/sirena_profile/` | HP0 (at boot) | Robot type, serial and PIN; read once, then read-only |
| `components/sirena_link/` | HP0 | App control; turns requests into commands for HP1 |
| `components/sirena_cloud/` | HP0 | Cloud relay and OTA |
| `components/sirena_behaviour/` | HP0 | Behaviour manager and command queue |
| `components/sirena_telemetry/` | HP1 writes · HP0 drains | Lock-free ring buffer from HP1, logging on HP0 |
| `components/sirena_sensors/` | Split | IMU on HP1 (SPI); touch, ToF, IR, power on HP0 (I²C) |
| `components/sirena_control/` | HP1 | Fixed-rate control loop on a hardware timer |
| `components/sirena_locomotion/` | HP1 | Motion player and locomotion supervisor |
| `components/sirena_policy/` | HP1 | RL policy inside the control loop |
| `components/sirena_safety/` | HP1 · LP | Safety filter on HP1; heartbeat and e-stop to LP |
| `components/sirena_dxl/` | HP1 | Servo bus drivers |
| `lp_core/` | LP | Heartbeat watchdog, battery, e-stop latch, servo relay |
| `policy/` | Data for HP1 | RL policy weights |
| `profile/` | Data, read on HP0 | Joint offsets, limits, directions |
| `tools/, test/, docs/` | None | PC scripts, tests, documentation |
| `components/nino_behaviours/` | HP0 → HP1 | Behaviours decided on HP0; their motion data played on HP1 |

The full design, with rates, priorities, memory and how the cores talk to each
other, is in `docs/code-architecture.md` on `main`. Today's tasks aren't pinned
to a core yet; that doc lists the gaps.

## Docs

On this branch: [docs/sirena-link.md](docs/sirena-link.md): the shared network, Sirena Link
control, TLS media and the motion task from firmware 0.9, with hardware results.

On `main`, in `docs/`:

- `Nino System Atlas (Nino).html`: today's LS6 system: components, threads, ports, commands, issues.
- `Nino Biped Blueprint (Nino).html`: target biped architecture.
- `Nino on ESP32-P4 Plan (Nino).html`: wiring, RL walking with fail-safe, phases.
- `Nino Failsafe Review (Nino).html`: what the LS6 robot service does for low battery, falls, balance, obstacles and touch, and the gaps to fix here.

On `services` and `Perro`, in `docs/`:

- `connection-protocol.md`: the BLE setup protocol.
- `robot-identity.md`: serial numbers and provisioning.
- `perro-locomotion.md` (`Perro` only): the motion player and app control this
  branch reuses.
