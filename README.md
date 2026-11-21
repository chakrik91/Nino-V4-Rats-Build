# Nino: humanoid biped firmware

Nino V4 on the ESP32-P4. Firmware **0.8.33** (21 November 2026). The board boots, joins a saved Wi-Fi network, plays speech and gestures, and talks to the voice server. RL walking is still later; `walk front` is the scripted gait.

## What this image does

Bring-up on HP0 starts the I2C bus (ES8311, QT2120, GP2Y0E03, IMX219), the USB ReSpeaker, and the servo bus. It plays `booting_upv3.mp3`, pings the AX-18 and MX-28 servos, and moves to `txt/v3 neutral.txt`. `hello_therev3.mp3` plays once, after the station has an IP. A new touch plays `donttouch.mp3`. The obstacle clip plays only while `walk front` is in its gait and the IR distance is within 15 cm.

A saved station SSID is joined on every boot. If that join is still unfinished after 20 seconds, it is tried again. `wifi disconnect` holds the radio off until the next `wifi connect` or a reboot. The SoftAP is `ESP32_P4_CAM` / `12345678`.

Wake is "Ok Nino" on the codec microphone. The spoken query is the USB 4-mic (Seeed ReSpeaker `2886:0018`). That playback jack has no mute or volume control, so the level is applied in software (default 80%). The codec I2S channels stay off until the speaker opens them, so a later sample-rate change does not disable a channel that is already stopped.

Voice uses two plain `ws://` sockets on port 8000. Speech goes to `/voice-query`. Camera JPEG, playback, and other commands go to `/ws/device`, and JPEG is sent only while a voice session is open. A fresh board is remote and opens `ws://106.51.70.71:8000/voice-query` from `CONFIG_NINO_REMOTE_HOST` without `voice connect`. `voice connect` stores a local URL and leaves it unused until `voice mode local`. Erasing the flash returns the board to remote. LAN discovery (UDP 1900) writes the local URL only in local mode.

The serial console plays named poses. The pose buffer holds 64 frames, which covers `arm snake` (51) and `arm ripple` (35).

An ST7735 SPI TFT (128×160) shows the idle blink at boot. Wiring: VCC 3.3 V, GND GND, CS GPIO 26, RESET GPIO 4, A0 GPIO 21, SDA GPIO 22, SCK GPIO 23, LED GPIO 5 (held high; 3.3 V also works). GPIO 20 stays the battery ADC.

## Serial console

```text
wifi status
wifi connect "ssid" ["password"]
wifi mode ap|sta|both
wifi disconnect
wifi setup
voice status
voice connect <IPv4> [port]
voice mode local|remote
voice start
device id
batt
adc
adc log
adc stop
imu
imu log
imu stop
speaker volume <0-100>
```

`batt` and `adc` sample GPIO 20 (ADC1 channel 4, 12 dB) for one 16.8 V 4S pack. The divider is pack → 22 kΩ → GPIO 20 → 3.3 kΩ → 3.3 kΩ → ground, so pack = pin × (22k + 6.6k) / 6.6k. Sixteen samples are averaged; a raw spread of 120 or more is treated as a floating pin. Remaining percent is 16.8 V = 100%, 15.2 V = 80%, 13.87 V = 25%, 13.33 V = 10%, 12.0 V = 0%. From 13.33 V down to 12.5 V the monitor plays `battery.mp3` every 1 min. At 12.5 V it plays that clip then `poses/stand_to_sit.txt`. At 12.0 V and below it plays the clip then `txt/v3 sit sleep.txt`. ADC and those clips are skipped while a pose, walk, or speaker clip is running. A reading near 0 V, jumpy, or outside 10.7–17.6 V is “no pack”. `adc log` repeats the reading every second. The control socket answers `battery` with `battery_status`.

`imu` prints the last MPU9250 sample as roll, pitch, and yaw in degrees (tilt from the accelerometer, yaw from gyro Z). `imu log` / `imu stop` repeat that line every second. Yaw drifts; there is no magnetometer fusion yet. If accelerometer |roll| ≥ 70° or |pitch| ≥ 89°, the body plays `oops_getup.mp3` then `poses/forward_getup.txt` once. It does not start again while a pose plays, and it does not retry until gravity tilt is below those limits for several samples (the fused pose is ignored for this, because it freezes during the getup).

`voice connect` takes a bare IPv4 address, not quotes. `wifi connect` accepts quotes so the SSID and password can contain spaces. Action names: `arm ripple`, `arm snake`, `both arms wave`, `bow`, `clap`, `clap_sim`, `conduct`, `flex`, `flying kiss`, `forward getup`, `genact 3`, `hands on hips`, `intentional fall`, `look around`, `neutral`, `sit sleep`, `squat`, `stand to sit`, `think`, `walk front`. `stop` ends `walk front` and returns to neutral. `Ok Nino` or `voice start` opens a conversation.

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

## Still open

Stand, sit, get-up, and `walk front` are on the serial console. The RL gait, and the fail-safe review items for battery, fall, and balance, are not in this image yet. The IR obstacle stop during `walk front` is in place.

## Components

| Component | Where it comes from | Role |
| --- | --- | --- |
| `sirena_net` | `services` | Wi-Fi and BLE setup |
| `sirena_profile` | `services` | Robot type and identity |
| `sirena_dxl` | `Perro` | Servo bus: Dynamixel servos (20 joints on Nino V3) |
| `sirena_link` | `Perro` | App control over Wi-Fi |
| `sirena_locomotion` | `Perro` | Motion player |
| `sirena_policy` | Placeholder | RL policy runner |
| `nino_behaviours` | This branch | Speaker, USB mic, voice, camera session, Wi-Fi console, and poses |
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

In this tree, `docs/server-connect.md` is the voice-server path, `docs/IMX219-200.md` is the camera, and `docs/AUDIO_STREAMING_FLOW.md` is the audio path. The remote host in the firmware is `106.51.70.71`; `docs/server-connect.md` still says that host is unset.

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
