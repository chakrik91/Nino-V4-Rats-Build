# Nino hardware test (PC + U2D2, MX-28 legs + AX-12A arms)

Plays the same action files as Gazebo on the real robot, straight from the PC
through a U2D2, as on Perro. No ROS node and no ESP32: `dynamixel_sdk` (from ROS
Jazzy), `pyserial` and `PyYAML` only.

- Action files: `../src/nino/config/actions/knee_{backward,forward}/{front,back,t_left,t_right,stance}.txt`
- Servo IDs, models, zero ticks, directions: `../src/nino/config/servo_map.yaml`
- Bus: 20 servos, protocol 1.0, **222222 baud** (as in the MATLAB `SCRIPTS_T3/TEST0.m`).
  `dynamixel_sdk` only accepts standard rates, so the script sets 222222 through
  pyserial directly; the U2D2's FT232H makes it exactly (12 MHz / 54).

```bash
cd ~/nino/hardware_test
python3 nino_hw.py check                      # ping 1-20, model/pos/volt/temp, offset from stance; no motion
python3 nino_hw.py read --watch               # live ticks + joint angles; no motion (calibration)
python3 nino_hw.py stance                     # neutral, then bend to knee_backward/stance.txt, hold
python3 nino_hw.py run --dry-run              # check the file + joint speeds; nothing sent
python3 nino_hw.py run                        # stance -> front x3 cycles -> stance, hold
python3 nino_hw.py run back --cycles 5
python3 nino_hw.py run t_left --cycle-period 1.5
python3 nino_hw.py --knee forward run front   # the knee_forward set
python3 nino_hw.py run --raw                  # send the stored packets as-is, one per row (20 ms)
python3 nino_hw.py relax                      # torque off (robot sags/falls)
python3 teleop_hw.py                          # keyboard teleop, see below
python3 neutral.py                            # legs straight (zero ticks), arms down, hold
python3 neutral.py --arms-out                 # full URDF zero pose (arms out level)
python3 joint_by_joint.py                     # legs to neutral, then one joint at a time to knee_forward stance
python3 leg_loop.py                           # left leg only: front cycle -> neutral, repeat until Ctrl+C
python3 leg_loop.py --leg both                # both legs: front cycle -> neutral, repeat
python3 roll_yaw_check.py                     # hip roll / ankle roll / hip yaw directions, one by one
```

`roll_yaw_check.py` (robot on a stand): legs straight, then IDs 9, 10, 1, 2,
11, 12 each turn 10 deg "outward" and back. Answer o (as described) or w
(opposite way); it then offers to fix the directions in servo_map.yaml (backup
kept). After a change, regenerate the walks (`ros2 run nino export_actions`,
then `colcon build`). A wrong roll direction makes every sideways weight shift
go the wrong way: the robot leans onto the foot it lifts, rocks hard and
steps in place.

Leg servo IDs on the robot go from the ankle up to the hip (odd = left,
even = right): 1-2 ankle roll, 3-4 ankle pitch, 5-6 knee, 7-8 hip pitch,
9-10 hip roll, 11-12 hip yaw. `--servos left` / `right` drives one leg only.

Common options (before the command): `--servos legs|all` (default **legs**:
only the 12 leg servos, IDs 1-12, are pinged, checked, powered and commanded;
arms and head may be unplugged), `--port /dev/ttyUSB0`, `--baud 222222`,
`--scan-baud` (try every MX/AX rate), `--knee backward|forward` (default
backward), `--rate 100`, `--servo-map FILE`, `-y` (skip the "yes" prompt).

## What `run` does

Two poses per knee set: `neutral.txt` = standing, legs straight (the same
pose as `neutral.py`), and `stance.txt` = the knee-bent pose the walks start
from. Every command goes neutral -> stance -> walk -> stance -> neutral.
The cycle period defaults to `actions/gait.yaml` (1.0 s now: the timing the
files were generated and Gazebo-tested with); `--cycle-period` overrides it.

The same sequence and timing as the Gazebo `action_player`:

1. Torque on where the servos are, min-jerk ease to `neutral.txt`
   (at least 2 s, slower if the robot is far from it: <= 0.5 rad/s), hold 1 s.
2. Bend down to `stance.txt` (1.5 s), hold 0.5 s, ease to row 1 (1 s).
3. Play the file for `--cycles` cycles: 50 rows evenly over `--cycle-period`
   (1.0 s, the value tested in Gazebo), linearly interpolated and sent at
   100 Hz. With `--raw` the 50 stored SYNC WRITE packets go out unchanged,
   one every 20 ms (legs only: the same rows, re-packed for IDs 1-12).
4. Ease back to the stance (1 s), hold 0.5 s, straighten up to neutral
   (1.5 s) and hold. Torque stays on.

No IMU correction here: the PC has no IMU. It plays the files open loop (as
Gazebo with `heading_gain:=0`). The heading correction runs on the ESP32
(`~/esp32_p4/nino_walk`).

## Keyboard teleop

```bash
python3 teleop_hw.py                       # knee_backward, 1.0 s per cycle
python3 teleop_hw.py --knee forward --cycle-period 1.5
```

| Key | |
|---|---|
| `w` / `s` | walk front / back |
| `a` / `d` | turn left / right on the spot |
| space / `x` | stop: finish the cycle, ease to the stance |
| `k` | switch knee set (backward <-> forward), in the stance |
| `+` / `-` | cycle period +-0.1 s, in the stance |
| `p` | status |
| `q` | stop, ease to the stance, quit (torque stays on) |
| Ctrl+C | stop sending at once; servos hold their last position |

Same keys as the Gazebo `teleop_keys` and the ESP32 firmware. A walk loops
until another key; a change takes effect at the end of the running cycle (1 s
ease to the next file's row 1, 1 s back to the stance), as in Gazebo.

## Safety

- Every moving command first prints the servo table, and refuses to move unless
  every servo in use (12 legs, or 20 with `--servos all`) answers with the model in `servo_map.yaml` (MX-28 = 29,
  AX-12A = 12), no error flags, >= 9.5 V and <= 65 C. Then it asks for `yes`.
- One servo's voltage and temperature is read after every cycle (a different
  servo each time). Out of limits: `run` stops (servos hold), teleop eases to
  the stance.
- `run` prints the fastest joint speed against the servo's no-load speed. At
  1.0 s per cycle the front walk's `l_hip_pitch` needs 4.8 rad/s, 83 % of an
  MX-28 at 12 V, so on the robot the legs may lag the files a little. If they do,
  try `--cycle-period 1.2`-`1.5` (not tested in Gazebo).
- Moving Speed is set to 0 (no cap); the script paces every move itself.

## Before the first run

1. **Servo map.** `servo_map.yaml` is still provisional: IDs 1-12 legs
   (left/right alternating from the hip down), 13-18 arms, 19 neck, 20 head,
   every direction +1, zero tick = servo centre. With torque off, run
   `python3 nino_hw.py read --watch`, put each joint at its URDF zero (legs
   straight, feet flat, arms out level, head forward) and note the tick. Then
   bend each joint the URDF-positive way and check the sign. Put the values in
   `../src/nino/config/servo_map.yaml` and re-export the actions:
   ```bash
   cd ~/nino && colcon build --symlink-install && source install/setup.bash
   ros2 run nino export_actions
   ```
   These scripts read `src/nino/config` directly, so no rebuild is needed for them.
2. **Baud.** If `check` finds nothing at 222222, try `--scan-baud`.
3. **USB latency.** `check` prints the command if the U2D2's latency timer
   is above 1 ms (`echo 1 | sudo tee /sys/bus/usb-serial/devices/ttyUSB0/latency_timer`).
   At 16 ms each health read takes ~30 ms, and one control tick is skipped
   every cycle.
4. **Stand first.** First runs on a stand with the feet off the ground, then
   in a harness.

If no U2D2 is found: `lsusb` must list `0403:6014 Future Technology Devices`
and `/dev/ttyUSB0` must exist; if it appears then vanishes, `brltty` may be
claiming it (`sudo apt remove brltty`). Permission denied: add yourself to the
`dialout` group and log in again.
