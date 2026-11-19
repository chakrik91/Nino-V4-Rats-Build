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
python3 neutral.py                            # leg servos only: legs straight (zero ticks), hold (--servos all: arms/head too)
python3 neutral.py --servos all --arms-out    # full URDF zero pose (arms out level)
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

## The walk: old firmware walk (default since 2026-11-12)

`src/nino/config/actions/` holds the walk the old V3 firmware ran on this robot
(DMR/main.cpp: oscillator foot paths + its two-link leg IK + its MotorData tick
formula), regenerated with `ros2 run nino export_firmware_walk`:
0.6 s per cycle (0.3 s per step), 30 mm steps, 50 mm planned lift (about 26 mm
real, under the speed cap), 25 mm sway (firmware 10; more because the stance is 10 mm wider), DIP 25 mm, hip pitch offset 3 ticks = stance hip pitch -30 deg (firmware 90; the robot leaned forward),
servo Moving Speed 200 (from gait.yaml), feet 10 mm wider each than the firmware (`--width`, the soles scraped), front and turns with a 2 deg/cycle right heading trim (`--yaw-trim -2`, + = left). knee_forward only.

- front: the firmware walk, tested on the robot (2026-11-12: "super good").
- back: the same with negative stride (feet swing backward). Not tested on the robot yet.
- t_left / t_right: same stepping, hip yaw +-0.10 rad left / +-0.069 rad right (`--turn-left`, `--turn-right`; the robot turns left less readily), hips 1.5 deg more upright than front (`--turn-boff -14`), instead of the
  forward/back motion (not in the firmware). Not tested on the robot yet.

```bash
python3 nino_hw.py run front --cycles 5
python3 teleop_hw.py
python3 nino_hw.py --actions-dir ../src/nino/config/actions_zmp run front   # the earlier ZMP walk
```

`--actions-dir` picks the action folder; `--cycle-period` and `--moving-speed`
default to that folder's `gait.yaml`. `--knee` now defaults to forward.

Roll directions in servo_map.yaml (2026-11-12) come from that firmware:
l_hip_roll -1, r_hip_roll +1, ankle rolls -1/-1, and (2026-11-13, t_left turned right) hip yaw -1/-1. Before, all rolls were +1:
the legs split and every sideways shift put the weight on the lifted leg.

### With arms: `actions_arms/`

`ros2 run nino add_arm_motion` copies the walk files from `actions/` (legs
unchanged, tick for tick) to `src/nino/config/actions_arms/` and writes the
arms (3 servos each): shoulder pitch (13/14) swings +-10 deg opposite to the
leg on the same side in front/back (still in the turns), shoulder roll
(15/16) arms down 5 deg out, elbows (17/18) straight, neck/head centred.
neutral.txt is the same as in `actions/`. Options: `--swing`, `--roll-out`,
`--elbow` (deg). Needs `--servos all`:

```bash
python3 nino_hw.py --servos all --actions-dir ../src/nino/config/actions_arms run front --cycles 5
```

## Gestures (keyframe files)

`python3 nino_hw.py frames FILE` plays a keyframe file (`frame N`, `delay_ms`
= move time, `pause_ms` = hold, then `id,tick` lines, as
`src/nino/config/poses/forward_getup.txt`) on the leg servos (add `--servos all` for arms/head), without the
walking speed cap, and holds the last frame.

```bash
python3 nino_hw.py --servos all frames ../src/nino/config/poses/both_arms_wave.txt   # both arms out, up, wave x3, down
python3 nino_hw.py --servos all frames ../src/nino/config/poses/both_arms_wave.txt --speed 0.5 --dry-run
```

Gazebo: `ros2 run nino play_frames src/nino/config/poses/both_arms_wave.txt`.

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

### Old V3 firmware actions (converted 2026-11-16)

`ros2 run nino convert_bin FILE.bin --out DIR` converts V3 firmware `.bin`
actions (45-byte frames: delay_ms, pause_ms, 20 ticks) to these `.txt` files.
Converted from `~/Desktop/nino_v3/data_v3` into `src/nino/config/poses/`
(arms are used, so add `--servos all`):

| File | From | What | Gazebo |
|---|---|---|---|
| bow.txt | Bow.bin | crouch and bow, back up | stays up |
| clap.txt | Clapp.bin | arms forward, clap x2 | stays up |
| raise_right_hand.txt | genact_1.bin | right arm up and wave | stays up |
| arms_forward.txt / arms_forward_slow.txt | genact_2/3.bin | both arms forward, back | stays up |
| stand_to_sit.txt / stand_to_sit_2.txt | Stand2sit / stand_to_sit.bin | sit down on the floor | sits |
| sit_to_stand.txt | sit_sleep.bin | from sitting: wait 10 s, stand up | does not stand up in Gazebo |
| fall_safe.txt | Fall_Safe.bin | controlled fall onto the back | lies on back |
| backward_getup.txt | backward_getup.bin | get up from lying on the back | does not get up in Gazebo |
| flip_to_front.txt | fliptofront.bin | roll from back to face down | does not roll in Gazebo |
| calib_pose.txt | calib.bin | arms forward, knees slightly bent | stays up |

forward_getup.txt was already here (same ticks, longer holds). Not converted:
standtonao.bin (hips move in opposite directions, fell sideways in Gazebo),
config*.bin (settings), and the older 41-byte / 18-servo files in data_un/,
data_old/ (Hi_Nino, Clap, Wow, yes/no ... from an earlier robot).

```bash
python3 nino_hw.py --servos all frames ../src/nino/config/poses/bow.txt --speed 0.5   # half speed first
```

### Generated gestures (2026-11-17)

`ros2 run nino make_gestures` (src/nino/nino/gestures.py) writes these from
joint angles; each starts and ends in neutral. Checked before writing: arms
stay >= 15 mm from the body and each other (collision meshes, the moves between
frames included) and the centre of mass stays >= 60 mm inside the feet.
All 16 stayed up in Gazebo (body tilt under 0.3 deg). Not yet run on the robot.

| File | What | Time |
|---|---|---|
| wave_left.txt / wave_right.txt | one arm up, waves 3 times | 4.1 s |
| nod_yes.txt | nods 3 times | 2.5 s |
| shake_no.txt | shakes the head 3 times | 2.4 s |
| look_around.txt | looks left, right, up, ahead | 6.5 s |
| cheer.txt | both arms up in a V, pumps twice | 3.1 s |
| flex.txt | arms out, elbows up (muscle pose) | 4.0 s |
| airplane.txt | arms out like wings, body sways side to side | 7.9 s |
| squat.txt | arms forward, squats 45 mm down and up twice | 7.6 s |
| dance.txt | side-to-side groove, arms and head swing | 4.4 s |
| point_forward.txt | points forward with the right arm | 2.9 s |
| stretch.txt | arms straight up, then out sideways and down | 5.2 s |
| beckon.txt | right arm forward, "come here" twice | 3.3 s |
| hug.txt | arms forward, closes them like a hug | 4.2 s |
| flying_kiss.txt | right hand to the mouth, blows a kiss forward, twice | 5.1 s |
| boxing.txt | knees bent, fists up (ready to fight), bounces, left/right jabs | 6.4 s |

```bash
python3 nino_hw.py --servos all frames ../src/nino/config/poses/cheer.txt --speed 0.5
```
To change a gesture or add one, edit `gestures()` in nino/gestures.py and run
`ros2 run nino make_gestures --only NAME` (it refuses to write a gesture that
fails the checks).


## Poses in the walking format (one packet per 20 ms line)

`frames_to_action` turns a keyframe pose file into the same format as the
walking files (`knee_forward/front.txt` etc.): one SYNC WRITE packet per
line, 85 numbers, no timing in the file; line k is sent at k x 20 ms. Moves
are linear between keyframes, holds are repeated lines. Output goes to
`src/nino/config/poses_rows/`.

```bash
ros2 run nino frames_to_action src/nino/config/poses/clap.txt          # one file
ros2 run nino play_frames src/nino/config/poses_rows/clap.txt          # Gazebo
python3 nino_hw.py --servos all frames ../src/nino/config/poses_rows/clap.txt --dry-run
```

`frames` and `play_frames` detect the format themselves; `--row-ms` changes the
line time (default 20). Converted so far: clap (171 lines, 3.42 s; stays up in
Gazebo, same as the keyframe version).
