# Nino simulation commands

Gazebo simulation of the Nino V3 humanoid: ROS 2 Jazzy and Gazebo Harmonic
(gz-sim 8) on Ubuntu 24.04.

Run every command from the workspace root: the `Gazebo_sim` folder of the
`Nino` branch (`~/nino` on the original dev PC). Each terminal needs the
workspace sourced first:

```bash
cd Gazebo_sim          # or ~/nino
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

## 1. Build

```bash
colcon build --symlink-install
source install/setup.bash
```

Rebuild after changing any file under `src/nino/`, Python included: this
package is copied into `install/` even with `--symlink-install`, and
`ros2 run` / `ros2 launch` use the installed copy.

## 2. Look at the model in RViz (no physics)

```bash
ros2 launch nino display.launch.py
```

Joint sliders open in a separate window.

## 3. Start Gazebo, robot standing (terminal 1)

```bash
ros2 launch nino sim.launch.py
```

Options:

```bash
ros2 launch nino sim.launch.py rviz:=true          # also open RViz
ros2 launch nino sim.launch.py gz_args:='-s -v 2'  # headless
ros2 launch nino sim.launch.py world:=/path/to/world.sdf
```

Gazebo starts paused. The launch unpauses it once gz_ros2_control is holding
the joints, so the robot cannot collapse while the hardware loads. Do not add
`-r` to `gz_args`.

The robot spawns in the zero pose (legs straight, feet flat, arms out level)
and `forward_position_controller` holds all 20 joints there.

To run a second simulation without disturbing another one (perro, arm, ...):

```bash
export ROS_DOMAIN_ID=77 GZ_PARTITION=nino_test
```

Restart Gazebo (Ctrl+C, launch again) to reset the robot if it falls.

## 4. Check it (terminal 2)

```bash
ros2 control list_controllers
ros2 topic echo /joint_states
ros2 topic echo /imu
ros2 topic echo /model/nino/pose     # ground-truth torso pose
```

## 5. Walk, arms down (terminal 2)

Once the controllers are active, pick a gait with `gait`:

```bash
ros2 run nino walker                                  # zmp: planned straight walk (default)
ros2 run nino walker --ros-args -p gait:=teleop       # zmp, driven live from /cmd_vel
ros2 run nino walker --ros-args -p gait:=oscillator   # the hardware gait
```

All lower the arms and ease into the first pose over 2 s. `zmp` and
`oscillator` then walk and hold a feet-down stance; to walk again, restart
Gazebo and the walker. `teleop` stands until it gets commands (section 5b).

Balance is open loop. Heading is held with the IMU yaw (`zmp` and `teleop`):
open loop the robot drifted left 3-14 deg over 16 steps, and a fixed trim
cannot fix it because nothing pulls the heading back once the feet slip (a
trim of -0.009 rad/step made it drift right 22-29 deg instead). With the
heading hold, each swing foot lands facing the planned heading (`hip_yaw`)
and the hip eases back in stance, turning the torso into line. Measured over
16 steps: -2.0, -0.2 deg (backward knees), -0.6 deg (forward knees), sideways
drift under 2.1 cm. `-p heading_gain:=0.0` turns it off.

Choose the knee direction with `knee` (works with either gait):

```bash
ros2 run nino walker --ros-args -p knee:=forward    # human-like (default)
ros2 run nino walker --ros-args -p knee:=backward   # knee behind, more upright
```

| `knee` | Knee joint | Look |
|---|---|---|
| `forward` | knee > 0, `hip_pitch` and `ankle_pitch` < 0 | human-like; knee 4-6 cm ahead of the hip-ankle line, knee bend 1.2-1.7 rad |
| `backward` | knee < 0, `hip_pitch` and `ankle_pitch` > 0 | knee 4-6 cm behind the line; closer to the straight CAD pose, knee bend 0.5-1.0 rad |

The CAD zero pose already has the knee axis 1.6 cm behind the hip-ankle line,
so `backward` needs less bend for the same 2 cm crouch.

### `gait:=zmp`: ZMP preview gait (walks in sim)

Plans for about 5 s, crouches 2 cm, takes 16 steps of 4 cm (0.5 s each) and
closes the feet: about 0.65 m forward. `turn` walks a curve instead
(`turn:=0.05` x 16 steps turned 45.1 deg of the planned 45.8).

```bash
ros2 run nino walker --ros-args -p gait:=zmp \
  -p steps:=16 -p step_length:=0.04 -p step_time:=0.5 -p dsp_ratio:=0.35 \
  -p lift:=0.02 -p dip:=0.02 -p zmp_y:=0.03 -p arm_roll:=1.5 \
  -p turn:=0.0 -p heading_gain:=1.0
```

| Parameter | Meaning |
|---|---|
| `steps` | number of footsteps (a closing step is added) |
| `step_length` | distance between successive footprints [m] |
| `step_time` | one step; the MATLAB cycle T = 2 steps [s] |
| `dsp_ratio` | share of each step with both feet down |
| `lift` | swing foot clearance [m] |
| `dip` | how far the torso is lowered from straight legs [m] |
| `zmp_y` | sideways ZMP target under each foot [m] |
| `arm_roll` | shoulder roll that lowers the arms [rad] |
| `turn` | heading change per step [rad], + = left |
| `heading_gain` | IMU heading hold (0 = off) |
| `heading_limit` | largest hip_yaw correction [rad] (0.25) |

### `gait:=teleop`: drive it (section 5b)

The zmp gait built step by step from `/cmd_vel`. Takes the same `knee`, step
timing, `dip`, `lift`, `zmp_y` and heading parameters as `zmp`, plus:

| Parameter | Meaning |
|---|---|
| `max_speed` | largest forward/backward speed [m/s] (0.08 = 4 cm steps) |
| `max_turn_rate` | largest turn rate [rad/s] (0.4) |
| `cmd_timeout` | stop if no `/cmd_vel` for this long [s] (0.5) |

### `gait:=oscillator`: the hardware gait (falls in sim, see below)

A port of `TRAJECTORIES/osc2.m` as `SCRIPTS_T3/TEST0.m` streams it to the
robot: 80 samples per 1 s cycle, repeated `osc_cycles` times. The defaults are
the `osc2.m` / `TEST0.m` numbers, in their units (mm, s):

```bash
ros2 run nino walker --ros-args -p gait:=oscillator \
  -p osc_cycles:=10 -p osc_cycle_time:=1.0 -p osc_dsp:=0.35 \
  -p osc_stride:=30.0 -p osc_lift:=35.0 -p osc_sway:=4.0 -p osc_bob:=10.0 \
  -p osc_dip:=20.0 -p servo_speed:=-1.0
```

| Parameter | `osc2.m` / `TEST0.m` name |
|---|---|
| `osc_stride` | `A_move(1)`: foot x amplitude [mm] (60 mm per step) |
| `osc_lift` | `A_move(3)`: foot lift [mm] |
| `osc_sway` | `A_bal(2)`: sideways sway [mm] |
| `osc_bob` | `A_bal(3)`: up/down balance [mm] |
| `osc_dip` | `DIP` [mm] |
| `osc_dsp` | `0.35` in `r = 0.35*T/4` |
| `osc_cycle_time` | `T` [s] |
| `servo_speed` | joint speed cap [rad/s]. `-1` = the cap `TEST0.m` sends (moving speed 100 = 1.19 rad/s on an MX-28); `0` = no cap |

The foot offsets are solved with the V3 URDF IK (knee forward), not
`AIK_T3_1.m`, whose link lengths are from the older leg. Only the foot
trajectories reach the robot in `TEST0.m` (its COM path is only plotted), and
that is all this mode plays.

In Gazebo this gait falls within one or two cycles. With the `osc2.m` sway of
4 mm the body never gets over the standing foot (the ZMP gait needs about
20 mm), so the robot tips toward the lifted foot. Tested, all at 10 cycles:

| Change from defaults | Result |
|---|---|
| none | fell at ~4 s (also with `servo_speed:=0.0`) |
| `osc_sway` 12, 16, 24, 28 | fell in the first 1-2 cycles |
| `osc_sway` 20 | once walked 0.47 m curving (yaw 0.8 rad); repeat fell at 9 s |
| `osc_sway` 20, `osc_stride` 15 or 20 | fell at ~4 s |

`osc2.m` says "y is multiplied by 7 in packets" and `TEST0.m` plots the COM
with `-5*trajby`, so the robot may sway more than `A_bal` suggests, but the
packet code here does not scale y.

How it works (`src/nino/nino/`):
- `gait.py`: footstep plan, then ZMP reference, then COM path by ZMP preview
  control (cart-table model), then swing foot paths. Step timing, the 35 %
  double support and the 2 cm dip come from the MATLAB oscillator gait
  (`Humanoid-Bipedal-Gait-Design-with-hardware/TRAJECTORIES/osc2.m`).
- `kinematics.py`: FK/COM/leg IK read straight from the URDF, so the joint
  signs and offsets of the real Nino V3 legs are used (the MATLAB IK has the
  older 72/72/43 mm legs). The leg IK has two solutions; `leg_ik_branch`
  keeps the one picked by `knee` on every sample and stops with an error if a
  pose only has the other.
- `osc_gait.py`: the `osc2.m` oscillator, sample for sample, then URDF IK.
- `online_gait.py`: the zmp gait for teleop, one footstep at a time from the
  latest command, keeping one preview horizon (1.2 s) of steps queued.
- `walker.py`: plans the chosen gait, eases into the first pose and streams
  joints at 100 Hz on sim time (rate-limited for `gait:=oscillator`); IMU
  heading hold for `zmp` and `teleop`.
- `teleop_keys.py`: keyboard to `/cmd_vel`.
- `walk_recorder.py`: logs and plots a walk (section 5d).

## 5b. Teleop

Terminal 1: `ros2 launch nino sim.launch.py`. Terminal 2:

```bash
ros2 run nino walker --ros-args -p gait:=teleop -p knee:=backward
```

Terminal 3, once terminal 2 says `teleop ready`:

```bash
ros2 run nino teleop_keys
```

| Key | Motion |
|---|---|
| `w` / `s` | forward / backward |
| `a` / `d` | turn left / right on the spot |
| `q` / `e` | forward while turning left / right |
| `space` or `x` | stop (feet come together) |
| `Ctrl+C` | stop and quit |

`teleop_keys` sends 0.08 m/s and 0.3 rad/s (`-p speed:=` / `-p turn_rate:=`).
Any `/cmd_vel` source works (for example a joystick).

A key acts about 1.2-1.7 s later: the gait keeps a preview horizon of steps
planned ahead. Tested headless: forward 6 s, left 4 s, back 4 s, right 4 s,
stop. It stayed up (roll within 4 deg), turned to 70 deg (1.2 rad commanded)
and back to +3 deg, and ended with its feet together.

## 5c. Action files (for the hardware)

The walks as stored text files in the Perro format, played the same way every
time instead of computed live. Each file is one gait cycle in steady walking:
the double support before a left step, the left step, the double support, the
right step. It ends where it starts, so it loops. 50 rows over a 1 s cycle
(20 ms per row).

```
src/nino/config/actions/knee_forward/   front.txt back.txt t_left.txt t_right.txt neutral.txt stance.txt
src/nino/config/actions/knee_backward/  same five files
src/nino/config/servo_map.yaml          joint <-> servo ID, model, direction, zero tick
```

| File | Motion per cycle (2 steps) |
|---|---|
| `front.txt` | forward 8 cm (4 cm steps) |
| `back.txt` | backward 8 cm |
| `t_left.txt` | turn left 0.24 rad (13.8 deg) in place |
| `t_right.txt` | turn right 0.24 rad in place |
| `neutral.txt` | one row: the standing pose, legs straight (every leg joint 0), arms down. Players start and finish here. |
| `stance.txt` | one row: the knee-bent pose the walks start from and stop in (the gait's own pose, 10 mm below straight legs; knee_forward knee +61 deg, knee_backward -22 deg). Players go neutral -> stance -> walk -> stance -> neutral (`stance_time` 1.5 s between neutral and stance, `ease_time` 1 s between stance and row 1). The older 20 mm crouch set is in `src/nino/config/actions_crouch/`. |
| `gait.yaml` (in `actions/`) | the timing and settings the files were generated with. Current (2026-11-12): **dynamic walk, 0.5 s per step** (1.0 s cycle, 20 % double support), 3 cm steps, 2.5 cm lift, 10 mm dip, sideways ZMP 2.0 cm (torso sway +-1.2 cm), torso leaned back 3 deg. Knee ~80 % of MX-28 no-load. Gazebo knee_forward: all walks up, body roll <= 3.2 deg. The static walk (body over the support foot, 2.8 s cycle) is kept in `config/actions_static/`; regenerate it with `--static --zmp-y 0.035 --step-time 1.4 --dsp-ratio 0.55 --lift 0.03 --dip 0.02`. `action_player` and the hardware scripts take `cycle_period` from here. |

Line format, the same as Perro's `front.txt` but for 20 servos (85 values):

- values 1-17: the wrapper `0,0,2,254,0,0,0,0,51,0,0,46,0,0,0,0,6`. As on
  Perro: check it, then ignore it. Never send it.
- values 18-85: a ready-to-send Dynamixel protocol 1.0 SYNC WRITE:
  `255,255,254,64,131,30,2`, then `id,low,high` for IDs 1-20 in order, then
  the checksum `255 - (sum of bytes 2.. AND 255)`.
  `tick = low + 256 * high`.
- ticks: MX-28 legs 0-4095 (centre 2048), AX-12A arms and head 0-1023
  (centre 512).

**The servo map is provisional.** IDs follow the MATLAB `SERVO_DATA_T3_1.m`
order, extended with hip yaw, neck and head: 1-12 the legs, left/right
interleaved from the hip down (`l_hip_yaw`=1, `r_hip_yaw`=2, `l_hip_roll`=3
... `r_ankle_roll`=12); 13-18 the arms (`l_shoulder_pitch`=13 ... `r_elbow`=18);
19 `neck_yaw`; 20 `head_pitch`. Every direction is +1 and every zero tick the
servo centre. Set the real IDs, directions and zero ticks (the tick at the
URDF zero pose) in `servo_map.yaml`, then regenerate:

```bash
ros2 run nino export_actions          # from the workspace root; writes src/nino/config/actions
ros2 run nino export_actions --rows 49 --step-length 0.03 --turn 0.15
ros2 run nino export_actions --knee backward front
colcon build --symlink-install
```

Play them in Gazebo the way the robot will (stored rows plus the IMU heading
correction below):

```bash
ros2 run nino action_player --ros-args -p action:=front -p cycles:=10
ros2 run nino action_player --ros-args -p action:=t_left -p knee:=backward
ros2 run nino action_player --ros-args -p cycle_period:=1.5
ros2 run nino action_player --ros-args -p teleop:=true   # then ros2 run nino teleop_keys
```

The player eases to `neutral.txt` (2 s), holds 1 s, bends to `stance.txt` (1.5 s), eases to row 1 (1 s),
loops the cycle, eases back to stance and straightens up to neutral. With
`teleop:=true` the next file is chosen from `/cmd_vel` at each cycle boundary,
with a 1 s ease between files; it waits in the knee-bent `stance` when the keys
stop.

Tested in Gazebo, 8 cycles each (all stayed up, roll under 4 deg):

| Played | Result | Planned |
|---|---|---|
| backward knees, `front` | +0.630 m, heading +0.8 deg | +0.64 m |
| backward knees, `back` | -0.552 m, heading +2.2 deg | -0.64 m |
| backward knees, `t_left` | +105.0 deg, 1.3 cm from start | +110 deg |
| backward knees, `t_right` | -91.5 deg, 3.8 cm from start | -110 deg |
| forward knees, `front` | +0.603 m, heading -5.6 deg | +0.64 m |
| teleop: front, t_left, back, t_right, stop | stayed up, all switches smooth | |

Hardware notes:
- The largest row-to-row step is 64 ticks in 20 ms (about 4.9 rad/s on an
  MX-28, near its no-load speed). A slower `cycle_period` (1.5-2 s) is safer
  for a first test, but it changes the dynamics; check it in Gazebo first.
- The files themselves are open loop (`hip_yaw` is 0 in every row). Played
  open loop in Gazebo, `front` drifted up to 16.6 deg mid-walk and ended
  anywhere from -5 to +1 deg; the heading correction below is for that.

### IMU heading correction while playing the files

`action_player` plays the rows as stored and adds an offset only to the two
`hip_yaw` joints when the IMU heading is off. It needs nothing but the row
number, the IMU yaw and the file, so the firmware can run the same rule
(`src/nino/nino/heading_correction.py`, written to be ported to C):

1. Phase from the row number: rows 1-25 are the left step, 26-50 the right
   step; in each, the first 35 % has both feet down, the rest is the swing.
2. Planned heading per row, rebuilt from the file's own `hip_yaw` values
   (0 for `front`/`back`, +-13.7 deg per cycle for the turns).
3. Heading error = IMU yaw - (heading when the action started + planned),
   averaged over each step. The body twists a few degrees back and forth
   inside every step; reacting to that made the feet twist and slip.
4. At each swing start, one decision from the last step's average: within
   the deadband (2 deg) the rows play exactly as stored; beyond it the
   swinging foot lands turned by -(gain x error beyond the deadband), at most
   `heading_limit`, changed by at most `heading_max_change` per step. The
   standing leg's offset eases back to 0, turning the body into line.

| Parameter | Default | Meaning |
|---|---|---|
| `heading_gain` | 1.0 | 0 = play the files open loop |
| `heading_deadband` | 2.0 | deg; smaller errors are ignored |
| `heading_ki` | 0.0 | integral per step, cancels a steady drift |
| `heading_limit` | 0.25 | rad, largest `hip_yaw` offset |
| `heading_max_change` | 0.10 | rad, largest offset change per step |
| `heading_actions` | `[front, t_left, t_right]` | actions that get the correction |
| `log_cycles` | true | one log line per cycle: error and offset |

`back` plays uncorrected by default. In Gazebo it held its heading better open
loop (mean error 1.6-2.1 deg) than corrected (mean 3-12 deg, and it fell once
with forward knees and again with the step-average version). The correction
works in the right direction backward too (reversing it diverged to 90-120 deg)
but cannot keep up with the slips. Try it with
`-p heading_actions:=[front,back,t_left,t_right]`.

Measured in Gazebo (8 cycles each unless noted):

| Played | Open loop | Corrected |
|---|---|---|
| `front`, backward knees | mean error 5.3 deg, max 16.6, sideways 8 cm | mean 2.9-3.1 deg, max 9-11, sideways 5 cm |
| `front`, forward knees | ends -5.6 deg | mean 3.3 deg, max 14, ends +5.8 |
| `t_left` / `t_right` (planned +-109.7 deg) | +105 / -91.5 deg | +106-107 / -104 to -109 deg |
| teleop, backward knees: fwd 8 s, left 4 s, back 6 s, right 4 s, fwd 6 s, stop | | stayed up, step errors within +-3 deg (one -6.6) |
| teleop, forward knees, same | | stayed up, step errors within +-7 deg, ended -2.7 deg |

Stopping (easing from the last row to `stance.txt`) can still turn the robot
2-4 deg: the feet are staggered at the end of a cycle and one slides while
both are down.

## 5d. Record and plot a walk

Run next to any walk (terminal 3 or 4), Ctrl+C when done:

```bash
ros2 run nino walk_recorder --ros-args -p tag:=my_test
```

It writes `walk_logs/<time>_<tag>/` in the current folder: `path.png` (torso
and feet from above), `heading.png` (torso and foot yaw, roll, pitch),
`summary.txt` (distance, drift, heading, yaw slip per foot) and `record.npz`.

## 6. Command joints by hand

`/forward_position_controller/commands` takes 20 positions (rad) in this order:

```
neck_yaw head_pitch
r_shoulder_pitch r_shoulder_roll r_elbow
l_shoulder_pitch l_shoulder_roll l_elbow
r_hip_yaw r_hip_roll r_hip_pitch r_knee r_ankle_pitch r_ankle_roll
l_hip_yaw l_hip_roll l_hip_pitch l_knee l_ankle_pitch l_ankle_roll
```

Example: turn the head 0.5 rad, everything else at zero.

```bash
ros2 topic pub --once /forward_position_controller/commands std_msgs/msg/Float64MultiArray \
  "{data: [0.5,0, 0,0,0, 0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0]}"
```

## Workspace layout

```
Gazebo_sim/  (~/nino)
├── SIMULATION_COMMANDS.md        this file
├── cad/                          (COLCON_IGNORE) original CAD → URDF export
│   └── nino_v3_urdf_export/      nino_v3.urdf, cad_stl/, tools/gen_urdf.py, mass_report.txt
└── src/nino/                     ROS 2 package (ament_python)
    ├── urdf/
    │   ├── nino.urdf.xacro         top level (base_link + includes)
    │   ├── nino_body.xacro         links/joints/inertias from CAD
    │   ├── nino.ros2_control.xacro joint interfaces + start pose
    │   └── nino.gazebo.xacro       foot friction, IMU, Gazebo plugins
    ├── meshes/visual/            one STL per link
    ├── meshes/collision/         convex hulls per link
    ├── config/controllers.yaml, servo_map.yaml
    ├── config/actions/knee_*/    action files (front, back, t_left, t_right, stance)
    ├── worlds/empty.sdf
    ├── rviz/nino.rviz
    ├── launch/sim.launch.py, display.launch.py
    └── nino/                     kinematics.py, gait.py, online_gait.py, osc_gait.py,
                                  walker.py, teleop_keys.py, walk_recorder.py,
                                  actions.py, export_actions.py, action_player.py
```

If you regenerate the URDF with `cad/.../tools/gen_urdf.py`, copy it into
`src/nino/urdf/nino_body.xacro` and redo these three changes:
1. Mesh paths: `meshes/x.stl` → `package://nino/meshes/visual/x.stl`,
   `meshes/collision/` → `package://nino/meshes/collision/`.
2. Rename links `l_hip_yaw`, `l_hip_roll`, `r_hip_yaw`, `r_hip_roll` to
   `*_link`. Gazebo rejects a link with the same name as a joint.
3. Replace the `l_foot` / `r_foot` collision hulls with the mirrored box
   soles. The CAD hulls split the right sole in two but not the left, so the
   feet gripped differently and the robot yawed while walking.
