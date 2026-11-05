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

With `--symlink-install`, edits to the Python code in `src/nino/nino/` take
effect on the next run. URDF, config, launch, world and mesh files are copied
into `install/`, so rebuild after changing any of them.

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

## 5. Walk in a straight line, arms down (terminal 2)

Once the controllers are active, pick a gait with `gait`:

```bash
ros2 run nino walker                                  # zmp (default)
ros2 run nino walker --ros-args -p gait:=oscillator   # the hardware gait
```

Both lower the arms, ease into the first pose over 2 s, walk, then hold a
feet-down stance. To walk again, restart Gazebo and the walker. Both are
open loop (no IMU).

### `gait:=zmp`: ZMP preview gait (walks in sim)

Plans for about 5 s, crouches 2 cm, takes 16 steps of 4 cm (0.5 s each) and
closes the feet: about 0.65 m forward.

```bash
ros2 run nino walker --ros-args -p gait:=zmp \
  -p steps:=16 -p step_length:=0.04 -p step_time:=0.5 -p dsp_ratio:=0.35 \
  -p lift:=0.02 -p dip:=0.02 -p zmp_y:=0.03 -p arm_roll:=1.5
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
  older 72/72/43 mm legs). The leg IK has two solutions; the gait always
  takes the human one, knee bent forward (`knee` > 0, `hip_pitch` and
  `ankle_pitch` < 0), and stops with an error if a pose only has the other.
- `osc_gait.py`: the `osc2.m` oscillator, sample for sample, then URDF IK.
- `walker.py`: plans the chosen gait, eases into the first pose and streams
  joints at 100 Hz on sim time (rate-limited for `gait:=oscillator`). It is open loop: no IMU or other feedback. The IMU is still simulated
  and published on `/imu` for later use.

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
    ├── config/controllers.yaml
    ├── worlds/empty.sdf
    ├── rviz/nino.rviz
    ├── launch/sim.launch.py, display.launch.py
    └── nino/                     kinematics.py, gait.py, osc_gait.py, walker.py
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
