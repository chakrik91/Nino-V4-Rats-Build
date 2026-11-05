# Nino V3 – URDF

Generated from `ESP_Assembly_R0.1_TOP.iam` through the link assemblies in `..\link_*.iam` and the
kinematic assembly `..\Nino_V3_Kinematic.iam`.

## Files
| Path | What |
|---|---|
| `nino_v3.urdf` | 21 links, 20 revolute joints, base link `torso` |
| `meshes/<link>.stl` | visual mesh, metres, link frame |
| `meshes/collision/<link>_NN.stl` | one convex hull per solid body (bodies < 200 mm³ dropped, 1 mm grid) |
| `cad_stl/<link>.stl` | raw Inventor export (mm, CAD world, zero pose) – input to the generator |
| `mass_report.txt` | mass of every component and where the number came from |
| `tools/gen_urdf.py` | regenerates the URDF from `tools/build.json` + `tools/linkmass.json` + `cad_stl/` |
| `tools/verify_urdf.py` | independent checks (tree, inertia validity, FK vs Inventor, inertia signs, optional PyBullet) |

## Conventions
- Base frame (REP-103): **x forward, y left, z up**, origin midway between the two hip-yaw joints.
  CAD → URDF: `x_urdf = -y_cad`, `y_urdf = x_cad`, `z_urdf = z_cad`.
- Robot left = CAD **+X**. `l_*` / `r_*` follow the robot's own left/right.
- Zero pose = the pose saved in the top assembly: legs straight, feet flat, arms out level, head facing forward.
- Axes (right-hand rule): pitch joints and knees `+y`, roll joints and elbows `+x`, yaw joints `+z`.
- Every link frame sits on its parent joint axis with base orientation, so all joint `rpy` are 0.

## Assumptions you may want to change (top of `tools/gen_urdf.py`)
- Servo masses from datasheets: AX-12A 54.6 g, MX-28AT 77 g (split over the servo's CAD pieces by volume).
- Printed parts as **solid PLA, 1.24 g/cm³**. Lower `PLA_G_CM3` if you print with low infill.
- ESP32-P4 dev kit, ReSpeaker and speakers at FR-4 density (1.85 g/cm³) of their CAD volume; camera 3 g.
- Joint limits are servo ranges (AX-12A ±150°, MX-28 ±180°), **not** mechanical collision limits.
- Total: ~3.04 kg.
