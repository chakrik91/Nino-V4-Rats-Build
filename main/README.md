# `main/`

Start-up for Nino's firmware. Runs on HP0.

| File | What it does |
| --- | --- |
| `main.c` | Empty for now: start-up is not written yet on this branch |
| `CMakeLists.txt`, `idf_component.yml` | Build registration and managed components |

When it is written, follow Perro's `main/main.c`: initialise NVS, report the
board, start the network (`sirena_net`), the robot's body through the weak
`sirena_robot_start()`, and the control channel (`sirena_link`).
