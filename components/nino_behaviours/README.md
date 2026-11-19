# `nino_behaviours`

Nino's own behaviours. `sirena_robot_start()` runs on HP0 and owns the I2C bus.

Bring-up starts the servo bus, plays `booting_upv3.mp3` on the ES8311, probes the sensors, then asks `sirena_dxl` to ping the servos and play `txt/v3 neutral.txt`. `hello_therev3.mp3` plays after that pose is in place. A new touch plays `donttouch.mp3`. The IR obstacle clip plays only while `walk front` is in its gait and the distance is within 15 cm. A held touch or a steady obstacle does not repeat the clip.

After bring-up, the serial monitor accepts an action name and plays the matching file in `txt/`. `bow` plays `v3 bow.txt`: a min-jerk ease over that frame's `delay_ms` (one goal packet for every servo, 100 times a second), then that frame's `pause_ms`. The first frame eases for at least 2 s. Moving speed is 0 while an action plays. The names are `both arms wave`, `bow`, `clap`, `clap_sim`, `flex`, `flying kiss`, `forward getup`, `genact 3`, `intentional fall`, `neutral`, `sit sleep`, `squat`, `stand to sit`, and `walk front`. `both arms wave` plays `poses/both_arms_wave.txt`, `flex` plays `poses/flex.txt`, `flying kiss` plays `poses/flying_kiss.txt`, and `squat` plays `poses/squat.txt`. `clap` plays `v3 clap.txt`. `clap_sim` plays `txt/clap.txt`. `walk front` eases to `v3 neutral.txt`, eases to line 1 of `txt/front.txt` over 2 s, then repeats that file one line every 10 ms (60 lines, 0.6 s) until `stop`, and eases back to neutral. An IR reading within 15 cm before the gait keeps the walk from starting. During the gait, that reading plays the obstacle clip, finishes the current 60-line cycle, and eases back to neutral. That walk sets Moving Speed to 200 first and restores the neutral speed when it ends. Each line is then shifted so the chest comes forward: hip pitch and ankle pitch both by 15 ticks (left +, right −). The 17-number prefix on each line is checked and not sent.

- **Runs on:** HP0.
- **This robot only:** belongs to the `Nino` branch.

## Files

| File | Role |
| --- | --- |
| `src/nino_behaviours.c` | Body task: boot clips and sensor reactions |
| `src/nino_actions.c` | Serial action names and the pose files in `txt/` |
| `src/nino_speaker.c` | ES8311 playback of the embedded MP3 clips |

## Rule

Behaviours request motion; they never drive servos. This task is the only user of the I2C bus.
