# `nino_behaviours`

Nino's own behaviours. `sirena_robot_start()` runs on HP0 and owns the I2C bus.

Bring-up starts the servo bus, plays `booting_upv3.mp3` on the ES8311, probes the sensors, then asks `sirena_dxl` to ping the servos and play `txt/v3 neutral.txt`. `hello_therev3.mp3` plays once, after Wi-Fi station has an IP. A new touch plays `donttouch.mp3`. The IR obstacle clip plays only while `walk front` is in its gait and the distance is within 15 cm. A held touch or a steady obstacle does not repeat the clip.

Wake ("Ok Nino") uses the ES8311 microphone. The voice query uses the USB ReSpeaker 4-mic. That jack has no hardware mute or volume, so playback level is software gain. The codec I2S channels stay disabled until a clip or a voice reply opens them.

After bring-up, the serial monitor accepts an action name and plays the matching file. The pose buffer holds 64 frames. `bow` plays `v3 bow.txt`: a min-jerk ease over that frame's `delay_ms` (one goal packet for every servo, 100 times a second), then that frame's `pause_ms`. The first frame eases for at least 2 s. Moving speed is 0 while an action plays. The names are `arm ripple`, `arm snake`, `both arms wave`, `bow`, `clap`, `clap_sim`, `conduct`, `flex`, `flying kiss`, `forward getup`, `genact 3`, `hands on hips`, `intentional fall`, `look around`, `neutral`, `sit sleep`, `squat`, `stand to sit`, `think`, and `walk front`. `arm ripple` plays `txt/arm_ripple.txt` (35 frames). `arm snake` plays `txt/arm_snake.txt` (51 frames). `conduct` plays `txt/conduct.txt`. `hands on hips` plays `txt/hands_on_hips.txt`. `look around` plays `poses/look_around.txt`. `think` plays `txt/think.txt`. `both arms wave` plays `poses/both_arms_wave.txt`, `flex` plays `poses/flex.txt`, `flying kiss` plays `poses/flying_kiss.txt`, and `squat` plays `poses/squat.txt`. `clap` plays `v3 clap.txt`. `clap_sim` plays `txt/clap.txt`. `walk front` eases to `v3 neutral.txt`, eases to line 1 of `txt/front.txt` over 2 s, then repeats that file one line every 10 ms (60 lines, 0.6 s) until `stop`, and eases back to neutral. An IR reading within 15 cm before the gait keeps the walk from starting. During the gait, that reading plays the obstacle clip, finishes the current 60-line cycle, and eases back to neutral. That walk sets Moving Speed to 200 first and restores the neutral speed when it ends. Each line is then shifted so the chest comes forward: hip pitch and ankle pitch both by 15 ticks (left +, right −). The 17-number prefix on each line is checked and not sent.

Wi-Fi and voice on the same console: `wifi connect "ssid" ["password"]`, `wifi mode ap|sta|both`, `wifi disconnect`, `wifi status`, `wifi setup`, `voice connect <IPv4> [port]`, `voice mode local|remote`, `voice status`, `voice start`, and `device id`. A saved SSID is joined again on every boot. `batt` and `adc` read GPIO 20 (ADC1 channel 4) for one 16.8 V 4S pack. The divider is pack → 22 kΩ → GPIO 20 → 3.3 kΩ → 3.3 kΩ → ground. They print pin volts, pack volts, and remaining percent. `adc log` / `adc stop` start and stop a 1 s log. `imu` / `imu log` / `imu stop` print roll, pitch, and yaw in degrees from the last MPU9250 sample. Accelerometer |roll| ≥ 70° or |pitch| ≥ 89° plays `oops_getup.mp3` then `poses/forward_getup.txt` once. It stays latched until gravity tilt is below those limits; fused roll/pitch are not used, so a getup cannot loop on a stale pose. From 13.33 V to 12.5 V it plays `battery.mp3` every 1 min. At 12.5 V it sits (`poses/stand_to_sit.txt`). At 12.0 V it plays sit sleep. ADC and those clips wait if a pose or clip is already running.

- **Runs on:** HP0.
- **This robot only:** belongs to the `Nino` branch.

## Files

| File | Role |
| --- | --- |
| `src/nino_behaviours.c` | Body task: boot clip, hello after Wi-Fi, sensor reactions |
| `src/nino_actions.c` | Serial actions, Wi-Fi, and voice commands |
| `src/nino_speaker.c` | ES8311 playback of the embedded MP3 clips |
| `src/usb_mic.c` | ReSpeaker capture and playback, software jack volume |

## Rule

Behaviours request motion; they never drive servos. This task is the only user of the I2C bus.
