# Nino on the shared network and Sirena Link (firmware 0.9)

From 0.9.0 Nino uses the same network and control code as Perro and Twist.
Older pages in this folder describe Nino's own BLE setup (`PROV_NINO`) and its
open HTTP API on port 80; both are gone.

## What runs where

| Part | Component | Port |
| --- | --- | --- |
| Wi-Fi and BLE setup: hotspot (SA) or home network (HN) | `sirena_net` | BLE |
| Control: actions, walk, stop, relax, speed, joints, torque, clip, stream | `sirena_link` + `nino_behaviours/src/nino_link.c` | `ws://<ip>/ws` on 80 |
| Media: speaker PCM, camera snapshot, status (TLS, pinned certificate and token from pairing) | `nino_net/src/nino_http.c` | `wss://<ip>:7777/ws` |
| Voice: Ok Nino, NiNO server link | `nino_net/src/nino_server_link.c` | out to the server |
| Discovery | mDNS `_nino._tcp` | 5353 |

- The BLE and hotspot name is `Sirena-Nino-<R or P><last 4 MAC digits>`.
- Media identity (0.9.1): on first boot Nino makes its own ECDSA P-256 key, a
  self-signed certificate and a 32-byte token, kept in NVS (`media_id`). The
  phone reads the token and the certificate's SHA-256 from the BLE app-key
  characteristic (`57a10004-…`), readable only on the PIN-paired link, and
  keeps them in its encrypted storage. Every media request carries
  `Authorization: Bearer <token>`; anything else gets 401 or a closed socket.
  No dev CA, client .p12 or special build is needed any more.
- Camera colour: the ISP uses nino_edge's tuning (`main/imx219_ipa.json`) and
  the IMX219 driver 0.4.0, which reports the right Bayer phase. Before, frames
  had a green cast.
- The voice link dials out only on a home network.
- Home Wi-Fi saved by firmware before 0.9 (NVS `wifi_cfg`) is handed to
  `sirena_net` once at boot, and marked moved after Nino joins it.

## Motion

One motion task plays everything; Sirena Link and the serial console only
queue requests. Play while another action plays is refused: stop first.

- **Actions:** the files in `txt/` and `poses/`, by name (`bow`, `both arms wave`, …).
- **Walk:** `walk front`. It repeats until stop, and the app must send `hold`
  at least once a second, as on Perro and Twist.
- **Stop:** holds the pose reached. A long press (stop to neutral) then plays
  `neutral`. Stopping the walk always eases back to neutral.
- **Relax:** arms and head only (IDs 13-20). The legs keep torque.
- **Speed:** 10-100 %; each frame's move and hold times are stretched.
- **Joints:** IDs 1-20. While something moves, the reply is the pose last sent.
- **Clip:** rows of `move_ms,hold_ms,` then 20 goals (IDs 1-12 MX-28 0..4095,
  13-20 AX-18 0..1023), up to 2000 frames in PSRAM.
- **Stream:** 20 goals; Nino eases to each. From a relaxed or unknown pose,
  the first move takes at least as long as an action's first frame.

The servo driver (`sirena_dxl`) runs one bus job at a time, so Wi-Fi commands
and the motion task can share the bus.

## Serial console

Lines starting with `{` are Sirena Link commands (`{"cmd":"info"}`), answered
on one `SIRENA ` line and not echoed. Other lines work as before: an action
name, `stop`, `speaker volume <0-100>`, `voice …`, `device id`.

## Hardware test, 20 November 2026

Board: ESP32-P4 rev v1.3 on COM6 (MAC `E8:F6:0A:E3:9C:66`), factory C6
firmware. No U2D2 connected, so no servo moved.

- Both builds (with and without a robot identity) compile; the identity build
  was flashed (app image only, NVS kept).
- Boot: hotspot `Sirena-Nino-R9C66` up, BLE advertising, then the saved home
  network was moved to `sirena_net` and joined (`192.168.88.14`).
- Sirena Link over Wi-Fi: info frame (type Nino, type_id 1, firmware 0.9.0),
  `state`, `actions` (14), `status`, `speed` (60 accepted, 5 refused), `joints`
  (20 ids, null ticks with no servos), `clip_clear`, `clip_add` (good rows
  accepted, a 1500-tick arm goal and a short row refused), `set_hn` and
  `servo_read` refused over Wi-Fi, a 19-joint `stream` refused, unknown action
  `ESP_ERR_NOT_FOUND`, `stop`. Replies took 4-120 ms.
- USB console: `{"cmd":"info"}` and `{"cmd":"state"}` answered on `SIRENA` lines.
- Media on 7777 alongside Sirena Link: a client without a certificate and a
  client without the robot CA were refused; 4 s of 22 kHz mono played with 3
  frames in flight, no backpressure.
- Not tested: actions, walk, relax, torque and stream on servos (needs the
  U2D2 and the robot on its stand).

The board's `sirena_id` partition holds a Perro identity (`Perro-R0001`), so
it reports itself unprovisioned as Nino. Provision it as Nino with
`tools/provision.py` before relying on the serial.
