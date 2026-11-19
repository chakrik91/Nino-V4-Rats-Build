# V4 firmware → NiNO server (both directions)

The PC server in `ESP-P4-UK-Demo` (`server/app.py`, port **8000**) does not dial the robot. The robot opens **two WebSocket clients** to the server and keeps them up. Audio and camera bytes travel on those sockets in both directions.

V4 today (`components/nino_net`) only runs an HTTP **server** on port 80 for the phone app. Nothing in V4 opens a socket to port 8000, so this server never sees the robot.

Keep the port-80 API. Add the outbound link beside it.

---

## What already matches

| V4 today | Server use |
| --- | --- |
| `POST /play_wav` in `nino_http.c` → `nino_wav_enqueue()` | Server can push a WAV when it can reach the robot IP (same LAN only). Body max **384 KiB**. `X-Nino-Stream: 1` is already read. |
| `POST /play_wav/pause`, `/resume`, `/stop`, `GET /play_wav/status` | Same paths the server uses for LAN playback control. |
| `GET /volume`, `POST /volume`, `/speaker/volume` | Server volume fallback on LAN. |
| `GET /stream` and `GET /jpg` from `cam_stream.c` | Server can **pull** MJPEG when `devices.json` has `http://<robot-ip>/stream`. This dies off-LAN. |
| `nino_speaker.c` ES8311 TX + RX (GPIO9 speaker, GPIO11 mic) | Speaker path for replies. Mic path is initialised and unused. |
| `nino_net_start()` from `nino_behaviours.c` `start_network()` | Call the new link task from here, after Wi-Fi has an IP. |

`/ws/audio-stream` and `/ws/status` are the **phone → robot** PCM sockets. Leave them. The NiNO server never connects to them.

---

## The two sockets the robot must open

Server host example: `192.168.1.20` (same LAN) or a public host. Scheme is `ws` on port 8000, or `wss` when TLS is in front.

`device_id` is the STA MAC as **12 lowercase hex digits**, no colons:

```text
aa:bb:cc:dd:ee:ff  →  aabbccddeeff
```

Read it with `esp_wifi_get_mac(WIFI_IF_STA, mac)` (same call `nino_wifi.c` already uses for the mDNS name). `00…00` and names like `nino-000000` are rejected. The server then closes the socket with code **4400**.

Store one base URL in NVS, for example `ws://192.168.1.20:8000/voice-query`. Build the device URL from the same host and port.

### 1. Control socket — always on after Wi-Fi

```text
ws://<host>:8000/ws/device?device_id=<mac>&mode=local
```

Use `mode=remote` when the host is not a private LAN address. One connection per MAC. A second connection replaces the first.

Idle limits (the server drops the socket if nothing arrives):

| mode | idle timeout |
| --- | --- |
| local | 90 s |
| remote | 300 s |

Send a text heartbeat at least every **15 s**.

This socket carries camera frames up, and speaker audio, volume, eyes, music, and OTA down.

### 2. Voice socket — one conversation

Open it when the wake word hits (or when the control socket receives `{"type":"listen"}`). Close it on goodbye.

```text
ws://<host>:8000/voice-query?device_id=<mac>&stream=1&session_id=<id>&turn=<n>&device_wake=1&local_vad=1&tts_stream=1
```

| Query | Meaning |
| --- | --- |
| `stream=1` | Session stays open. PCM or WAV frames, then a spoken reply, then listen again. |
| `device_wake=1` | The board already accepted the wake word. The server treats the next audio as the question and will greet when it sees `ready`. |
| `local_vad=1` | The board closes the mic on silence and uploads **one complete WAV** per utterance. |
| `tts_stream=1` | The server sends the reply as several WAV slices so playback can start early. |
| `session_id` | Any short id you generate for this conversation. |
| `turn` | Integer, starts at 1 and increments each user utterance. |

`/ws/voice` is the same handler as `/voice-query`. Use `/voice-query`.

---

## Direction map

```text
V4 robot                                         NiNO server :8000
────────                                         ────────────────
Wi-Fi up
  │
  ├─ WS client  /ws/device?device_id&mode
  │     text  hello, heartbeat, volume_status, battery_status ──►
  │     binary JPEG (camera on) ────────────────────────────────►  face / scene
  │     ◄── text  volume, eye, listen, music_*, ota, battery
  │     ◄── text  play_wav {size}  then binary WAV bytes
  │
  └─ WS client  /voice-query?stream=1&device_wake=1&local_vad=1&tts_stream=1
        text  ready, listen, listen_timeout, barge_in ─────────►
        binary one 16 kHz mono WAV per utterance ──────────────►  STT → LLM → TTS
        ◄── text  reply / skip / eye_expression / mic_open / tts_end
        ◄── binary WAV slices (play on the speaker)
```

LAN-only extras that already exist, and stay as a backup:

```text
server  --POST-->  http://<robot>:80/play_wav
server  --GET --->  http://<robot>:80/stream
```

A robot that only has those two HTTP routes still cannot start a conversation, and a robot off the LAN cannot be reached at all. The outbound sockets are the link.

---

## Control socket messages

Text frames are JSON. Binary frames are raw bytes (JPEG up, WAV down). Opcode `0x00` is a continuation of the previous frame; append it.

### Robot → server (text)

Send this as soon as `WEBSOCKET_EVENT_CONNECTED` fires:

```json
{
  "type": "hello",
  "device_id": "aabbccddeeff",
  "mode": "local",
  "fw": "nino_v4",
  "volume": 70
}
```

`fw` is `esp_app_get_description()->version`. `volume` is `nino_speaker_get_volume()` (0–100). The server answers by pushing the saved wake thresholds (you may ignore `wake_energy` / `continue_energy` until a mic VAD exists).

Every 15 s:

```json
{"type":"heartbeat"}
```

Optional, same interval, if you have a battery reading:

```json
{"type":"battery_status","ok":true,"percent":81,"mv":3700}
```

When the server asks for volume, or after you apply a new volume:

```json
{"type":"volume_status","percent":70}
```

If a `play_wav` header is unusable:

```json
{"type":"play_wav_nack","error":"size"}
```

### Robot → server (binary JPEG)

While the camera task is running, about every **500 ms**, send the latest complete JPEG as **one binary WebSocket message**. The server checks for SOI (`FF D8`) through EOI (`FF D9`) and decodes with OpenCV. A partial or HTTP-wrapped buffer is dropped.

`cam_stream.c` already keeps a 3-slot JPEG ring, but nothing outside that file can read it. Add:

```c
bool cam_stream_copy_latest(uint8_t *dst, size_t dst_cap, size_t *out_len, uint32_t *out_seq);
```

Skip the send when `out_seq` has not changed. Do not send on the voice socket. JPEG belongs only on `/ws/device`.

### Server → robot (text commands)

Handle `type` on the control socket:

| `type` | Fields | What V4 should do |
| --- | --- | --- |
| `play_wav` | `size` (bytes), `stream` (bool), `prompt_ack` (bool), `eye` (string) | Arm a buffer of `size` bytes (1…384 KiB). The following **binary** frames are the WAV. `stream: true` means call `nino_wav_enqueue(buf, size, true)` so the speaker stays open between clips. |
| `volume` | `percent` present → set; absent → just report | `nino_volume_set()`, then `volume_status`. |
| `battery` | none | Send `battery_status` (or `{"type":"battery_status","ok":false}`). |
| `eye` | `expression` | Face name: `listening`, `talking`, `thinking`, `happy`, `sad`, `wow`, `wink`, `laugh`, `sleeping`, `poweroff`. Drive whatever face output V4 has. Safe to ignore until a face driver exists. |
| `listen` | none | Open the voice socket and start a capture, same as a local wake. |
| `music_play` | `url` | HTTP GET that URL (WAV) and `nino_wav_enqueue(..., true)` in a loop, or stop at `music_stop`. |
| `music_stop` | none | Stop that pull and `nino_wav_stop()`. |
| `ota` | `url`, `sha256`, `size` | HTTPS/HTTP GET the image and `esp_ota`. On failure send `{"type":"ota_status","busy":false,"state":"error","error":"..."}`. |
| `wake_energy` | `energy` optional | Threshold hint. Reply is optional until VAD exists. |
| `continue_energy` | `energy` optional | Same. |
| `face_track` | `enabled` | Optional head tracking. |
| `servo_360` | none | Optional. V4 gait code should not spin a single AX from this until you explicitly want that. |

`play_wav` binary layout:

1. Text frame: `{"type":"play_wav","size":84240,"stream":false,"prompt_ack":false,"eye":"talking"}`
2. One or more binary frames whose lengths add up to `size`. The server slices at **16 KiB**, and the WebSocket stack may split further.
3. When `got == size`, the buffer is a normal PCM WAV. Pass it to `nino_wav_enqueue()`.
4. A new `play_wav` text frame before `got == size` abandons the partial buffer.

WAV the server generates: **RIFF, PCM, 16-bit, mono, 16000 Hz**. `nino_wav_enqueue()` already accepts 8–48 kHz mono PCM.

---

## Voice socket messages

### Robot → server

Right after the voice socket connects, and only when the URL has `device_wake=1`:

```json
{"type":"ready"}
```

The server then generates the greeting and sends it back as WAV on **this same socket**.

When the mic actually opens for the next utterance:

```json
{"type":"listen"}
```

When the user has been silent for about 30 s:

```json
{"type":"listen_timeout"}
```

The server speaks a goodbye. After that WAV finishes, close the voice socket. Leave the control socket up.

If the user starts talking while a reply is still playing:

```json
{"type":"barge_in"}
```

Stop local playback, then send the new utterance WAV.

Each utterance is **one binary WebSocket message**: a complete WAV.

| Field | Value |
| --- | --- |
| Container | WAV (`RIFF` / `WAVE` / `fmt ` / `data`) |
| Format | PCM (`audioFormat` 1) |
| Rate | **16000 Hz** |
| Channels | **1** |
| Bits | **16**, little-endian |
| Minimum | about 1600 bytes of audio (the server drops shorter clips) |

Do not stream raw PCM on this first version. `local_vad=1` tells the server to treat a binary frame that starts with `RIFF` and is longer than 4 KiB as the whole utterance, run STT, and answer.

Capture source on this board: the ES8311 RX already opened in `nino_speaker.c` (I2S `ASDOUT`, GPIO11). Read 16 kHz mono from that channel, run a silence timer, wrap the PCM in a 44-byte WAV header, send it. The demo firmware uses a USB 4-mic instead; the server does not care which mic it was, only that the WAV matches the table above.

### Server → robot

Text, then WAV bytes.

Greeting and normal replies (non-streamed) look like:

```json
{
  "type": "reply",
  "skip": false,
  "mic_open": true,
  "continue_listen": true,
  "end_session": false,
  "eye_expression": "talking",
  "session_id": "...",
  "device_id": "aabbccddeeff"
}
```

The next binary frame (or several, until `fin`) is the WAV to play. Queue it with `nino_wav_enqueue(wav, len, false)`.

With `tts_stream=1` the same reply is split:

1. `{"type":"reply","tts_stream":true,"eye_expression":"talking","mic_open":true,"continue_listen":true,...}`
2. Binary WAV slice, play it with `gapless=true`
3. More `reply` texts (often only to change `eye_expression`) and more WAV slices
4. `{"type":"tts_end","tts_end":true,"session_id":"..."}`

`mic_open: true` on the **first** streamed header means “you may listen again after this reply,” not “open the mic while the greeting is still playing.” Open the mic after the last slice and `tts_end`.

A turn with nothing to say:

```json
{"type":"skip","skip":true,"continue_listen":true,"mic_open":true,"end_session":false}
```

Listen again. If `end_session` is true, play nothing and close the voice socket.

Other text fields you can ignore until the matching actuator exists: `motion` (array of pose names), `look_scan`, `registration_face_hunt`, `observe`, `face_track`, `stt_partial`.

---

## Session sequence to implement

```text
STA has an IP
  → connect /ws/device, send hello, start 15 s heartbeat, start JPEG pump

wake word (or control "listen")
  → connect /voice-query with the query string above
  → send {"type":"ready"}
  → play the greeting WAV that comes back
  → on tts_end, send {"type":"listen"} and open the mic

mic hears speech, then ~450 ms of silence
  → send one WAV (binary)
  → play the reply WAV slices
  → on tts_end, listen again

30 s of silence
  → {"type":"listen_timeout"}
  → play goodbye
  → close voice socket only

Wi-Fi drops or socket errors
  → destroy the client, wait 3 s, connect again
  → voice socket is recreated on the next wake, not in a loop while idle
```

Do not open the voice socket in `app_main` before the control socket is up. Camera JPEG and TTS both need the Wi-Fi netif that already has an IP. `nino_wifi` must expose “STA has an IP” (poll `esp_netif_get_ip_info` on the STA interface). `ensure_client` in the demo waits for that before the first SYN.

---

## Files to add or change in this tree

### New: `components/nino_net/src/nino_server_link.c`

Outbound client. Suggested shape, matching the demo’s `main/device_link.c` and `main/voice_ws_client.c`:

- `nino_server_link_start(const char *device_id)` — called once from `start_network()` in `nino_behaviours.c`, after `nino_net_start()`.
- Task `nino_dlink`: if STA has an IP and the client is down, `esp_websocket_client` to the `/ws/device` URL. `buffer_size` about **24 KiB** so a `play_wav` header plus the start of the WAV fits. `disable_auto_reconnect = true`, and reconnect from this task every 3 s. Ping every 20 s.
- On connected: send `hello`.
- On text: the command table above.
- On binary: append into the armed WAV buffer.
- Every 500 ms while connected: copy a JPEG and `esp_websocket_client_send_bin`.
- `nino_server_link_open_voice()` — second `esp_websocket_client` for `/voice-query`. The capture task calls `send_text` / `send_bin` on it. Incoming WAV slices go to `nino_wav_enqueue()`.

URL helper (same rule as `main/nino_server_mode.c` in the demo):

```text
voice:  ws://HOST:8000/voice-query?device_id=MAC&stream=1&...
device: ws://HOST:8000/ws/device?device_id=MAC&mode=local
```

Take scheme, host, and port from the voice URL. Replace the path.

NVS: namespace `nino_net`, key `voice_ws`, string. A console line or `POST /api/wifi/config` field can set it. Until that exists, a `sdkconfig` string `CONFIG_NINO_SERVER_HOST` plus port `8000` is enough to boot.

### `components/nino_net/CMakeLists.txt`

`REQUIRES` must include `esp_websocket_client`, `esp_http_client` (music/OTA download), `esp-tls`, and `esp_crt_bundle` if you use `wss`. Enable `CONFIG_WEBSOCKET_CLIENT` if it is not already on.

`nino_wav_enqueue` is currently private (`nino_net_priv.h`). Declare it in `nino_net.h`, or keep the link code inside `nino_net` and call it from there. The second option avoids a second owner of the speaker.

### `components/nino_camera`

Add `cam_stream_copy_latest()`. The ring slot must be copied under the same lock `publish()` uses, so the JPEG task can reuse the slot while the socket sends the copy.

### `components/nino_behaviours/src/nino_speaker.c`

Add a read function the voice task can call:

```c
esp_err_t nino_speaker_read_pcm(void *mono_or_stereo, size_t bytes, size_t *got);
```

The RX channel is already enabled. Capture at **16000 Hz** to match the server. If the codec is running at another rate for playback, resample to 16 kHz before the WAV header. Mono 16-bit.

### `components/nino_behaviours/src/nino_behaviours.c`

In `start_network()`, after `nino_net_start()`:

```c
nino_server_link_start(nino_wifi_sta_mac_hex());
```

Add `nino_wifi_sta_mac_hex()` next to the existing MAC read in `nino_wifi.c`.

The body task is the only task that may call `nino_net_pump()` / speaker write. `nino_wav_enqueue` only queues; that rule stays. The link task must not call `nino_speaker_write_pcm` itself.

### `components/nino_net/src/nino_http.c` (small)

On `POST /play_wav`, also read:

| Header | Action |
| --- | --- |
| `X-Nino-Eye-Expression` | Same names as the `eye` command. |
| `X-Nino-Prompt-Ack` | `1` means a follow-up listen after this clip (open the voice socket when playback ends). |
| `X-Nino-Voice-Ws-Url` | If present, save it as the NVS voice URL and reconnect the control socket. |

Put `device_id` (12 hex) on `GET /status` so a LAN scan can match the robot to the socket it opened.

### Wake word

V4 has no wake-word task. Until one exists, two acceptable triggers for `nino_server_link_open_voice()`:

- Control command `{"type":"listen"}` (server or a test client).
- A console command `voice start`.

A later wake task only has to call that same function. Pass `device_wake=1` once the local detector has fired. If you open the socket with no local detector, omit `device_wake` and send the wake utterance as the first WAV; the server will answer `wake` JSON (`detected` true or false) instead of greeting on `ready`.

---

## Speaker ownership

One queue, three producers:

| Producer | Call |
| --- | --- |
| Phone `POST /play_wav` or `/ws/audio-stream` | already in `nino_http.c` |
| Control socket `play_wav` | `nino_wav_enqueue(buf, size, stream)` |
| Voice socket reply WAV | `nino_wav_enqueue(buf, len, tts_stream)` |

`nino_net_preempt(true)` around a local boot clip stays as it is. A server WAV that arrives during a local clip waits in the queue.

---

## What “connected” looks like in the server log

Control socket accepted:

```text
device link CONNECTED mac=aabbccddeeff mode=local
```

Voice socket accepted:

```text
stream device_wake — query silence_ms=... device=aabbccddeeff session=...
```

Rejected (fix the MAC, do not retry in a tight loop):

```text
device link REJECTED ... non-MAC device_id
Voice WS ... outcome=reject
```

Close code **4400** means the id was not 12 hex digits.

---

## Bring-up order

1. Hard-code the server host. Boot, confirm STA IP, open only `/ws/device`, send `hello`. The server log must show `CONNECTED` and stay connected past 90 s (heartbeat).
2. Push one JPEG. The server UI / `GET /snapshot.jpg` for that MAC should show the frame without anyone opening `http://<robot>/stream`.
3. From the server (or a small Python client on the `/ws/device` socket) send `play_wav` plus a known 16 kHz WAV. The speaker must play it through `nino_wav_enqueue`.
4. Open `/voice-query` with the query string, send `ready`, play the greeting WAV that comes back.
5. Send a recorded 16 kHz WAV of a short question as one binary frame. Play the reply slices until `tts_end`.
6. Wire the ES8311 RX into step 5 and close the mic on silence.

Steps 1–3 are the control channel both ways. Steps 4–6 are the voice channel both ways. Do them in that order; the voice socket is useless until playback of a server WAV already works.
