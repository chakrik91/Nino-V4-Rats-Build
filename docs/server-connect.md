# Connecting a NiNO bot to this server

This is the path the ESP32-P4 firmware uses to reach the voice server. Copy it when bringing up another robot against the same server.

The server process listens on every interface of this PC, port **8000**.

| Where the robot is | Address to use |
| --- | --- |
| Same Wi-Fi as this PC | `192.168.88.12` port `8000` |
| Any other network | `106.51.70.71` port `8000` |

`106.51.70.71` is the router’s public address. TCP 8000 is forwarded to this PC. Do not put `127.0.0.1` in the firmware. That address is the robot itself.

## What the robot opens

After Wi-Fi has an IP, the firmware opens two WebSockets to the same host. The device id on both is the robot’s Wi-Fi MAC, lowercase, with no colons. It cannot be changed. Read it with `device id` on the serial console.

```text
ws://<host>:8000/voice-query?device_id=<mac>&stream=1&tts_stream=1&local_vad=1&device_wake=1&session_id=<id>&turn=<n>
ws://<host>:8000/ws/device?device_id=<mac>&mode=local
```

`/voice-query` and `/ws/voice` are the same handler. Speech goes on the voice socket: the robot sends the recorded WAV, and the server sends the spoken reply back as binary WAV clips. `stream=1` and `tts_stream=1` are required so the reply starts while it is still being generated.

`/ws/device` is the control socket. Camera push, playback, eyes, and other commands use it. The `mode` query value is `local` or `remote`, matching the firmware’s current server mode.

TLS is off for this server. Use `ws://`, not `wss://`.

## Local and remote mode

The firmware stores two URLs in NVS and uses only one of them.

| Mode | NVS | Used for |
| --- | --- | --- |
| `local` | namespace `wifi_cfg`, key `voice_ws` | Same-LAN or any plain `ws://` URL saved with `voice connect` |
| `remote` | namespace `nino_net`, key `remote_ws` | Internet URL. If that key is empty, the build-time `CONFIG_NINO_REMOTE_HOST` is used. That host is unset in this tree. |

The active mode is namespace `nino_net`, key `mode`. If that key is missing, the robot boots in **remote** mode.

Hold the mute button (GPIO 47) for 5 seconds to toggle. On the serial console:

```text
voice mode local
voice mode remote
voice status
```

`voice status` prints the mode, the MAC, and the URL that is actually in use.

## Commands that save the server

`voice connect` always writes the **local** URL, even when the IP is public. It builds `ws://<ip>:<port>/voice-query` and, only while the robot is already in local mode, starts using it.

```text
voice connect 106.51.70.71 8000
voice mode local
```

The second line matters on a new robot. A fresh NVS has no saved mode, so it is remote, and `voice connect` only stores the address. The console then says remote mode is still active. `voice mode local` makes that saved address the one the sockets use.

On the same Wi-Fi, the LAN address works the same way:

```text
voice connect 192.168.88.12 8000
voice mode local
```

To set the URLs explicitly:

```text
voice local ws://106.51.70.71:8000/voice-query
voice remote ws://106.51.70.71:8000/voice-query
voice mode local
```

`voice remote` saves the remote URL and applies it only when remote mode is already on.

## Automatic pairing on the LAN

In local mode the robot also listens for the server. It joins UDP port **1900**, multicast `239.255.255.250` (broadcast `255.255.255.255` if multicast fails), and waits for a datagram that starts with `discover`.

When that packet arrives, the firmware takes the sender’s IP and, if it is not already paired to that host, saves:

```text
ws://<sender-ip>:8000/voice-query
```

This does nothing in remote mode. A robot that was pointed at the public IP with `voice connect` and then left in local mode can later be overwritten by this discovery if the server scans the LAN.

## Boot order

1. Wi-Fi station gets an IP. Until then the device-link socket is not opened.
2. `nino_server_mode_init()` loads local URL, remote URL, and mode from NVS.
3. The active URL is filled with `?device_id=<mac>`.
4. Device link connects to `/ws/device`.
5. After the wake word, a voice session connects to `/voice-query` with the stream query flags above.
6. If no URL is stored for the active mode, the log says the voice PC is not linked and the assistant does not open a socket.

## What to check

On the robot:

```text
voice status
device id
```

`voice url` must be `ws://106.51.70.71:8000/voice-query` or `ws://192.168.88.12:8000/voice-query`, and `server mode` must be `local` for those `voice connect` addresses.

On this PC the server log should show `VOICE_WS` accepted for that MAC, then `device link CONNECTED`. The dashboard is `http://127.0.0.1:8000`. The robot’s own camera, separate from these sockets, is `http://<robot-ip>/stream`.

## Files

| Piece | Where |
| --- | --- |
| Mode, NVS, URL build | `main/nino_server_mode.c` |
| `voice connect` / `voice mode` | `main/main.c` (`cmd_voice`) |
| LAN discovery and auto-pair | `main/main.c` (`auto_pair_voice_from_discovery_peer`) |
| Voice socket and `tts_stream` | `main/voice_assist.c` (`run_conversation_session`) |
| Device-link socket | `main/device_link.c` |
| Server routes | `server/app.py` (`/voice-query`, `/ws/voice`, `/ws/device`) |
