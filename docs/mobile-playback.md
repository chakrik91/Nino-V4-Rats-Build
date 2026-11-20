# Nino LAN playback development build

Sirena One and Sirena Studio send 16-bit PCM WAV audio straight to Nino on
local Wi-Fi. This slice supports mono and stereo input from 8 to 48 kHz. Nino
mixes stereo to mono for its speaker. The panel supports play, pause, resume,
stop, and volume.

## Enroll a development robot

Use a dedicated development CA to issue a robot server certificate and a client
certificate with their respective server and client TLS usages. Include the
robot's DNS name or IP address in the server certificate's subject alternative
names. The address entered in the app must match. Use a separate client
identity for each tester and keep the signing key offline.

Outside the repository, place the robot certificate chain in
`nino_media_server.pem`, its PEM private key in `nino_media_key.pem`, and the
client-signing CA certificate in `nino_media_client_ca.pem`. In an ESP-IDF
shell, set `NINO_MEDIA_TLS_DIR` to that directory and build with
`CONFIG_ESP_HTTPS_SERVER_ENABLE=y`. Reconfigure if changing enrollment files.
The resulting firmware image contains that robot's private key. Keep it
private and only use it on that robot.

Export the client certificate, chain, and private key as a password-protected
PKCS#12 bundle. Open **Nino audio** under the Nino filter in Sirena One or on
Studio's Connect page. Enter the robot's address and choose the WAV file, the
robot-signing CA certificate (DER on iOS), and the client identity. Enter the
identity password and select **Play on Nino**.

In enrolled builds, the app endpoint is `wss://<robot>:7777/ws` with mutual
TLS. The same listener serves authenticated status and single-frame JPEG
snapshots if the camera starts. This replaces the legacy local HTTP listener.
The preview requests those snapshots periodically. Existing BLE and outbound
server configuration are separate. Builds without the
enrollment directory keep the legacy listener and cannot use this panel.
This development enrollment is manual. The broader Nino app plan covers
production pairing and the rest of Sirena Link support.

The panel also opens a pose-file editor on both platforms. It reads and edits
the firmware's text pose format and exchanges 20-servo action links. The
editor checks file structure and tick ranges. Its output needs the robot's
posture, calibration and motion safety checks before physical execution.

## Hardware acceptance

Check certificate refusal for an untrusted client and an incorrect robot
address before testing audio. Test a short WAV and a long stereo track, pause
and resume, change volume, stop mid-track, and disconnect Wi-Fi while playing.
Check that the firmware finishes the last buffered audio at end of file and
that another client cannot take an active playback session.
