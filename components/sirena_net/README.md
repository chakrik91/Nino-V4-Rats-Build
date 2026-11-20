# `sirena_net`

Wi-Fi and BLE for the robot: its own hotspot (SA) or a home network (HN), the BLE setup service apps pair with, and network status events.

- **Runs on:** HP0.
- **Shared:** the same component is on every robot branch. It is advised to keep it identical; shared changes are synced across robots.
- **State:** working code.

## `include/sirena_net.h`

Sirena network: the connection layer shared by every robot.

| Function | What it does |
| --- | --- |
| `esp_err_t sirena_net_set_hn(const char *ssid, const char *password)` | Commands are queued; ESP_OK means accepted, completion comes through events. |
| `esp_err_t sirena_net_go_sa(void)` | Switches to the robot's own hotspot (queued). |
| `esp_err_t sirena_net_retry_hn(void)` | Tries the saved home network again (queued). |
| `esp_err_t sirena_net_forget_hn(void)` | Forgets the saved home network and starts the hotspot (queued). |
| `esp_err_t sirena_net_get_status(sirena_net_status_t *status)` | Copies the current mode, state, SSID, IP, RSSI and last error. |
| `esp_err_t sirena_net_start(void)` | Bring up the radio: connect to the C6, log its firmware version, start the saved home network (or SA hotspot), and start BLE advertising. |
| `const char *sirena_net_device_name(void)` | Name used for both BLE and the SA hotspot, e.g. "Sirena-Nino-9C66". |
| `sirena_net_mode_t sirena_net_mode(void)` | Current network mode. |
| `const char *sirena_net_control_token(void)` | Key the app must present on the Wi-Fi control channel: 32 hex characters, new on every boot. |

## Settings (`idf.py menuconfig`)

| Option | Meaning |
| --- | --- |
| `CONFIG_SIRENA_NET_C6_LEGACY_FIRMWARE` | Use the factory C6 boot-enabled BLE controller |
| `CONFIG_SIRENA_NET_DEV_CONSOLE` | Enable development serial network commands |
| `CONFIG_SIRENA_NET_HN_TIMEOUT_MS` | Home network connection deadline (ms) |
| `CONFIG_SIRENA_NET_HN_ATTEMPTS` | Home network connection attempts per deadline |
| `CONFIG_SIRENA_NET_SA_PASSWORD` | SA hotspot password |
| `CONFIG_SIRENA_NET_SA_CHANNEL` | SA hotspot channel |
| `CONFIG_SIRENA_NET_SA_MAX_CLIENTS` | Maximum devices on the SA hotspot |

## Files

| File | Role |
| --- | --- |
| `CMakeLists.txt` | Build entry |
| `Kconfig` | Settings |
| `include/sirena_net.h` | Public header |
| `src/net.c` | Code |
| `src/net_ble.c` | Code |
| `src/net_gatt.c` | Code |
| `src/net_manager.c` | Code |
| `src/net_private.h` | Internal header |
| `src/net_store.c` | Code |
| `src/net_wifi.c` | Code |

## Depends on

- Components: `esp_event`

## Rule

Keep BLE for network setup only; robot control goes over Wi-Fi or USB.
