/*
 * Sirena network: the connection layer shared by every robot.
 *
 * BLE is for setup only (is the robot on, send home Wi-Fi details, switch
 * SA <-> HN). Wi-Fi is the only wireless control path (sirena_link).
 *   SA = the robot's own hotspot, no router needed
 *   HN = the robot joins a home or lab router
 * Wi-Fi and BLE both come from the ESP32-C6 on the dev kit, through ESP-Hosted.
 */
#pragma once

#include "esp_err.h"
#include "esp_event.h"
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    SIRENA_NET_MODE_SA = 1,
    SIRENA_NET_MODE_HN = 2,
} sirena_net_mode_t;

typedef enum {
    SIRENA_NET_CONNECTING,
    SIRENA_NET_CONNECTED,
    SIRENA_NET_SA_ACTIVE,
    SIRENA_NET_FAILED,
} sirena_net_state_t;

typedef struct {
    sirena_net_mode_t mode;
    sirena_net_state_t state;
    char ssid[33];
    char ip[16];
    int8_t rssi;
    esp_err_t error;
} sirena_net_status_t;

ESP_EVENT_DECLARE_BASE(SIRENA_NET_EVENT);
enum {
    SIRENA_NET_EVENT_STATUS,    /* event data: sirena_net_status_t */
    SIRENA_NET_EVENT_LINK_LOST, /* behaviour layer must enter its safe state */
};

/** Commands are queued; ESP_OK means accepted, completion comes through events.
 * Credentials are saved only after DHCP succeeds. Password may be empty (open AP)
 * or 8..63 bytes. SSID must be 1..32 bytes. */
esp_err_t sirena_net_set_hn(const char *ssid, const char *password);
esp_err_t sirena_net_go_sa(void);
esp_err_t sirena_net_retry_hn(void);
esp_err_t sirena_net_forget_hn(void);
esp_err_t sirena_net_get_status(sirena_net_status_t *status);

/**
 * Bring up the radio: connect to the C6, log its firmware version, start the
 * saved home network (or SA hotspot), and start BLE advertising.
 * Call once after NVS is initialised.
 */
esp_err_t sirena_net_start(void);

/** Name used for BLE and the SA hotspot: Sirena-<Type>-<R or P><last 4 hex digits of the MAC>. */
const char *sirena_net_device_name(void);

/** Current network mode. */
sirena_net_mode_t sirena_net_mode(void);

/**
 * Optional. A robot that gives the app a key for its own Wi-Fi services sets
 * this. The app reads the result as JSON from the app-key characteristic,
 * which is readable only on a PIN-paired, encrypted link. fill writes up to
 * cap bytes and returns the length, or 0 when there is no key.
 */
void sirena_net_set_app_key(size_t (*fill)(char *json, size_t cap));

#ifdef __cplusplus
}
#endif
