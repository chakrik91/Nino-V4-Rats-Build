#pragma once

#include "esp_err.h"
#include "sirena_net.h"

typedef struct {
    char ssid[33];
    char password[64];
} net_credentials_t;

esp_err_t net_store_load(net_credentials_t *home, sirena_net_mode_t *mode);
esp_err_t net_store_save(const net_credentials_t *home, sirena_net_mode_t mode);
esp_err_t net_manager_start(const char *name);
esp_err_t net_wifi_start_hn(const net_credentials_t *home);
esp_err_t net_wifi_reconnect(void);
bool net_wifi_connected(char *ip, size_t size, int8_t *rssi);

esp_err_t net_wifi_init(void);
void net_wifi_log_coprocessor(void);
esp_err_t net_wifi_start_sa(const char *ssid);
void net_wifi_scan_and_log(void);

esp_err_t net_ble_start(const char *name);
esp_err_t net_gatt_init(void);
struct ble_gap_event;
void net_gatt_gap(struct ble_gap_event *event);
void net_gatt_status(void);
