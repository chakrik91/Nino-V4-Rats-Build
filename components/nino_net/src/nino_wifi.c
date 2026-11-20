/*
 * Nino's network services on top of sirena_net.
 *
 * sirena_net owns the radio, as on Perro and Twist: BLE setup, the SA hotspot
 * and the home network (HN). sirena_link owns port 80 (ws://<ip>/ws). This file
 * adds what only Nino has: mDNS _nino._tcp, the media server (TLS, port 7777)
 * and the device name and speaker volume kept in NVS. The voice link asks
 * nino_wifi_sta_ready() before it dials out, so it waits for a home network.
 */
#include "nino_net_priv.h"

#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_app_desc.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "mdns.h"
#include "nvs.h"
#include "sirena_net.h"

static const char *TAG = "nino_net";

#define NVS_NS "wifi_cfg"

static SemaphoreHandle_t s_lock;
static bool s_started;
static bool s_mdns_up;

static char s_name[49] = "Nino";
static char s_host[16] = "nino";
static char s_fw[32] = "0.0.0";
static int s_volume = -1;

static esp_err_t nvs_put_str(const char *key, const char *value)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NS, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        return err;
    }
    err = nvs_set_str(handle, key, value);
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);
    return err;
}

static esp_err_t nvs_put_i32(const char *key, int32_t value)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NS, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        return err;
    }
    err = nvs_set_i32(handle, key, value);
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);
    return err;
}

/* Firmware before 0.9 kept home Wi-Fi in this namespace. Hand it to sirena_net
 * once, so an updated robot stays on its network. sirena_net saves it only
 * after DHCP succeeds; if it fails, the robot keeps its hotspot and BLE setup. */
#define MOVED_KEY "hn_moved"

/* Marks the move done once sirena_net is on a home network. */
static void on_net_status(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    (void)base;
    const sirena_net_status_t *status = data;
    if (id != SIRENA_NET_EVENT_STATUS || status == NULL ||
        status->mode != SIRENA_NET_MODE_HN || status->state != SIRENA_NET_CONNECTED) {
        return;
    }
    nvs_handle_t handle;
    if (nvs_open(NVS_NS, NVS_READWRITE, &handle) == ESP_OK) {
        nvs_set_u8(handle, MOVED_KEY, 1);
        nvs_commit(handle);
        nvs_close(handle);
    }
}

static void migrate_home_wifi(void)
{
    nvs_handle_t handle;
    if (nvs_open(NVS_NS, NVS_READONLY, &handle) != ESP_OK) {
        return;
    }
    char ssid[33] = { 0 };
    char pass[65] = { 0 };
    size_t ssid_len = sizeof ssid;
    size_t pass_len = sizeof pass;
    uint8_t done = 0;
    bool have = nvs_get_u8(handle, MOVED_KEY, &done) != ESP_OK &&
                nvs_get_str(handle, "sta_ssid", ssid, &ssid_len) == ESP_OK && ssid[0] != '\0';
    if (have && nvs_get_str(handle, "sta_pass", pass, &pass_len) != ESP_OK) {
        pass[0] = '\0';
    }
    nvs_close(handle);
    if (!have) {
        return;
    }
    esp_event_handler_register(SIRENA_NET_EVENT, SIRENA_NET_EVENT_STATUS, on_net_status, NULL);

    /* sirena_net reports its boot mode a moment after it starts. */
    sirena_net_status_t status = { 0 };
    for (int i = 0; i < 50 && (sirena_net_get_status(&status) != ESP_OK || status.mode == 0); i++) {
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    if (status.mode == SIRENA_NET_MODE_HN) {
        /* sirena_net already has a home network of its own. */
        on_net_status(NULL, SIRENA_NET_EVENT, SIRENA_NET_EVENT_STATUS,
                      &(sirena_net_status_t){.mode = SIRENA_NET_MODE_HN, .state = SIRENA_NET_CONNECTED});
    } else {
        esp_err_t err = sirena_net_set_hn(ssid, pass);
        ESP_LOGI(TAG, "moving the saved home network to sirena_net: %s", esp_err_to_name(err));
    }
    memset(pass, 0, sizeof pass);
}

/* Name and volume only. Home Wi-Fi now lives in sirena_net's own store. */
static void load_nvs(void)
{
    nvs_handle_t handle;
    if (nvs_open(NVS_NS, NVS_READONLY, &handle) != ESP_OK) {
        return;
    }
    size_t len = sizeof s_name;
    if (nvs_get_str(handle, "dev_name", s_name, &len) != ESP_OK || s_name[0] == '\0') {
        snprintf(s_name, sizeof s_name, "Nino");
    }
    int32_t volume = 0;
    if (nvs_get_i32(handle, "volume", &volume) == ESP_OK && volume >= 0 && volume <= 100) {
        s_volume = (int)volume;
    }
    nvs_close(handle);
}

static void mdns_announce(void)
{
    if (!s_mdns_up) {
        return;
    }
    mdns_hostname_set(s_host);
    mdns_instance_name_set(s_name);
    static bool announced;
    if (announced) {
        mdns_service_remove("_nino", "_tcp");
    }
    announced = true;

    mdns_txt_item_t txt[] = {
        {"device", "nino"},
        {"control", "ws:80/ws"},
        {"media", "wss:7777/ws"},
        {"ble_name", sirena_net_device_name()},
    };
    esp_err_t err = mdns_service_add(s_name, "_nino", "_tcp", 80, txt, 4);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "mDNS service: %s", esp_err_to_name(err));
    }
}

static void services_start(void)
{
    uint8_t mac[6] = { 0 };
    if (esp_wifi_get_mac(WIFI_IF_STA, mac) == ESP_OK) {
        snprintf(s_host, sizeof s_host, "nino-%02x%02x", mac[4], mac[5]);
    }

    esp_err_t err = mdns_init();
    if (err == ESP_OK) {
        s_mdns_up = true;
        mdns_announce();
        ESP_LOGI(TAG, "mDNS %s.local", s_host);
    } else {
        ESP_LOGW(TAG, "mDNS did not start: %s", esp_err_to_name(err));
    }

    /* The media server listens on every interface, so it serves the hotspot
     * and the home network alike. */
    err = nino_media_key_start();
    if (err == ESP_OK) {
        err = nino_http_start();
    }
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "media server on port 7777");
    } else if (err != ESP_ERR_NOT_SUPPORTED) {
        ESP_LOGW(TAG, "media server did not start: %s", esp_err_to_name(err));
    }
}

void nino_bot_info(nino_bot_info_t *out)
{
    if (out == NULL) {
        return;
    }
    memset(out, 0, sizeof *out);
    snprintf(out->firmware, sizeof out->firmware, "%s", s_fw);
    out->volume = s_volume >= 0 ? s_volume : 80;

    if (s_lock != NULL && xSemaphoreTake(s_lock, pdMS_TO_TICKS(200)) == pdTRUE) {
        snprintf(out->name, sizeof out->name, "%s", s_name);
        snprintf(out->mdns_host, sizeof out->mdns_host, "%s.local", s_host);
        if (s_volume >= 0) {
            out->volume = s_volume;
        }
        xSemaphoreGive(s_lock);
    } else {
        snprintf(out->name, sizeof out->name, "Nino");
        snprintf(out->mdns_host, sizeof out->mdns_host, "nino.local");
    }

    sirena_net_status_t net;
    out->wifi_state = NINO_WIFI_IDLE;
    if (sirena_net_get_status(&net) == ESP_OK) {
        snprintf(out->ssid, sizeof out->ssid, "%s", net.ssid);
        snprintf(out->ip, sizeof out->ip, "%s", net.ip);
        out->connected = net.state == SIRENA_NET_CONNECTED || net.state == SIRENA_NET_SA_ACTIVE;
        out->wifi_state = net.state == SIRENA_NET_CONNECTING ? NINO_WIFI_CONNECTING
                          : net.state == SIRENA_NET_FAILED   ? NINO_WIFI_FAILED
                                                             : NINO_WIFI_CONNECTED;
    }

    int live = nino_stream_get_volume();
    if (live >= 0) {
        out->volume = live;
    }
}

/* Same path as BLE setup: sirena_net saves the details once DHCP succeeds. */
esp_err_t nino_wifi_apply(const char *ssid, const char *password)
{
    return sirena_net_set_hn(ssid, password != NULL ? password : "");
}

esp_err_t nino_device_name_set(const char *name)
{
    if (name == NULL || name[0] == '\0' || strlen(name) > 48 || s_lock == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    esp_err_t err = nvs_put_str("dev_name", name);
    if (err != ESP_OK) {
        return err;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    snprintf(s_name, sizeof s_name, "%s", name);
    xSemaphoreGive(s_lock);
    mdns_announce();
    ESP_LOGI(TAG, "device name %s", name);
    return ESP_OK;
}

static void format_mac(char out[13])
{
    uint8_t mac[6] = { 0 };
    if (s_started) {
        esp_wifi_get_mac(WIFI_IF_STA, mac);
    }
    snprintf(out, 13, "%02x%02x%02x%02x%02x%02x",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

void nino_wifi_sta_mac_hex(char out[13])
{
    if (out == NULL) {
        return;
    }
    format_mac(out);
}

/* True on a home network with an address: the voice server is out there. */
bool nino_wifi_sta_ready(char mac_hex[13])
{
    sirena_net_status_t net;
    bool ready = sirena_net_get_status(&net) == ESP_OK &&
                 net.mode == SIRENA_NET_MODE_HN && net.state == SIRENA_NET_CONNECTED &&
                 net.ip[0] != '\0';
    if (mac_hex != NULL) {
        format_mac(mac_hex);
    }
    if (!ready || mac_hex == NULL) {
        return ready;
    }
    for (int i = 0; i < 12; i++) {
        if (mac_hex[i] != '0') {
            return true;
        }
    }
    return false;
}

esp_err_t nino_volume_set(int volume)
{
    if (volume < 0 || volume > 100) {
        return ESP_ERR_INVALID_ARG;
    }
    esp_err_t err = nvs_put_i32("volume", volume);
    if (err != ESP_OK) {
        return err;
    }
    if (s_lock != NULL) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_volume = volume;
        xSemaphoreGive(s_lock);
    } else {
        s_volume = volume;
    }
    nino_stream_set_volume(volume);
    return ESP_OK;
}

/* Call after sirena_net_start(): it has set up the interfaces and the radio. */
void nino_net_start(void)
{
    if (s_started) {
        return;
    }
    nino_stream_prepare();

    const esp_app_desc_t *app = esp_app_get_description();
    if (app != NULL && app->version[0] != '\0') {
        snprintf(s_fw, sizeof s_fw, "%s", app->version);
    }

    s_lock = xSemaphoreCreateMutex();
    if (s_lock == NULL) {
        ESP_LOGE(TAG, "network lock was not created");
        return;
    }
    s_started = true;

    load_nvs();
    migrate_home_wifi();
    if (s_volume >= 0) {
        nino_stream_set_volume(s_volume);
    }
    services_start();
}
