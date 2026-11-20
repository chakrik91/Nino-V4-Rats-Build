/*
 * Saved Wi-Fi credentials, STA join, and mDNS _nino._tcp on port 80.
 * The radio work runs on HP0. The event handler only records state.
 */
#include "nino_net_priv.h"

#include <stdio.h>
#include <string.h>
#include <strings.h>

#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/task.h"
#include "esp_app_desc.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "mdns.h"
#include "nvs.h"
#include "nvs_flash.h"

static const char *TAG = "nino_net";

#define NVS_NS "wifi_cfg"
#define NET_APPLY (1u << 0)
#define NET_GOT_IP (1u << 1)
#define NET_RETRY (1u << 2)

/* Same softAP as the reference console. */
#define WIFI_AP_SSID "ESP32_P4_CAM"
#define WIFI_AP_PASS "12345678"

static SemaphoreHandle_t s_lock;
static EventGroupHandle_t s_events;
static esp_timer_handle_t s_retry;
static esp_netif_t *s_netif;
static esp_netif_t *s_ap_netif;
static wifi_mode_t s_mode = WIFI_MODE_STA;
static bool s_user_hold;
static bool s_joining;
static int64_t s_join_us;
static bool s_started;
static bool s_hw;
static bool s_wifi_started;
static bool s_http_up;
static bool s_mdns_up;

static char s_ssid[33];
static char s_pass[65];
static char s_name[49] = "Nino";
static char s_ip[16];
static char s_host[16] = "nino";
static char s_fw[32] = "0.6.0";
static int s_volume = -1;
static int s_wifi_state = NINO_WIFI_IDLE;
static bool s_connected;
static int s_fail_streak;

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

static esp_err_t nvs_put_u8(const char *key, uint8_t value)
{
    nvs_handle_t handle;
    esp_err_t err = nvs_open(NVS_NS, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        return err;
    }
    err = nvs_set_u8(handle, key, value);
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

static void load_nvs(void)
{
    nvs_handle_t handle;
    if (nvs_open(NVS_NS, NVS_READONLY, &handle) != ESP_OK) {
        return;
    }

    size_t len = sizeof s_ssid;
    if (nvs_get_str(handle, "sta_ssid", s_ssid, &len) != ESP_OK) {
        s_ssid[0] = '\0';
    }
    len = sizeof s_pass;
    if (nvs_get_str(handle, "sta_pass", s_pass, &len) != ESP_OK) {
        s_pass[0] = '\0';
    }
    len = sizeof s_name;
    if (nvs_get_str(handle, "dev_name", s_name, &len) != ESP_OK || s_name[0] == '\0') {
        snprintf(s_name, sizeof s_name, "Nino");
    }
    int32_t volume = 0;
    if (nvs_get_i32(handle, "volume", &volume) == ESP_OK && volume >= 0 && volume <= 100) {
        s_volume = (int)volume;
    }
    uint8_t mode = 0;
    if (nvs_get_u8(handle, "wifi_mode", &mode) == ESP_OK &&
        (mode == WIFI_MODE_STA || mode == WIFI_MODE_AP || mode == WIFI_MODE_APSTA)) {
        s_mode = (wifi_mode_t)mode;
    }
    nvs_close(handle);

    if (s_ssid[0] != '\0') {
        s_wifi_state = NINO_WIFI_CONNECTING;
    }
}

static void mdns_announce(void)
{
    if (!s_mdns_up) {
        return;
    }
    mdns_hostname_set(s_host);
    mdns_instance_name_set(s_name);
    mdns_service_remove("_nino", "_tcp");

    mdns_txt_item_t txt[] = {
        {"device", "nino"},
        {"transport", "http"},
        {"audio", "ws"},
        {"audio_path", "/ws/audio-stream"},
        {"pcm_rate", "22050"},
        {"ble_name", "PROV_NINO"},
    };
    esp_err_t err = mdns_service_add(s_name, "_nino", "_tcp", 80, txt, 6);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "mDNS service: %s", esp_err_to_name(err));
    }
}

static void services_start(void)
{
    if (!s_mdns_up) {
        esp_err_t err = mdns_init();
        if (err == ESP_OK) {
            s_mdns_up = true;
            mdns_announce();
            ESP_LOGI(TAG, "mDNS %s.local", s_host);
        } else {
            ESP_LOGW(TAG, "mDNS did not start: %s", esp_err_to_name(err));
        }
    }
    if (!s_http_up) {
        if (nino_http_start() == ESP_OK) {
            s_http_up = true;
            ESP_LOGI(TAG, "HTTP on port 80 at %s", s_ip);
        }
    }
}

static void sta_connect(void)
{
    char ssid[33];
    char pass[65];

    if (s_lock == NULL) {
        return;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    memcpy(ssid, s_ssid, sizeof ssid);
    memcpy(pass, s_pass, sizeof pass);
    xSemaphoreGive(s_lock);

    if (ssid[0] == '\0' || s_user_hold || s_mode == WIFI_MODE_AP) {
        return;
    }

    wifi_config_t cfg = { 0 };
    memcpy(cfg.sta.ssid, ssid, strlen(ssid));
    memcpy(cfg.sta.password, pass, strlen(pass));
    cfg.sta.threshold.authmode = pass[0] ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;
    cfg.sta.pmf_cfg.capable = true;
    cfg.sta.pmf_cfg.required = false;
    cfg.sta.sae_pwe_h2e = WPA3_SAE_PWE_BOTH;

    esp_err_t err = esp_wifi_set_config(WIFI_IF_STA, &cfg);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Wi-Fi config: %s", esp_err_to_name(err));
        s_joining = false;
        return;
    }
    if (!s_wifi_started) {
        err = esp_wifi_start();
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "Wi-Fi start: %s", esp_err_to_name(err));
            s_joining = false;
            return;
        }
        s_wifi_started = true;
        esp_wifi_set_ps(WIFI_PS_NONE);
    } else {
        esp_wifi_disconnect();
    }

    if (s_netif != NULL) {
        esp_netif_set_hostname(s_netif, s_host);
    }
    ESP_LOGI(TAG, "Wi-Fi connecting to %s", ssid);
    s_joining = true;
    s_join_us = esp_timer_get_time();
    err = esp_wifi_connect();
    if (err != ESP_OK && err != ESP_ERR_WIFI_CONN) {
        s_joining = false;
        ESP_LOGW(TAG, "Wi-Fi connect: %s", esp_err_to_name(err));
    }
}

static void retry_timer(void *arg)
{
    (void)arg;
    if (s_events != NULL) {
        xEventGroupSetBits(s_events, NET_RETRY);
    }
}

static void wifi_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        const wifi_event_sta_disconnected_t *disc = data;
        s_joining = false;
        if (disc->reason == WIFI_REASON_ASSOC_LEAVE) {
            return;
        }
        s_fail_streak++;
        bool auth = disc->reason == WIFI_REASON_AUTH_FAIL ||
                    disc->reason == WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT ||
                    disc->reason == WIFI_REASON_HANDSHAKE_TIMEOUT ||
                    disc->reason == WIFI_REASON_NO_AP_FOUND_IN_AUTHMODE_THRESHOLD ||
                    disc->reason == WIFI_REASON_CONNECTION_FAIL;
        int state = (auth || s_fail_streak >= 4) ? NINO_WIFI_FAILED : NINO_WIFI_CONNECTING;

        if (s_lock != NULL) {
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_connected = false;
            s_ip[0] = '\0';
            s_wifi_state = state;
            xSemaphoreGive(s_lock);
        }
        nino_ble_set_wifi(state, false, "");
        ESP_LOGW(TAG, "Wi-Fi dropped, reason %d", disc->reason);
        if (s_retry != NULL) {
            esp_timer_stop(s_retry);
            esp_timer_start_once(s_retry, 5 * 1000000);
        }
        return;
    }

    if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        const ip_event_got_ip_t *event = data;
        char ip[16];
        snprintf(ip, sizeof ip, IPSTR, IP2STR(&event->ip_info.ip));
        s_fail_streak = 0;
        s_joining = false;
        if (s_lock != NULL) {
            xSemaphoreTake(s_lock, portMAX_DELAY);
            memcpy(s_ip, ip, sizeof s_ip);
            s_connected = true;
            s_wifi_state = NINO_WIFI_CONNECTED;
            xSemaphoreGive(s_lock);
        }
        if (s_retry != NULL) {
            esp_timer_stop(s_retry);
        }
        nino_ble_set_wifi(NINO_WIFI_CONNECTED, true, ip);
        if (s_netif != NULL) {
            esp_netif_set_default_netif(s_netif);
        }
        ESP_LOGI(TAG, "Wi-Fi connected, %s", ip);
        if (s_events != NULL) {
            xEventGroupSetBits(s_events, NET_GOT_IP);
        }
    }
}

static bool wifi_hw_init(void)
{
    if (s_hw) {
        return true;
    }

    esp_err_t err = esp_netif_init();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "netif: %s", esp_err_to_name(err));
        return false;
    }
    err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "event loop: %s", esp_err_to_name(err));
        return false;
    }

    s_netif = esp_netif_create_default_wifi_sta();
    s_ap_netif = esp_netif_create_default_wifi_ap();
    if (s_netif == NULL || s_ap_netif == NULL) {
        ESP_LOGE(TAG, "Wi-Fi interface was not created");
        return false;
    }

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    err = ESP_FAIL;
    for (int attempt = 0; attempt < 10; attempt++) {
        err = esp_wifi_init(&cfg);
        if (err == ESP_OK) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(200));
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Wi-Fi init: %s", esp_err_to_name(err));
        return false;
    }

    esp_wifi_set_storage(WIFI_STORAGE_RAM);
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_event, NULL));
    ESP_ERROR_CHECK(esp_wifi_set_mode(s_mode));

    uint8_t mac[6] = { 0 };
    if (esp_wifi_get_mac(WIFI_IF_STA, mac) == ESP_OK) {
        snprintf(s_host, sizeof s_host, "nino-%02x%02x", mac[4], mac[5]);
    }
    esp_netif_set_hostname(s_netif, s_host);

    const esp_timer_create_args_t timer_args = {
        .callback = retry_timer,
        .name = "wifi_retry",
    };
    esp_timer_create(&timer_args, &s_retry);

    s_hw = true;
    ESP_LOGI(TAG, "Wi-Fi ready, host %s", s_host);
    return true;
}

static void copy_cfg(uint8_t *dst, size_t dst_len, const char *src)
{
    size_t n = src != NULL ? strlen(src) : 0;
    if (n >= dst_len) {
        n = dst_len - 1;
    }
    if (n > 0) {
        memcpy(dst, src, n);
    }
    dst[n] = 0;
}

static esp_err_t apply_radio(wifi_mode_t mode)
{
    if (!s_hw) {
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t err = ESP_OK;
    if (s_wifi_started) {
        err = esp_wifi_stop();
        if (err != ESP_OK && err != ESP_ERR_WIFI_NOT_STARTED) {
            return err;
        }
        s_wifi_started = false;
    }
    err = esp_wifi_set_mode(mode);
    if (err != ESP_OK) {
        return err;
    }

    if (mode == WIFI_MODE_AP || mode == WIFI_MODE_APSTA) {
        wifi_config_t ap = { 0 };
        copy_cfg(ap.ap.ssid, sizeof ap.ap.ssid, WIFI_AP_SSID);
        copy_cfg(ap.ap.password, sizeof ap.ap.password, WIFI_AP_PASS);
        ap.ap.ssid_len = (uint8_t)strlen(WIFI_AP_SSID);
        ap.ap.channel = 1;
        ap.ap.max_connection = 4;
        ap.ap.authmode = WIFI_AUTH_WPA2_PSK;
        err = esp_wifi_set_config(WIFI_IF_AP, &ap);
        if (err != ESP_OK) {
            return err;
        }
    }

    char ssid[33] = { 0 };
    char pass[65] = { 0 };
    if (s_lock != NULL && xSemaphoreTake(s_lock, portMAX_DELAY) == pdTRUE) {
        memcpy(ssid, s_ssid, sizeof ssid);
        memcpy(pass, s_pass, sizeof pass);
        if (mode == WIFI_MODE_AP) {
            s_connected = false;
            s_ip[0] = '\0';
        }
        xSemaphoreGive(s_lock);
    }
    if ((mode == WIFI_MODE_STA || mode == WIFI_MODE_APSTA) && ssid[0] != '\0') {
        wifi_config_t sta = { 0 };
        copy_cfg(sta.sta.ssid, sizeof sta.sta.ssid, ssid);
        copy_cfg(sta.sta.password, sizeof sta.sta.password, pass);
        sta.sta.threshold.authmode = pass[0] != '\0' ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;
        sta.sta.pmf_cfg.capable = true;
        sta.sta.pmf_cfg.required = false;
        sta.sta.sae_pwe_h2e = WPA3_SAE_PWE_BOTH;
        err = esp_wifi_set_config(WIFI_IF_STA, &sta);
        if (err != ESP_OK) {
            return err;
        }
    }

    err = esp_wifi_start();
    if (err != ESP_OK) {
        return err;
    }
    s_wifi_started = true;
    esp_wifi_set_ps(WIFI_PS_NONE);
    s_mode = mode;
    nvs_put_u8("wifi_mode", (uint8_t)mode);

    if ((mode == WIFI_MODE_STA || mode == WIFI_MODE_APSTA) && ssid[0] != '\0' && !s_user_hold) {
        vTaskDelay(pdMS_TO_TICKS(300));
        err = esp_wifi_connect();
        if (err != ESP_OK && err != ESP_ERR_WIFI_CONN) {
            ESP_LOGW(TAG, "Wi-Fi connect: %s", esp_err_to_name(err));
        }
    }
    if (mode == WIFI_MODE_AP || mode == WIFI_MODE_APSTA) {
        services_start();
    }
    ESP_LOGI(TAG, "Wi-Fi mode %s",
             mode == WIFI_MODE_AP ? "AP" : mode == WIFI_MODE_APSTA ? "AP+STA" : "STA");
    return ESP_OK;
}

static bool sta_should_join(void)
{
    bool join = false;
    if (s_lock != NULL && xSemaphoreTake(s_lock, pdMS_TO_TICKS(50)) == pdTRUE) {
        join = s_ssid[0] != '\0' && !s_connected;
        xSemaphoreGive(s_lock);
    }
    return join && !s_user_hold && s_mode != WIFI_MODE_AP;
}

static void net_task(void *arg)
{
    (void)arg;
    nino_ble_start();
    bool wifi_up = wifi_hw_init();
    if (!wifi_up) {
        ESP_LOGW(TAG, "Wi-Fi radio is not up yet");
    } else if (s_mode == WIFI_MODE_AP || s_mode == WIFI_MODE_APSTA) {
        if (apply_radio(s_mode) != ESP_OK) {
            ESP_LOGW(TAG, "Wi-Fi mode did not start");
        }
    } else if (s_ssid[0] != '\0') {
        xEventGroupSetBits(s_events, NET_APPLY);
    }

    while (true) {
        TickType_t wait = sta_should_join() ? pdMS_TO_TICKS(5000) : portMAX_DELAY;
        EventBits_t bits = xEventGroupWaitBits(s_events, NET_APPLY | NET_GOT_IP | NET_RETRY,
                                                pdTRUE, pdFALSE, wait);
        if (!wifi_up) {
            wifi_up = wifi_hw_init();
            if (!wifi_up) {
                continue;
            }
            if (s_mode == WIFI_MODE_AP || s_mode == WIFI_MODE_APSTA) {
                apply_radio(s_mode);
            } else if (s_ssid[0] != '\0') {
                bits |= NET_APPLY;
            }
        }
        if (bits & (NET_APPLY | NET_RETRY)) {
            sta_connect();
        } else if (sta_should_join()) {
            int64_t now = esp_timer_get_time();
            if (!s_joining || s_join_us == 0 || now - s_join_us > 20000000) {
                if (s_joining) {
                    ESP_LOGW(TAG, "Wi-Fi join timed out, trying the saved network again");
                }
                sta_connect();
            }
        }
        if (bits & NET_GOT_IP) {
            services_start();
        }
    }
}

void nino_bot_info(nino_bot_info_t *out)
{
    if (out == NULL) {
        return;
    }
    memset(out, 0, sizeof *out);
    snprintf(out->name, sizeof out->name, "Nino");
    snprintf(out->mdns_host, sizeof out->mdns_host, "nino.local");
    snprintf(out->firmware, sizeof out->firmware, "%s", s_fw);
    out->volume = s_volume >= 0 ? s_volume : 80;
    out->wifi_state = NINO_WIFI_IDLE;

    if (s_lock != NULL && xSemaphoreTake(s_lock, pdMS_TO_TICKS(200)) == pdTRUE) {
        snprintf(out->name, sizeof out->name, "%s", s_name);
        snprintf(out->ssid, sizeof out->ssid, "%s", s_ssid);
        snprintf(out->ip, sizeof out->ip, "%s", s_ip);
        snprintf(out->mdns_host, sizeof out->mdns_host, "%s.local", s_host);
        out->wifi_state = s_wifi_state;
        out->connected = s_connected;
        if (s_volume >= 0) {
            out->volume = s_volume;
        }
        xSemaphoreGive(s_lock);
    }

    int live = nino_stream_get_volume();
    if (live >= 0) {
        out->volume = live;
    }
}

esp_err_t nino_wifi_apply(const char *ssid, const char *password)
{
    if (ssid == NULL || ssid[0] == '\0' || strlen(ssid) > 32) {
        return ESP_ERR_INVALID_ARG;
    }
    if (password == NULL) {
        password = "";
    }
    if (strlen(password) > 64 || s_lock == NULL || s_events == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t err = nvs_put_str("sta_ssid", ssid);
    if (err == ESP_OK) {
        err = nvs_put_str("sta_pass", password);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "could not store Wi-Fi credentials: %s", esp_err_to_name(err));
        return err;
    }

    xSemaphoreTake(s_lock, portMAX_DELAY);
    memcpy(s_ssid, ssid, strlen(ssid) + 1);
    memcpy(s_pass, password, strlen(password) + 1);
    s_wifi_state = NINO_WIFI_CONNECTING;
    s_connected = false;
    s_ip[0] = '\0';
    xSemaphoreGive(s_lock);

    s_fail_streak = 0;
    s_user_hold = false;
    nino_ble_set_wifi(NINO_WIFI_CONNECTING, false, "");
    if (s_hw && s_mode == WIFI_MODE_AP) {
        return apply_radio(WIFI_MODE_APSTA);
    }
    xEventGroupSetBits(s_events, NET_APPLY);
    return ESP_OK;
}

esp_err_t nino_wifi_connect(const char *ssid, const char *password)
{
    return nino_wifi_apply(ssid, password);
}

esp_err_t nino_wifi_set_mode(const char *mode)
{
    if (!s_hw) {
        return ESP_ERR_INVALID_STATE;
    }
    wifi_mode_t next;
    if (mode != NULL && strcasecmp(mode, "ap") == 0) {
        next = WIFI_MODE_AP;
    } else if (mode != NULL && strcasecmp(mode, "sta") == 0) {
        next = WIFI_MODE_STA;
    } else if (mode != NULL && strcasecmp(mode, "both") == 0) {
        next = WIFI_MODE_APSTA;
    } else {
        return ESP_ERR_INVALID_ARG;
    }
    s_user_hold = next == WIFI_MODE_AP;
    if (s_retry != NULL) {
        esp_timer_stop(s_retry);
    }
    return apply_radio(next);
}

esp_err_t nino_wifi_disconnect(void)
{
    if (!s_hw || !s_wifi_started) {
        return ESP_ERR_INVALID_STATE;
    }
    s_user_hold = true;
    if (s_retry != NULL) {
        esp_timer_stop(s_retry);
    }
    if (s_lock != NULL && xSemaphoreTake(s_lock, portMAX_DELAY) == pdTRUE) {
        s_connected = false;
        s_ip[0] = '\0';
        s_wifi_state = NINO_WIFI_IDLE;
        xSemaphoreGive(s_lock);
    }
    esp_err_t err = esp_wifi_disconnect();
    if (err != ESP_OK && err != ESP_ERR_WIFI_NOT_STARTED && err != ESP_ERR_WIFI_NOT_CONNECT) {
        return err;
    }
    return ESP_OK;
}

esp_err_t nino_wifi_setup(void)
{
    esp_err_t err = nvs_put_str("sta_ssid", "");
    if (err == ESP_OK) {
        err = nvs_put_str("sta_pass", "");
    }
    if (err == ESP_OK) {
        err = nvs_put_u8("wifi_mode", (uint8_t)WIFI_MODE_AP);
    }
    if (err != ESP_OK) {
        return err;
    }
    esp_restart();
    return ESP_OK;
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
    if (s_hw) {
        esp_wifi_get_mac(WIFI_IF_STA, mac);
    }
    snprintf(out, 13, "%02x%02x%02x%02x%02x%02x",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

void nino_wifi_link_status(char *mode, size_t mode_len, char *ap_ip, size_t ap_len,
                           char *sta_ip, size_t sta_len, char *ssid, size_t ssid_len,
                           bool *sta_connected)
{
    const char *mode_str = "STA";
    char ap[16] = "0.0.0.0";
    char sta[16] = "0.0.0.0";
    char name[33] = "";
    bool up = false;

    if (s_hw) {
        wifi_mode_t radio = WIFI_MODE_STA;
        if (esp_wifi_get_mode(&radio) == ESP_OK) {
            if (radio == WIFI_MODE_AP) {
                mode_str = "AP";
            } else if (radio == WIFI_MODE_APSTA) {
                mode_str = "AP+STA";
            }
        }
        esp_netif_t *ap_if = esp_netif_get_handle_from_ifkey("WIFI_AP_DEF");
        if (ap_if != NULL) {
            esp_netif_ip_info_t info;
            if (esp_netif_get_ip_info(ap_if, &info) == ESP_OK && info.ip.addr != 0) {
                snprintf(ap, sizeof ap, IPSTR, IP2STR(&info.ip));
            }
        }
    }
    if (s_lock != NULL && xSemaphoreTake(s_lock, pdMS_TO_TICKS(200)) == pdTRUE) {
        up = s_connected;
        if (s_ip[0] != '\0') {
            snprintf(sta, sizeof sta, "%s", s_ip);
        }
        snprintf(name, sizeof name, "%s", s_ssid);
        xSemaphoreGive(s_lock);
    }
    if (mode != NULL && mode_len > 0) {
        snprintf(mode, mode_len, "%s", mode_str);
    }
    if (ap_ip != NULL && ap_len > 0) {
        snprintf(ap_ip, ap_len, "%s", ap);
    }
    if (sta_ip != NULL && sta_len > 0) {
        snprintf(sta_ip, sta_len, "%s", sta);
    }
    if (ssid != NULL && ssid_len > 0) {
        snprintf(ssid, ssid_len, "%s", name);
    }
    if (sta_connected != NULL) {
        *sta_connected = up;
    }
}

void nino_wifi_sta_mac_hex(char out[13])
{
    if (out == NULL) {
        return;
    }
    format_mac(out);
}

bool nino_wifi_sta_ready(char mac_hex[13])
{
    bool ready = false;
    if (s_lock != NULL) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        ready = s_connected && s_ip[0] != '\0';
        xSemaphoreGive(s_lock);
    }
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

void nino_net_start(void)
{
    if (s_started) {
        return;
    }
    s_started = true;
    nino_stream_prepare();

    const esp_app_desc_t *app = esp_app_get_description();
    if (app != NULL && app->version[0] != '\0') {
        snprintf(s_fw, sizeof s_fw, "%s", app->version);
    }

    s_lock = xSemaphoreCreateMutex();
    s_events = xEventGroupCreate();
    if (s_lock == NULL || s_events == NULL) {
        ESP_LOGE(TAG, "network task was not created");
        return;
    }

    load_nvs();
    if (s_volume >= 0) {
        nino_stream_set_volume(s_volume);
    }

    if (xTaskCreatePinnedToCore(net_task, "nino_net", 16384, NULL, 3, NULL, 0) != pdPASS) {
        ESP_LOGE(TAG, "network task was not created");
    }
}
