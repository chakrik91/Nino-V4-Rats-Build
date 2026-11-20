/*
 * Saved Wi-Fi credentials, STA join, and mDNS _nino._tcp on port 80.
 * The radio work runs on HP0. The event handler only records state.
 */
#include "nino_net_priv.h"

#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/task.h"
#include "esp_app_desc.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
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

static SemaphoreHandle_t s_lock;
static EventGroupHandle_t s_events;
static esp_timer_handle_t s_retry;
static esp_netif_t *s_netif;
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

    if (ssid[0] == '\0') {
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
        return;
    }
    if (!s_wifi_started) {
        err = esp_wifi_start();
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "Wi-Fi start: %s", esp_err_to_name(err));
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
    err = esp_wifi_connect();
    if (err != ESP_OK && err != ESP_ERR_WIFI_CONN) {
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
    if (s_netif == NULL) {
        ESP_LOGE(TAG, "STA interface was not created");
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
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));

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

static void net_task(void *arg)
{
    (void)arg;
    nino_ble_start();
    bool wifi_up = wifi_hw_init();
    if (wifi_up && s_ssid[0] != '\0') {
        xEventGroupSetBits(s_events, NET_APPLY);
    } else if (!wifi_up) {
        ESP_LOGW(TAG, "Wi-Fi radio is not up yet");
    }

    while (true) {
        EventBits_t bits = xEventGroupWaitBits(s_events, NET_APPLY | NET_GOT_IP | NET_RETRY,
                                                pdTRUE, pdFALSE, portMAX_DELAY);
        if (!wifi_up) {
            wifi_up = wifi_hw_init();
            if (!wifi_up) {
                continue;
            }
        }
        if (bits & (NET_APPLY | NET_RETRY)) {
            sta_connect();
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
    nino_ble_set_wifi(NINO_WIFI_CONNECTING, false, "");
    xEventGroupSetBits(s_events, NET_APPLY);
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
