/*
 * Wi-Fi on the ESP32-C6, driven through esp_wifi_remote + ESP-Hosted. The normal
 * esp_wifi API is used; calls are forwarded to the C6 over SDIO.
 */
#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#include "esp_check.h"
#include "esp_event.h"
#include "esp_hosted.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "net_private.h"
#include "sdkconfig.h"

static const char *TAG = "sirena_wifi";

#define SCAN_LOG_MAX 10
static esp_netif_t *s_sta;
static bool s_started;
// Set from events so the manager can poll without an SDIO round trip to the C6.
static volatile bool s_sta_has_ip;

static void on_wifi_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    switch (id) {
    case WIFI_EVENT_STA_DISCONNECTED:
    case WIFI_EVENT_STA_STOP:
        s_sta_has_ip = false;
        break;
    case WIFI_EVENT_AP_START:
        ESP_LOGI(TAG, "SA hotspot is up");
        break;
    case WIFI_EVENT_AP_STACONNECTED: {
        const wifi_event_ap_staconnected_t *e = data;
        ESP_LOGI(TAG, "device joined SA: " MACSTR, MAC2STR(e->mac));
        break;
    }
    case WIFI_EVENT_AP_STADISCONNECTED: {
        const wifi_event_ap_stadisconnected_t *e = data;
        ESP_LOGI(TAG, "device left SA: " MACSTR, MAC2STR(e->mac));
        break;
    }
    default:
        break;
    }
}

static void on_ip_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    switch (id) {
    case IP_EVENT_AP_STAIPASSIGNED: {
        const ip_event_ap_staipassigned_t *e = data;
        ESP_LOGI(TAG, "gave " IPSTR " to a device on SA", IP2STR(&e->ip));
        break;
    }
    case IP_EVENT_STA_GOT_IP:
        s_sta_has_ip = true;
        break;
    case IP_EVENT_STA_LOST_IP:
        s_sta_has_ip = false;
        break;
    default:
        break;
    }
}

esp_err_t net_wifi_init(void)
{
    ESP_RETURN_ON_ERROR(esp_netif_init(), TAG, "netif init");
    esp_err_t err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        return err;
    }

    if (!esp_netif_create_default_wifi_ap()) return ESP_ERR_NO_MEM;
    s_sta = esp_netif_create_default_wifi_sta();
    if (!s_sta) return ESP_ERR_NO_MEM;

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_RETURN_ON_ERROR(esp_wifi_init(&cfg), TAG, "esp_wifi_init (is the C6 answering?)");
    ESP_RETURN_ON_ERROR(esp_wifi_set_storage(WIFI_STORAGE_RAM), TAG, "set storage");

    ESP_RETURN_ON_ERROR(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, on_wifi_event, NULL),
                        TAG, "wifi events");
    ESP_RETURN_ON_ERROR(esp_event_handler_register(IP_EVENT, ESP_EVENT_ANY_ID, on_ip_event, NULL),
                        TAG, "ip events");
    return ESP_OK;
}

void net_wifi_log_coprocessor(void)
{
    ESP_LOGI(TAG, "ESP-Hosted on P4: %d.%d.%d",
             ESP_HOSTED_VERSION_MAJOR_1, ESP_HOSTED_VERSION_MINOR_1, ESP_HOSTED_VERSION_PATCH_1);

#if CONFIG_SIRENA_NET_C6_LEGACY_FIRMWARE
    ESP_LOGI(TAG, "factory C6 compatibility: version RPC unavailable; using Wi-Fi + VHCI");
#else

    esp_hosted_coprocessor_fwver_t ver = {0};
    if (esp_hosted_get_coprocessor_fwversion(&ver) == 0) {
        ESP_LOGI(TAG, "ESP-Hosted on C6: %u.%u.%u",
                 (unsigned)ver.major1, (unsigned)ver.minor1, (unsigned)ver.patch1);
        if (ver.major1 != ESP_HOSTED_VERSION_MAJOR_1) {
            ESP_LOGW(TAG, "C6 firmware major version differs from the P4 side; update the C6");
        }
    } else {
        ESP_LOGW(TAG, "could not read the C6 firmware version");
    }

    uint32_t chip_id = 0;
    char target[16] = {0};
    if (esp_hosted_get_cp_info(&chip_id, target, sizeof(target)) == 0) {
        ESP_LOGI(TAG, "co-processor: %s (chip id %" PRIu32 ")", target, chip_id);
    }
#endif
}

esp_err_t net_wifi_start_sa(const char *ssid)
{
    size_t password_len = strlen(CONFIG_SIRENA_NET_SA_PASSWORD);
    if (password_len < 8 || password_len > 63) return ESP_ERR_INVALID_ARG;
    s_sta_has_ip = false;
    if (s_started) {
        ESP_RETURN_ON_ERROR(esp_wifi_stop(), TAG, "stop previous mode");
        s_started = false;
    }
    wifi_config_t ap = {0};
    ap.ap.ssid_len = strnlen(ssid, sizeof(ap.ap.ssid));
    memcpy(ap.ap.ssid, ssid, ap.ap.ssid_len);
    strlcpy((char *)ap.ap.password, CONFIG_SIRENA_NET_SA_PASSWORD, sizeof(ap.ap.password));
    ap.ap.channel = CONFIG_SIRENA_NET_SA_CHANNEL;
    ap.ap.max_connection = CONFIG_SIRENA_NET_SA_MAX_CLIENTS;
    ap.ap.authmode = WIFI_AUTH_WPA2_PSK;

    // AP+STA: the hotspot serves the app, the idle station side is used for scans.
    ESP_RETURN_ON_ERROR(esp_wifi_set_mode(WIFI_MODE_APSTA), TAG, "set mode");
    ESP_RETURN_ON_ERROR(esp_wifi_set_config(WIFI_IF_AP, &ap), TAG, "set AP config");
    ESP_RETURN_ON_ERROR(esp_wifi_start(), TAG, "start");
    s_started = true;

    ESP_LOGI(TAG, "SA hotspot \"%s\" on channel %d, WPA2", ssid, ap.ap.channel);
    return ESP_OK;
}

esp_err_t net_wifi_start_hn(const net_credentials_t *home)
{
    s_sta_has_ip = false;
    if (s_started) {
        ESP_RETURN_ON_ERROR(esp_wifi_stop(), TAG, "stop previous mode");
        s_started = false;
    }
    wifi_config_t sta = {0};
    memcpy(sta.sta.ssid, home->ssid, strlen(home->ssid));
    memcpy(sta.sta.password, home->password, strlen(home->password));
    sta.sta.pmf_cfg.capable = true;
    ESP_RETURN_ON_ERROR(esp_wifi_set_mode(WIFI_MODE_STA), TAG, "set station mode");
    esp_err_t err = esp_wifi_set_config(WIFI_IF_STA, &sta);
    memset(&sta, 0, sizeof(sta));
    ESP_RETURN_ON_ERROR(err, TAG, "station config");
    ESP_RETURN_ON_ERROR(esp_wifi_start(), TAG, "start station");
    /* Modem sleep holds each reply until the next beacon (about 100 ms);
     * a robot under live control answers at once instead. */
    esp_wifi_set_ps(WIFI_PS_NONE);
    s_started = true;
    return esp_wifi_connect();
}

esp_err_t net_wifi_reconnect(void)
{
    esp_wifi_disconnect();
    return esp_wifi_connect();
}

bool net_wifi_connected(char *ip, size_t size, int8_t *rssi)
{
    esp_netif_ip_info_t info;
    if (!s_sta_has_ip || !esp_netif_is_netif_up(s_sta) ||
        esp_netif_get_ip_info(s_sta, &info) != ESP_OK || !info.ip.addr) return false;
    snprintf(ip, size, IPSTR, IP2STR(&info.ip));
    // Only asked once there is an IP; asking while unassociated just returns NOT_CONNECT.
    if (rssi) {
        wifi_ap_record_t ap;
        *rssi = esp_wifi_sta_get_ap_info(&ap) == ESP_OK ? ap.rssi : 0;
    }
    return true;
}

void net_wifi_scan_and_log(void)
{
    esp_err_t err = esp_wifi_scan_start(NULL, true);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "scan failed: %s", esp_err_to_name(err));
        return;
    }

    uint16_t found = 0;
    esp_wifi_scan_get_ap_num(&found);
    wifi_ap_record_t records[SCAN_LOG_MAX];
    uint16_t count = SCAN_LOG_MAX;
    esp_wifi_scan_get_ap_records(&count, records);

    ESP_LOGI(TAG, "scan found %u networks, strongest %u:", found, count);
    for (int i = 0; i < count; i++) {
        ESP_LOGI(TAG, "  %-32s ch %2d  %4d dBm", (const char *)records[i].ssid,
                 records[i].primary, records[i].rssi);
    }
}
