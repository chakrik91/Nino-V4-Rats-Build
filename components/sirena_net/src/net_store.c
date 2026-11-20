#include <string.h>
#include "nvs.h"
#include "net_private.h"

/* One blob makes mode + credentials one NVS update. Do not log its contents. */
typedef struct {
    uint32_t version;
    uint32_t mode;
    net_credentials_t home;
} stored_t;

esp_err_t net_store_load(net_credentials_t *home, sirena_net_mode_t *mode)
{
    memset(home, 0, sizeof(*home));
    *mode = SIRENA_NET_MODE_SA;
    nvs_handle_t h;
    esp_err_t err = nvs_open("sirena_net", NVS_READONLY, &h);
    if (err == ESP_ERR_NVS_NOT_FOUND) return ESP_OK;
    if (err != ESP_OK) return err;
    stored_t value = {0};
    size_t size = sizeof(value);
    err = nvs_get_blob(h, "settings", &value, &size);
    nvs_close(h);
    if (err == ESP_ERR_NVS_NOT_FOUND) return ESP_OK;
    if (err != ESP_OK) return err;
    if (size != sizeof(value) || value.version != 1 ||
        (value.mode != SIRENA_NET_MODE_SA && value.mode != SIRENA_NET_MODE_HN) ||
        !memchr(value.home.ssid, 0, sizeof(value.home.ssid)) ||
        !memchr(value.home.password, 0, sizeof(value.home.password))) {
        return ESP_ERR_INVALID_STATE;
    }
    *home = value.home;
    *mode = value.mode;
    return ESP_OK;
}

esp_err_t net_store_save(const net_credentials_t *home, sirena_net_mode_t mode)
{
    stored_t value = {.version = 1, .mode = mode, .home = *home};
    nvs_handle_t h;
    esp_err_t err = nvs_open("sirena_net", NVS_READWRITE, &h);
    if (err != ESP_OK) return err;
    err = nvs_set_blob(h, "settings", &value, sizeof(value));
    if (err == ESP_OK) err = nvs_commit(h);
    nvs_close(h);
    memset(&value, 0, sizeof(value));
    return err;
}
