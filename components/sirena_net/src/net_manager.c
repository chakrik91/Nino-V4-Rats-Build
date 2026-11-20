#include <string.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "net_private.h"
#include "sdkconfig.h"

ESP_EVENT_DEFINE_BASE(SIRENA_NET_EVENT);
static const char *TAG = "net_manager";
typedef enum { SET_HN, GO_SA, RETRY_HN, FORGET_HN } command_kind_t;
typedef struct { command_kind_t kind; net_credentials_t home; } command_t;
static QueueHandle_t s_commands;
static SemaphoreHandle_t s_lock;
static sirena_net_status_t s_status = {.mode = SIRENA_NET_MODE_SA};
static const char *s_name;

esp_err_t sirena_net_get_status(sirena_net_status_t *status)
{
    if (!status) return ESP_ERR_INVALID_ARG;
    if (!s_lock) return ESP_ERR_INVALID_STATE;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    *status = s_status;
    xSemaphoreGive(s_lock);
    return ESP_OK;
}

static void publish(sirena_net_status_t *status)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_status = *status;
    xSemaphoreGive(s_lock);
    esp_event_post(SIRENA_NET_EVENT, SIRENA_NET_EVENT_STATUS, status, sizeof(*status), portMAX_DELAY);
    ESP_LOGI(TAG, "mode=%s state=%d ssid=%s ip=%s error=%s",
             status->mode == SIRENA_NET_MODE_HN ? "HN" : "SA", status->state,
             status->ssid, status->ip, esp_err_to_name(status->error));
}

static void link_lost(void)
{
    esp_event_post(SIRENA_NET_EVENT, SIRENA_NET_EVENT_LINK_LOST, NULL, 0, portMAX_DELAY);
}

static void start_sa(sirena_net_status_t *status, esp_err_t cause)
{
    link_lost();
    *status = (sirena_net_status_t){.mode = SIRENA_NET_MODE_SA, .error = cause};
    strlcpy(status->ssid, s_name, sizeof(status->ssid));
    esp_err_t err = net_wifi_start_sa(s_name);
    status->state = err == ESP_OK ? SIRENA_NET_SA_ACTIVE : SIRENA_NET_FAILED;
    if (err == ESP_OK) strlcpy(status->ip, "192.168.4.1", sizeof(status->ip));
    else status->error = err;
    publish(status);
}

static int64_t now_ms(void) { return esp_timer_get_time() / 1000; }

static void manager(void *arg)
{
    net_credentials_t saved = {0}, candidate = {0};
    sirena_net_mode_t boot_mode;
    sirena_net_status_t status = {0};
    esp_err_t err = net_store_load(&saved, &boot_mode);
    bool pending_save = false;
    int attempts = 0;
    int64_t deadline = 0, next_retry = 0;
    bool boot_hn = err == ESP_OK && boot_mode == SIRENA_NET_MODE_HN && saved.ssid[0];
    if (!boot_hn) {
        start_sa(&status, err);
    }
    for (;;) {
        command_t command;
        bool have_command = boot_hn;
        if (boot_hn) {
            command = (command_t){.kind = RETRY_HN};
            boot_hn = false;
        } else {
            have_command = xQueueReceive(s_commands, &command, pdMS_TO_TICKS(250)) == pdTRUE;
        }
        if (have_command) {
            if (command.kind == GO_SA || command.kind == FORGET_HN) {
                net_credentials_t home = saved;
                if (command.kind == FORGET_HN) memset(&home, 0, sizeof(home));
                err = net_store_save(&home, SIRENA_NET_MODE_SA);
                if (err == ESP_OK) saved = home;
                pending_save = false;
                memset(&candidate, 0, sizeof(candidate));
                start_sa(&status, err);
            } else if (command.kind == RETRY_HN && !saved.ssid[0]) {
                status.error = ESP_ERR_NOT_FOUND;
                publish(&status);
            } else {
                candidate = command.kind == SET_HN ? command.home : saved;
                pending_save = true;
                link_lost();
                status = (sirena_net_status_t){.mode = SIRENA_NET_MODE_HN,
                                             .state = SIRENA_NET_CONNECTING};
                strlcpy(status.ssid, candidate.ssid, sizeof(status.ssid));
                publish(&status);
                err = net_wifi_start_hn(&candidate);
                attempts = 1;
                deadline = now_ms() + CONFIG_SIRENA_NET_HN_TIMEOUT_MS;
                next_retry = now_ms() + CONFIG_SIRENA_NET_HN_TIMEOUT_MS / CONFIG_SIRENA_NET_HN_ATTEMPTS;
                if (err != ESP_OK) {
                    pending_save = false;
                    start_sa(&status, err);
                }
            }
            memset(&command, 0, sizeof(command));
        }
        if (status.mode != SIRENA_NET_MODE_HN) continue;
        char ip[16];
        int8_t rssi = 0;
        // Signal strength is only reported on the transition to connected.
        if (net_wifi_connected(ip, sizeof(ip),
                               status.state == SIRENA_NET_CONNECTED ? NULL : &rssi)) {
            if (status.state != SIRENA_NET_CONNECTED) {
                status.error = ESP_OK;
                if (pending_save) {
                    status.error = net_store_save(&candidate, SIRENA_NET_MODE_HN);
                    if (status.error == ESP_OK) saved = candidate;
                    pending_save = false;
                }
                status.state = SIRENA_NET_CONNECTED;
                strlcpy(status.ip, ip, sizeof(status.ip));
                status.rssi = rssi;
                publish(&status);
            }
        } else {
            if (status.state == SIRENA_NET_CONNECTED) {
                link_lost();
                status.state = SIRENA_NET_CONNECTING;
                status.ip[0] = 0;
                status.rssi = 0;
                publish(&status);
                attempts = 1;
                deadline = now_ms() + CONFIG_SIRENA_NET_HN_TIMEOUT_MS;
                next_retry = now_ms() + CONFIG_SIRENA_NET_HN_TIMEOUT_MS / CONFIG_SIRENA_NET_HN_ATTEMPTS;
                net_wifi_reconnect();
            }
            if (now_ms() >= deadline) {
                pending_save = false;
                memset(&candidate, 0, sizeof(candidate));
                start_sa(&status, ESP_ERR_TIMEOUT);
            } else if (now_ms() >= next_retry && attempts < CONFIG_SIRENA_NET_HN_ATTEMPTS) {
                net_wifi_reconnect();
                ++attempts;
                next_retry = now_ms() + CONFIG_SIRENA_NET_HN_TIMEOUT_MS / CONFIG_SIRENA_NET_HN_ATTEMPTS;
            }
        }
    }
}

static esp_err_t submit(command_t *command)
{
    if (!s_commands) return ESP_ERR_INVALID_STATE;
    return xQueueSend(s_commands, command, 0) == pdTRUE ? ESP_OK : ESP_ERR_TIMEOUT;
}

esp_err_t sirena_net_set_hn(const char *ssid, const char *password)
{
    if (!ssid || !password) return ESP_ERR_INVALID_ARG;
    size_t sl = strnlen(ssid, 33), pl = strnlen(password, 64);
    if (!sl || sl > 32 || pl > 63 || (pl && pl < 8)) return ESP_ERR_INVALID_ARG;
    command_t command = {.kind = SET_HN};
    memcpy(command.home.ssid, ssid, sl);
    memcpy(command.home.password, password, pl);
    esp_err_t err = submit(&command);
    memset(&command, 0, sizeof(command));
    return err;
}

esp_err_t sirena_net_go_sa(void) { command_t c = {.kind = GO_SA}; return submit(&c); }
esp_err_t sirena_net_retry_hn(void) { command_t c = {.kind = RETRY_HN}; return submit(&c); }
esp_err_t sirena_net_forget_hn(void) { command_t c = {.kind = FORGET_HN}; return submit(&c); }

esp_err_t net_manager_start(const char *name)
{
    if (s_commands) return ESP_ERR_INVALID_STATE;
    s_name = name;
    s_lock = xSemaphoreCreateMutex();
    s_commands = xQueueCreate(4, sizeof(command_t));
    if (!s_lock || !s_commands) goto fail;
    if (xTaskCreate(manager, "net_manager", 6144, NULL, 5, NULL) != pdPASS) goto fail;
    return ESP_OK;
fail:
    if (s_commands) vQueueDelete(s_commands);
    if (s_lock) vSemaphoreDelete(s_lock);
    s_commands = NULL;
    s_lock = NULL;
    return ESP_ERR_NO_MEM;
}
