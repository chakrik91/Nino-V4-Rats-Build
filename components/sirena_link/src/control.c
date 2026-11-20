#include "sirena_link.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "cJSON.h"
#include "esp_app_desc.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/sockets.h"
#include "sirena_net.h"
#include "sirena_profile.h"

static const char *TAG = "sirena_link";

/* A repeating action stops when it has not been renewed for this long. */
#define HOLD_DEADMAN_MS 1000
#define CTRL_MESSAGE_MAX 2048 /* clip_add carries several rows */
#define NO_SESSION (-1)
#define SESSION_USB (-2)
#define SERVO_TABLE_BYTES 50
#define MAX_JOINTS 32
/* Highest goal any robot takes: MX-28 on Nino. Each robot checks its own joints. */
#define MAX_TICKS 4095

static const sirena_link_ops_t *s_ops;

/* The session whose repeating action is running, and when it last renewed it.
 * Commands come from the WebSocket server task and the USB console task. */
static portMUX_TYPE s_hold_lock = portMUX_INITIALIZER_UNLOCKED;
static int s_holder = NO_SESSION;
static TickType_t s_last_hold;

static void set_holder(int session)
{
    portENTER_CRITICAL(&s_hold_lock);
    s_holder = session;
    s_last_hold = xTaskGetTickCount();
    portEXIT_CRITICAL(&s_hold_lock);
}

static bool renew_hold(int session)
{
    portENTER_CRITICAL(&s_hold_lock);
    bool holding = s_holder != NO_SESSION;
    if (holding) {
        s_holder = session;
        s_last_hold = xTaskGetTickCount();
    }
    portEXIT_CRITICAL(&s_hold_lock);
    return holding;
}

static esp_err_t start_action(const char *name, int session)
{
    esp_err_t err = s_ops->play(name);
    if (err == ESP_OK) set_holder(s_ops->loops(name) ? session : NO_SESSION);
    return err;
}

static void add_info(cJSON *root)
{
    uint8_t mac[6];
    char mac_text[18];
    esp_efuse_mac_get_default(mac);
    snprintf(mac_text, sizeof(mac_text), "%02X:%02X:%02X:%02X:%02X:%02X",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    cJSON_AddNumberToObject(root, "protocol", 2);
    cJSON_AddStringToObject(root, "name", sirena_net_device_name());
    cJSON_AddStringToObject(root, "firmware", esp_app_get_description()->version);
    cJSON_AddStringToObject(root, "type", sirena_profile_type_name());
    cJSON_AddNumberToObject(root, "type_id", sirena_profile_type());
    cJSON_AddStringToObject(root, "stage", sirena_profile_stage());
    cJSON_AddStringToObject(root, "serial", sirena_profile_serial());
    cJSON_AddBoolToObject(root, "provisioned", sirena_profile_provisioned());
    cJSON_AddStringToObject(root, "hw_rev", sirena_profile_hw_rev());
    cJSON_AddStringToObject(root, "mac", mac_text);
    sirena_net_status_t status;
    if (sirena_net_get_status(&status) == ESP_OK) {
        cJSON_AddStringToObject(root, "ssid", status.ssid);
        cJSON_AddStringToObject(root, "ip", status.ip);
        cJSON_AddNumberToObject(root, "mode", status.mode);
    }
}

static esp_err_t add_status(cJSON *root)
{
    sirena_net_status_t status;
    esp_err_t err = sirena_net_get_status(&status);
    if (err != ESP_OK) return err;
    cJSON_AddNumberToObject(root, "mode", status.mode);
    cJSON_AddNumberToObject(root, "net_state", status.state);
    cJSON_AddStringToObject(root, "ssid", status.ssid);
    cJSON_AddStringToObject(root, "ip", status.ip);
    cJSON_AddNumberToObject(root, "rssi", status.rssi);
    cJSON_AddNumberToObject(root, "net_error", status.error);
    return ESP_OK;
}

static void add_actions(cJSON *root)
{
    cJSON *list = cJSON_AddArrayToObject(root, "actions");
    for (size_t i = 0; i < s_ops->action_count(); i++) {
        cJSON_AddItemToArray(list, cJSON_CreateString(s_ops->action_name(i)));
    }
}

/* Network setup: BLE (sirena_net) and USB. Never over Wi-Fi. */
static bool network_command(const char *name, const cJSON *json, esp_err_t *err)
{
    if (!strcmp(name, "set_hn")) {
        const cJSON *ssid = cJSON_GetObjectItemCaseSensitive(json, "ssid");
        const cJSON *pass = cJSON_GetObjectItemCaseSensitive(json, "pass");
        *err = cJSON_IsString(ssid) && cJSON_IsString(pass)
                   ? sirena_net_set_hn(ssid->valuestring, pass->valuestring)
                   : ESP_ERR_INVALID_ARG;
    } else if (!strcmp(name, "go_sa")) {
        *err = sirena_net_go_sa();
    } else if (!strcmp(name, "retry_hn")) {
        *err = sirena_net_retry_hn();
    } else if (!strcmp(name, "forget_hn")) {
        *err = sirena_net_forget_hn();
    } else {
        return false;
    }
    return true;
}

static esp_err_t read_joints(const cJSON *json, cJSON *out)
{
    if (!s_ops->joints) return ESP_ERR_NOT_SUPPORTED;
    uint8_t ids[MAX_JOINTS];
    int ticks[MAX_JOINTS];
    size_t count = s_ops->joints(ids, ticks, MAX_JOINTS);
    cJSON *id_list = cJSON_AddArrayToObject(out, "ids");
    cJSON *tick_list = cJSON_AddArrayToObject(out, "ticks");
    for (size_t i = 0; i < count; i++) {
        cJSON_AddItemToArray(id_list, cJSON_CreateNumber(ids[i]));
        cJSON_AddItemToArray(tick_list, ticks[i] < 0 ? cJSON_CreateNull() : cJSON_CreateNumber(ticks[i]));
    }
    if (s_ops->servo_torque_on && cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(json, "torque"))) {
        cJSON *torque_list = cJSON_AddArrayToObject(out, "torque");
        for (size_t i = 0; i < count; i++) {
            const int on = s_ops->servo_torque_on(ids[i]);
            cJSON_AddItemToArray(torque_list, on < 0 ? cJSON_CreateNull() : cJSON_CreateBool(on));
        }
    }
    return ESP_OK;
}

static bool servo_id(const cJSON *json, uint8_t *id)
{
    const cJSON *v = cJSON_GetObjectItemCaseSensitive(json, "id");
    if (!cJSON_IsNumber(v) || v->valuedouble < 0 || v->valuedouble > 252) return false;
    *id = (uint8_t)v->valuedouble;
    return true;
}

static esp_err_t servo_read(const cJSON *json, cJSON *out)
{
    uint8_t id, table[SERVO_TABLE_BYTES];
    if (!s_ops->servo_read) return ESP_ERR_NOT_SUPPORTED;
    if (!servo_id(json, &id)) return ESP_ERR_INVALID_ARG;
    esp_err_t err = s_ops->servo_read(id, table, sizeof(table));
    if (err != ESP_OK) return err;
    cJSON *bytes = cJSON_AddArrayToObject(out, "table");
    for (size_t i = 0; i < sizeof(table); i++) cJSON_AddItemToArray(bytes, cJSON_CreateNumber(table[i]));
    cJSON_AddNumberToObject(out, "id", id);
    return ESP_OK;
}

static esp_err_t servo_move(const cJSON *json)
{
    uint8_t id;
    const cJSON *ticks = cJSON_GetObjectItemCaseSensitive(json, "ticks");
    const cJSON *speed = cJSON_GetObjectItemCaseSensitive(json, "speed");
    if (!s_ops->servo_move) return ESP_ERR_NOT_SUPPORTED;
    if (!servo_id(json, &id) || !cJSON_IsNumber(ticks) || ticks->valuedouble < 0 || ticks->valuedouble > MAX_TICKS)
        return ESP_ERR_INVALID_ARG;
    /* A playing action owns the joints; stop it first. */
    if (s_ops->state() == 2) return ESP_ERR_INVALID_STATE;
    uint16_t limit = cJSON_IsNumber(speed) && speed->valuedouble >= 1 && speed->valuedouble <= 1023
                         ? (uint16_t)speed->valuedouble
                         : 100;
    return s_ops->servo_move(id, (uint16_t)ticks->valuedouble, limit);
}

static esp_err_t servo_torque(const cJSON *json)
{
    uint8_t id;
    const cJSON *on = cJSON_GetObjectItemCaseSensitive(json, "on");
    if (!s_ops->servo_torque) return ESP_ERR_NOT_SUPPORTED;
    if (!servo_id(json, &id) || !cJSON_IsBool(on)) return ESP_ERR_INVALID_ARG;
    if (s_ops->state() == 2) return ESP_ERR_INVALID_STATE;
    return s_ops->servo_torque(id, cJSON_IsTrue(on));
}

static esp_err_t send_pose(const cJSON *json)
{
    const cJSON *ticks = cJSON_GetObjectItemCaseSensitive(json, "ticks");
    const cJSON *time = cJSON_GetObjectItemCaseSensitive(json, "time_ms");
    if (!s_ops->pose) return ESP_ERR_NOT_SUPPORTED;
    int count = cJSON_IsArray(ticks) ? cJSON_GetArraySize(ticks) : 0;
    if (count < 1 || count > MAX_JOINTS) return ESP_ERR_INVALID_ARG;
    int goal[MAX_JOINTS];
    for (int i = 0; i < count; i++) {
        const cJSON *v = cJSON_GetArrayItem(ticks, i);
        if (cJSON_IsNull(v)) goal[i] = -1;
        else if (cJSON_IsNumber(v) && v->valuedouble >= 0 && v->valuedouble <= MAX_TICKS) goal[i] = (int)v->valuedouble;
        else return ESP_ERR_INVALID_ARG;
    }
    double ms = cJSON_IsNumber(time) ? time->valuedouble : 600;
    return s_ops->pose(goal, (size_t)count, (uint16_t)(ms < 50 ? 50 : ms > 10000 ? 10000 : ms));
}

static esp_err_t stream_goals(const cJSON *json)
{
    const cJSON *ticks = cJSON_GetObjectItemCaseSensitive(json, "ticks");
    const cJSON *time = cJSON_GetObjectItemCaseSensitive(json, "ms");
    if (!s_ops->stream) return ESP_ERR_NOT_SUPPORTED;
    int count = cJSON_IsArray(ticks) ? cJSON_GetArraySize(ticks) : 0;
    if (count < 1 || count > MAX_JOINTS) return ESP_ERR_INVALID_ARG;
    int goal[MAX_JOINTS];
    for (int i = 0; i < count; i++) {
        const cJSON *v = cJSON_GetArrayItem(ticks, i);
        if (!cJSON_IsNumber(v) || v->valuedouble < 0 || v->valuedouble > MAX_TICKS) return ESP_ERR_INVALID_ARG;
        goal[i] = (int)v->valuedouble;
    }
    /* A playing action owns the joints; stop it first. */
    if (s_ops->state() == 2) return ESP_ERR_INVALID_STATE;
    double ms = cJSON_IsNumber(time) ? time->valuedouble : 50;
    return s_ops->stream(goal, (size_t)count, (uint16_t)(ms < 20 ? 20 : ms > 2000 ? 2000 : ms));
}

static esp_err_t log_joints(void)
{
    if (!s_ops->joints) return ESP_ERR_NOT_SUPPORTED;
    uint8_t ids[MAX_JOINTS];
    int ticks[MAX_JOINTS];
    size_t count = s_ops->joints(ids, ticks, MAX_JOINTS);
    for (size_t i = 0; i < count; i++) ESP_LOGI(TAG, "ID %u position %d", ids[i], ticks[i]);
    return ESP_OK;
}

static esp_err_t clip_command(const char *name, const cJSON *json, cJSON *out)
{
    if (!s_ops->clip_clear || !s_ops->clip_add || !s_ops->clip_rows) return ESP_ERR_NOT_SUPPORTED;
    esp_err_t err = ESP_OK;
    if (!strcmp(name, "clip_clear")) {
        const cJSON *loop = cJSON_GetObjectItemCaseSensitive(json, "loop");
        err = s_ops->clip_clear(cJSON_IsTrue(loop));
    } else {
        const cJSON *rows = cJSON_GetObjectItemCaseSensitive(json, "rows");
        if (!cJSON_IsArray(rows)) return ESP_ERR_INVALID_ARG;
        const cJSON *row;
        cJSON_ArrayForEach(row, rows) {
            err = cJSON_IsString(row) ? s_ops->clip_add(row->valuestring) : ESP_ERR_INVALID_ARG;
            if (err != ESP_OK) break;
        }
    }
    cJSON_AddNumberToObject(out, "rows", (double)s_ops->clip_rows());
    return err;
}

static esp_err_t motion_command(const char *name, const cJSON *json, cJSON *out, int session)
{
    if (!strcmp(name, "state")) return ESP_OK;
    if (!strcmp(name, "clip_clear") || !strcmp(name, "clip_add")) return clip_command(name, json, out);
    if (!strcmp(name, "hold")) {
        renew_hold(session);
        return ESP_OK;
    }
    if (!strcmp(name, "walk")) {
        return renew_hold(session) ? ESP_OK : start_action(s_ops->walk_action, session);
    }
    if (!strcmp(name, "speed")) {
        const cJSON *value = cJSON_GetObjectItemCaseSensitive(json, "value");
        if (!s_ops->set_speed) return ESP_ERR_NOT_SUPPORTED;
        if (!cJSON_IsNumber(value) || value->valuedouble < 0 || value->valuedouble > 255)
            return ESP_ERR_INVALID_ARG;
        return s_ops->set_speed((uint8_t)value->valuedouble);
    }
    if (!strcmp(name, "stop")) {
        set_holder(NO_SESSION);
        if (cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(json, "neutral")) && s_ops->stop_neutral) {
            return s_ops->stop_neutral();
        }
        /* STOP always succeeds: with nothing running, nothing can move. */
        s_ops->stop();
        return ESP_OK;
    }
    if (!strcmp(name, "stream")) return stream_goals(json);
    if (!strcmp(name, "relax")) {
        set_holder(NO_SESSION);
        return s_ops->relax();
    }
    if (!strcmp(name, "play")) {
        const cJSON *action = cJSON_GetObjectItemCaseSensitive(json, "motion");
        return cJSON_IsString(action) ? start_action(action->valuestring, session) : ESP_ERR_INVALID_ARG;
    }
    return start_action(name, session);
}

/* Returns the reply text; the caller frees it. Input is never logged: it can
 * hold a Wi-Fi password. */
static char *run_command(const char *line, int session)
{
    cJSON *json = cJSON_Parse(line);
    cJSON *out = cJSON_CreateObject();
    const cJSON *name = cJSON_GetObjectItemCaseSensitive(json, "action");
    if (!cJSON_IsString(name)) name = cJSON_GetObjectItemCaseSensitive(json, "cmd");
    esp_err_t err = ESP_ERR_INVALID_ARG; /* also the answer to text that is not JSON */
    bool usb = session == SESSION_USB;
    if (cJSON_IsString(name) && out) {
        const char *n = name->valuestring;
        if (!strcmp(n, "info")) {
            add_info(out);
            err = ESP_OK;
        } else if (!strcmp(n, "status")) {
            err = add_status(out);
        } else if (!strcmp(n, "actions")) {
            add_actions(out);
            err = ESP_OK;
        } else if (!strcmp(n, "joints")) {
            err = read_joints(json, out);
        } else if (!strcmp(n, "servo_torque")) {
            /* Torque on holds a joint where it is, so it is safe from Studio's
             * 3D view over Wi-Fi too. */
            err = servo_torque(json);
        } else if (usb && network_command(n, json, &err)) {
            /* err is set */
        } else if (!strcmp(n, "servo_read") || !strcmp(n, "servo_move") ||
                   !strcmp(n, "pose") || !strcmp(n, "servos")) {
            err = !usb ? ESP_ERR_NOT_SUPPORTED /* servo tools are USB only */
                  : !strcmp(n, "servo_read") ? servo_read(json, out)
                  : !strcmp(n, "servo_move") ? servo_move(json)
                  : !strcmp(n, "pose") ? send_pose(json)
                                       : log_joints();
        } else if (!strcmp(n, "set_hn") || !strcmp(n, "go_sa") || !strcmp(n, "retry_hn") ||
                   !strcmp(n, "forget_hn")) {
            err = ESP_ERR_NOT_SUPPORTED; /* setup goes over BLE or USB */
        } else {
            err = motion_command(n, json, out, session);
        }
    }
    /* Echo the caller's sequence number, so a reply is never matched to the
     * wrong command after a lost or late line. */
    const cJSON *seq = cJSON_GetObjectItemCaseSensitive(json, "seq");
    if (cJSON_IsNumber(seq) && out) cJSON_AddNumberToObject(out, "seq", seq->valuedouble);
    /* set_hn parsed the password into this tree. */
    const cJSON *pass = cJSON_GetObjectItemCaseSensitive(json, "pass");
    if (cJSON_IsString(pass)) memset(pass->valuestring, 0, strlen(pass->valuestring));
    cJSON_Delete(json);

    if (!out) return NULL;
    cJSON_AddBoolToObject(out, "ok", err == ESP_OK);
    if (err == ESP_OK) {
        cJSON_AddNumberToObject(out, "state", s_ops->state());
        if (s_ops->speed) cJSON_AddNumberToObject(out, "speed", s_ops->speed());
    } else {
        cJSON_AddStringToObject(out, "error", esp_err_to_name(err));
    }
    char *text = cJSON_PrintUnformatted(out);
    cJSON_Delete(out);
    return text;
}

void sirena_link_usb_line(const char *line)
{
    if (!s_ops) {
        printf(SIRENA_LINK_USB_PREFIX "{\"ok\":false,\"error\":\"ESP_ERR_INVALID_STATE\"}\n");
        fflush(stdout);
        return;
    }
    char *reply = run_command(line, SESSION_USB);
    printf(SIRENA_LINK_USB_PREFIX "%s\n", reply ? reply : "{\"ok\":false,\"error\":\"ESP_ERR_NO_MEM\"}");
    fflush(stdout);
    free(reply);
}

static void session_closed(int session)
{
    portENTER_CRITICAL(&s_hold_lock);
    bool was_holding = s_holder == session;
    if (was_holding) s_holder = NO_SESSION;
    portEXIT_CRITICAL(&s_hold_lock);
    if (was_holding) {
        ESP_LOGW(TAG, "session closed during a repeating action, stopping");
        s_ops->stop();
    }
}

static void deadman_task(void *arg)
{
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(100));
        portENTER_CRITICAL(&s_hold_lock);
        bool expired = s_holder != NO_SESSION &&
                       xTaskGetTickCount() - s_last_hold > pdMS_TO_TICKS(HOLD_DEADMAN_MS);
        if (expired) s_holder = NO_SESSION;
        portEXIT_CRITICAL(&s_hold_lock);
        if (expired) {
            ESP_LOGW(TAG, "action not renewed, stopping");
            s_ops->stop();
        }
    }
}

static esp_err_t ws_send(httpd_req_t *req, const char *text)
{
    httpd_ws_frame_t out = {
        .type = HTTPD_WS_TYPE_TEXT,
        .payload = (uint8_t *)text,
        .len = strlen(text),
        .final = true,
    };
    return httpd_ws_send_frame(req, &out);
}

/* The client reads this first frame as soon as the socket opens. */
static esp_err_t ws_send_info(httpd_req_t *req)
{
    ESP_LOGI(TAG, "app connected (socket %d)", httpd_req_to_sockfd(req));
    cJSON *root = cJSON_CreateObject();
    if (!root) return ESP_OK;
    add_info(root);
    cJSON_AddBoolToObject(root, "ok", true);
    char *text = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (text) {
        esp_err_t err = ws_send(req, text);
        if (err != ESP_OK) ESP_LOGW(TAG, "info frame failed: %s", esp_err_to_name(err));
        free(text);
    }
    return ESP_OK;
}

static esp_err_t ws_handler(httpd_req_t *req)
{
    if (req->method == HTTP_GET) return ESP_OK; /* handshake */
    httpd_ws_frame_t frame = {.type = HTTPD_WS_TYPE_TEXT};
    esp_err_t err = httpd_ws_recv_frame(req, &frame, 0);
    if (err != ESP_OK) return err;
    if (frame.type != HTTPD_WS_TYPE_TEXT) return ESP_OK;

    if (frame.len > CTRL_MESSAGE_MAX) {
        /* Drain the oversized message so the next one parses cleanly. */
        uint8_t *skip = malloc(frame.len);
        if (!skip) return ESP_ERR_NO_MEM;
        frame.payload = skip;
        err = httpd_ws_recv_frame(req, &frame, frame.len);
        free(skip);
        if (err != ESP_OK) return err;
        return ws_send(req, "{\"ok\":false,\"error\":\"ESP_ERR_INVALID_SIZE\"}");
    }
    char message[CTRL_MESSAGE_MAX + 1];
    frame.payload = (uint8_t *)message;
    err = httpd_ws_recv_frame(req, &frame, CTRL_MESSAGE_MAX);
    if (err != ESP_OK) return err;
    message[frame.len] = '\0';
    char *reply = run_command(message, httpd_req_to_sockfd(req));
    if (!reply) return ws_send(req, "{\"ok\":false,\"error\":\"ESP_ERR_NO_MEM\"}");
    err = ws_send(req, reply);
    free(reply);
    return err;
}

/* A WebSocket reply goes out as a header and a body. With Nagle on, the body
 * waits for the app's delayed ACK, so each reply took 100-700 ms. */
static esp_err_t on_open(httpd_handle_t server, int sock)
{
    (void)server;
    int one = 1;
    setsockopt(sock, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    return ESP_OK;
}

static void on_close(httpd_handle_t server, int sock)
{
    ESP_LOGI(TAG, "app disconnected (socket %d)", sock);
    session_closed(sock);
    close(sock);
}

esp_err_t sirena_link_start(const sirena_link_ops_t *ops)
{
    if (!ops || s_ops) return ESP_ERR_INVALID_ARG;
    s_ops = ops;
    if (xTaskCreate(deadman_task, "sirena_deadman", 3072, NULL, 6, NULL) != pdPASS) return ESP_ERR_NO_MEM;

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = SIRENA_LINK_PORT;
    config.max_open_sockets = 3;
    config.stack_size = 10240; /* the message buffer lives on the handler's stack */
    config.lru_purge_enable = true;
    config.open_fn = on_open;
    config.close_fn = on_close;
    /* TCP keep-alive closes the session within a few seconds of a dead link. */
    config.keep_alive_enable = true;
    config.keep_alive_idle = 2;
    config.keep_alive_interval = 1;
    config.keep_alive_count = 3;

    httpd_handle_t server = NULL;
    esp_err_t err = httpd_start(&server, &config);
    if (err != ESP_OK) return err;
    const httpd_uri_t ws = {
        .uri = "/ws",
        .method = HTTP_GET,
        .handler = ws_handler,
        .is_websocket = true,
        .ws_post_handshake_cb = ws_send_info,
    };
    err = httpd_register_uri_handler(server, &ws);
    if (err == ESP_OK) ESP_LOGI(TAG, "control channel on ws://<ip>:%d/ws", SIRENA_LINK_PORT);
    return err;
}
