/* P4-only network provisioning. C6 remains a radio controller.
 * Commands are bounded newline-terminated JSON, written in ATT-sized chunks.
 * Status notifications are one-byte invalidations; read the complete JSON value.
 */
#include <stdlib.h>
#include <stdio.h>
#include <inttypes.h>
#include <string.h>
#include "cJSON.h"
#include "esp_app_desc.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "host/ble_hs.h"
#include "host/ble_sm.h"
#include "net_private.h"
#include "sirena_profile.h"

#define UUID(n) BLE_UUID128_INIT(0x00,0x10,0x9b,0x76,0xec,0x51,0x76,0x98,0x9e,0x4b,0x4b,0x2d,n,0x00,0xa1,0x57)
static const ble_uuid128_t service_uuid = UUID(0);
static const ble_uuid128_t info_uuid = UUID(1);
static const ble_uuid128_t status_uuid = UUID(2);
static const ble_uuid128_t command_uuid = UUID(3);
static const ble_uuid128_t app_key_uuid = UUID(4);
static size_t (*s_app_key)(char *json, size_t cap);

void sirena_net_set_app_key(size_t (*fill)(char *json, size_t cap)) { s_app_key = fill; }
static uint16_t s_conn = BLE_HS_CONN_HANDLE_NONE, s_status_handle;
static bool s_subscribed;
static char s_frame[512];
static size_t s_used;

static void clear_frame(void) { memset(s_frame, 0, sizeof(s_frame)); s_used = 0; }
static bool authenticated(uint16_t conn)
{
    struct ble_gap_conn_desc desc;
    return ble_gap_conn_find(conn, &desc) == 0 &&
           desc.sec_state.encrypted && desc.sec_state.authenticated;
}

static int append_json(struct os_mbuf *om, cJSON *json)
{
    if (!json) return BLE_ATT_ERR_INSUFFICIENT_RES;
    char *text = cJSON_PrintUnformatted(json);
    cJSON_Delete(json);
    if (!text) return BLE_ATT_ERR_INSUFFICIENT_RES;
    int rc = os_mbuf_append(om, text, strlen(text));
    free(text);
    return rc == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
}

static int execute_frame(void)
{
    cJSON *root = cJSON_ParseWithLengthOpts(s_frame, s_used + 1, NULL, true);
    cJSON *command = cJSON_GetObjectItemCaseSensitive(root, "cmd");
    esp_err_t err = ESP_ERR_INVALID_ARG;
    if (cJSON_IsString(command)) {
        if (!strcmp(command->valuestring, "set_hn")) {
            cJSON *ssid = cJSON_GetObjectItemCaseSensitive(root, "ssid");
            cJSON *pass = cJSON_GetObjectItemCaseSensitive(root, "pass");
            if (cJSON_IsString(ssid) && cJSON_IsString(pass))
                err = sirena_net_set_hn(ssid->valuestring, pass->valuestring);
            if (cJSON_IsString(pass)) memset(pass->valuestring, 0, strlen(pass->valuestring));
        } else if (!strcmp(command->valuestring, "go_sa")) err = sirena_net_go_sa();
        else if (!strcmp(command->valuestring, "retry_hn")) err = sirena_net_retry_hn();
        else if (!strcmp(command->valuestring, "forget_hn")) err = sirena_net_forget_hn();
    }
    cJSON_Delete(root);
    clear_frame();
    /* ATT success confirms queue acceptance, never Wi-Fi connection success. */
    return err == ESP_OK ? 0 : err == ESP_ERR_TIMEOUT ? BLE_ATT_ERR_INSUFFICIENT_RES : BLE_ATT_ERR_UNLIKELY;
}

static int access_value(uint16_t conn, uint16_t attr, struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    uintptr_t kind = (uintptr_t)arg;
    if (kind != 1 && (conn != s_conn || !authenticated(conn))) return BLE_ATT_ERR_INSUFFICIENT_AUTHEN;
    if (kind == 1) {
        cJSON *root = cJSON_CreateObject();
        cJSON_AddNumberToObject(root, "protocol", 1);
        cJSON_AddStringToObject(root, "name", sirena_net_device_name());
        cJSON_AddStringToObject(root, "firmware", esp_app_get_description()->version);
        cJSON_AddStringToObject(root, "type", sirena_profile_type_name());
        cJSON_AddNumberToObject(root, "type_id", sirena_profile_type());
        cJSON_AddStringToObject(root, "serial", sirena_profile_serial());
        cJSON_AddBoolToObject(root, "provisioned", sirena_profile_provisioned());
        cJSON_AddStringToObject(root, "hw_rev", sirena_profile_hw_rev());
        uint8_t mac[6];
        char mac_text[18];
        esp_efuse_mac_get_default(mac);
        snprintf(mac_text, sizeof(mac_text), "%02X:%02X:%02X:%02X:%02X:%02X",
                 mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
        cJSON_AddStringToObject(root, "mac", mac_text);
        return append_json(ctxt->om, root);
    }
    if (kind == 2) {
        sirena_net_status_t status;
        if (sirena_net_get_status(&status) != ESP_OK) return BLE_ATT_ERR_UNLIKELY;
        cJSON *root = cJSON_CreateObject();
        cJSON_AddNumberToObject(root, "mode", status.mode);
        cJSON_AddNumberToObject(root, "state", status.state);
        cJSON_AddStringToObject(root, "ssid", status.ssid);
        cJSON_AddStringToObject(root, "ip", status.ip);
        cJSON_AddNumberToObject(root, "rssi", status.rssi);
        cJSON_AddNumberToObject(root, "error", status.error);
        return append_json(ctxt->om, root);
    }
    if (kind == 4) {
        /* A secret: only for the paired phone, never logged. */
        char key[384];
        size_t length = s_app_key ? s_app_key(key, sizeof(key)) : 0;
        int rc = length && length < sizeof(key) && os_mbuf_append(ctxt->om, key, length) == 0
                     ? 0 : BLE_ATT_ERR_UNLIKELY;
        memset(key, 0, sizeof(key));
        return rc;
    }
    if (ctxt->op != BLE_GATT_ACCESS_OP_WRITE_CHR) return BLE_ATT_ERR_WRITE_NOT_PERMITTED;
    uint16_t length = OS_MBUF_PKTLEN(ctxt->om);
    /* Bound both each ATT value and the assembled command. No truncated parse. */
    if (length > sizeof(s_frame) - 1 - s_used) { clear_frame(); return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN; }
    char part[512];
    if (os_mbuf_copydata(ctxt->om, 0, length, part)) return BLE_ATT_ERR_UNLIKELY;
    int rc = 0;
    for (unsigned i = 0; i < length; ++i) {
        if (part[i] == 0x1e) { clear_frame(); }
        else if (part[i] == '\n') {
            /* A single command per final fragment. Empty newline resets an interrupted write. */
            if (i + 1 != length) { rc = BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN; break; }
            s_frame[s_used] = 0;
            rc = s_used ? execute_frame() : 0;
            clear_frame();
        } else if (!part[i]) { rc = BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN; break; }
        else s_frame[s_used++] = part[i];
    }
    memset(part, 0, sizeof(part));
    if (rc) clear_frame();
    return rc;
}

static const struct ble_gatt_svc_def services[] = {{
    .type = BLE_GATT_SVC_TYPE_PRIMARY, .uuid = &service_uuid.u,
    .characteristics = (struct ble_gatt_chr_def[]) {
        {.uuid = &info_uuid.u, .access_cb = access_value, .arg = (void *)1, .flags = BLE_GATT_CHR_F_READ},
        {.uuid = &status_uuid.u, .access_cb = access_value, .arg = (void *)2,
         .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_READ_ENC | BLE_GATT_CHR_F_READ_AUTHEN | BLE_GATT_CHR_F_NOTIFY,
         .val_handle = &s_status_handle, .min_key_size = 16},
        {.uuid = &command_uuid.u, .access_cb = access_value, .arg = (void *)3,
         .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_ENC | BLE_GATT_CHR_F_WRITE_AUTHEN, .min_key_size = 16},
        {.uuid = &app_key_uuid.u, .access_cb = access_value, .arg = (void *)4,
         .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_READ_ENC | BLE_GATT_CHR_F_READ_AUTHEN, .min_key_size = 16},
        {0}
    }
}, {0}};

void net_gatt_status(void)
{
    if (!s_subscribed || !authenticated(s_conn)) return;
    const uint8_t changed = 1;
    struct os_mbuf *om = ble_hs_mbuf_from_flat(&changed, 1);
    if (om) ble_gatts_notify_custom(s_conn, s_status_handle, om);
}

void net_gatt_gap(struct ble_gap_event *event)
{
    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0) {
            if (s_conn != BLE_HS_CONN_HANDLE_NONE) ble_gap_terminate(event->connect.conn_handle, BLE_ERR_REM_USER_CONN_TERM);
            else { s_conn = event->connect.conn_handle; clear_frame(); }
        }
        break;
    case BLE_GAP_EVENT_DISCONNECT:
        if (event->disconnect.conn.conn_handle == s_conn) {
            s_conn = BLE_HS_CONN_HANDLE_NONE; s_subscribed = false; clear_frame();
        }
        break;
    case BLE_GAP_EVENT_SUBSCRIBE:
        if (event->subscribe.attr_handle == s_status_handle) s_subscribed = event->subscribe.cur_notify;
        break;
    case BLE_GAP_EVENT_PASSKEY_ACTION:
        if (event->passkey.params.action == BLE_SM_IOACT_DISP) {
            uint32_t pin = sirena_profile_pin();
            struct ble_sm_io io = {.action = BLE_SM_IOACT_DISP, .passkey = pin};
            if (sirena_profile_provisioned()) {
                ESP_LOGI("sirena_pair", "Enter the PIN from the robot's label in the phone pairing prompt");
            } else {
                /* Unprovisioned dev board: the shared development PIN is not secret. */
                ESP_LOGI("sirena_pair", "Enter device PIN %06" PRIu32 " in the phone pairing prompt", pin);
            }
            ble_sm_inject_io(event->passkey.conn_handle, &io);
        }
        break;
    default: break;
    }
}

esp_err_t net_gatt_init(void)
{
    ble_hs_cfg.sm_io_cap = BLE_HS_IO_DISPLAY_ONLY;
    ble_hs_cfg.sm_bonding = 1;
    ble_hs_cfg.sm_mitm = 1;
    ble_hs_cfg.sm_sc = 1;
    ble_hs_cfg.sm_our_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
    ble_hs_cfg.sm_their_key_dist = BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID;
    int rc = ble_gatts_count_cfg(services);
    if (!rc) rc = ble_gatts_add_svcs(services);
    return rc ? ESP_FAIL : ESP_OK;
}
