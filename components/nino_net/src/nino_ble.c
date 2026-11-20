/*
 * BLE provisioning peripheral the app scans for as PROV_NINO.
 * Service 4facb001-5a2e-4b7c-9e1f-a8d3e6f20401:
 *   ...0402 SSID, ...0403 password, ...0404 command 0x01, ...0405 status.
 * Status JSON is {"state":N,"connected":true|false,"ip":"..."}.
 * state: 0 idle, 1 connecting, 2 connected, 3 failed.
 */
#include "nino_net_priv.h"

#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "host/ble_att.h"
#include "host/ble_hs.h"
#include "host/ble_hs_mbuf.h"
#include "host/ble_store.h"
#include "host/ble_uuid.h"
#include "host/util/util.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

static const char *TAG = "nino_ble";

/* UUID bytes are little-endian, which is the order NimBLE stores them in. */
static const ble_uuid128_t s_svc_uuid =
    BLE_UUID128_INIT(0x01, 0x04, 0xf2, 0xe6, 0xd3, 0xa8, 0x1f, 0x9e,
                     0x7c, 0x4b, 0x2e, 0x5a, 0x01, 0xb0, 0xac, 0x4f);
static const ble_uuid128_t s_ssid_uuid =
    BLE_UUID128_INIT(0x02, 0x04, 0xf2, 0xe6, 0xd3, 0xa8, 0x1f, 0x9e,
                     0x7c, 0x4b, 0x2e, 0x5a, 0x01, 0xb0, 0xac, 0x4f);
static const ble_uuid128_t s_pass_uuid =
    BLE_UUID128_INIT(0x03, 0x04, 0xf2, 0xe6, 0xd3, 0xa8, 0x1f, 0x9e,
                     0x7c, 0x4b, 0x2e, 0x5a, 0x01, 0xb0, 0xac, 0x4f);
static const ble_uuid128_t s_cmd_uuid =
    BLE_UUID128_INIT(0x04, 0x04, 0xf2, 0xe6, 0xd3, 0xa8, 0x1f, 0x9e,
                     0x7c, 0x4b, 0x2e, 0x5a, 0x01, 0xb0, 0xac, 0x4f);
static const ble_uuid128_t s_status_uuid =
    BLE_UUID128_INIT(0x05, 0x04, 0xf2, 0xe6, 0xd3, 0xa8, 0x1f, 0x9e,
                     0x7c, 0x4b, 0x2e, 0x5a, 0x01, 0xb0, 0xac, 0x4f);

static uint16_t s_status_handle;
static uint16_t s_conn = BLE_HS_CONN_HANDLE_NONE;
static uint8_t s_own_addr_type;
static bool s_notify;
static bool s_ready;
static bool s_note_queued;
static struct ble_npl_event s_notify_ev;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

static char s_ssid[33];
static char s_pass[65];
static int s_state = NINO_WIFI_IDLE;
static bool s_connected;
static char s_ip[16];

void ble_store_config_init(void);

static int gap_event(struct ble_gap_event *event, void *arg);

static void status_json(char *out, size_t out_len)
{
    int state;
    bool connected;
    char ip[16];

    taskENTER_CRITICAL(&s_mux);
    state = s_state;
    connected = s_connected;
    memcpy(ip, s_ip, sizeof ip);
    taskEXIT_CRITICAL(&s_mux);

    snprintf(out, out_len, "{\"state\":%d,\"connected\":%s,\"ip\":\"%s\"}",
             state, connected ? "true" : "false", ip);
}

static void notify_now(void)
{
    if (!s_notify || s_conn == BLE_HS_CONN_HANDLE_NONE || s_status_handle == 0) {
        return;
    }
    char json[96];
    status_json(json, sizeof json);
    struct os_mbuf *om = ble_hs_mbuf_from_flat(json, strlen(json));
    if (om == NULL) {
        return;
    }
    ble_gatts_notify_custom(s_conn, s_status_handle, om);
}

static void notify_cb(struct ble_npl_event *ev)
{
    (void)ev;
    taskENTER_CRITICAL(&s_mux);
    s_note_queued = false;
    taskEXIT_CRITICAL(&s_mux);
    notify_now();
}

static void schedule_notify(void)
{
    if (!s_ready) {
        return;
    }
    taskENTER_CRITICAL(&s_mux);
    bool queued = s_note_queued;
    s_note_queued = true;
    taskEXIT_CRITICAL(&s_mux);
    if (!queued) {
        ble_npl_eventq_put(nimble_port_get_dflt_eventq(), &s_notify_ev);
    }
}

void nino_ble_set_wifi(int state, bool connected, const char *ip)
{
    char copy[16];
    snprintf(copy, sizeof copy, "%s", ip != NULL ? ip : "");
    taskENTER_CRITICAL(&s_mux);
    s_state = state;
    s_connected = connected;
    memcpy(s_ip, copy, sizeof s_ip);
    taskEXIT_CRITICAL(&s_mux);
    schedule_notify();
}

static void advertise(void)
{
    struct ble_hs_adv_fields fields;
    struct ble_hs_adv_fields response;
    memset(&fields, 0, sizeof fields);
    memset(&response, 0, sizeof response);

    /* The app filters on the service UUID, so that UUID is in the advert. */
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    fields.uuids128 = &s_svc_uuid;
    fields.num_uuids128 = 1;
    fields.uuids128_is_complete = 1;

    int rc = ble_gap_adv_set_fields(&fields);
    if (rc != 0) {
        ESP_LOGW(TAG, "advert data rc=%d", rc);
        return;
    }

    const char *name = "PROV_NINO";
    response.name = (uint8_t *)name;
    response.name_len = strlen(name);
    response.name_is_complete = 1;
    rc = ble_gap_adv_rsp_set_fields(&response);
    if (rc != 0) {
        ESP_LOGW(TAG, "scan response rc=%d", rc);
        return;
    }

    struct ble_gap_adv_params params;
    memset(&params, 0, sizeof params);
    params.conn_mode = BLE_GAP_CONN_MODE_UND;
    params.disc_mode = BLE_GAP_DISC_MODE_GEN;
    rc = ble_gap_adv_start(s_own_addr_type, NULL, BLE_HS_FOREVER, &params, gap_event, NULL);
    if (rc != 0 && rc != BLE_HS_EALREADY) {
        ESP_LOGW(TAG, "advert start rc=%d", rc);
    }
}

static int gap_event(struct ble_gap_event *event, void *arg)
{
    (void)arg;
    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0) {
            s_conn = event->connect.conn_handle;
            ESP_LOGI(TAG, "provisioning client connected");
        } else {
            advertise();
        }
        return 0;
    case BLE_GAP_EVENT_DISCONNECT:
        s_notify = false;
        s_conn = BLE_HS_CONN_HANDLE_NONE;
        ESP_LOGI(TAG, "provisioning client disconnected");
        advertise();
        return 0;
    case BLE_GAP_EVENT_SUBSCRIBE:
        if (event->subscribe.attr_handle == s_status_handle) {
            s_conn = event->subscribe.conn_handle;
            s_notify = event->subscribe.cur_notify;
            if (s_notify) {
                notify_now();
            }
        }
        return 0;
    case BLE_GAP_EVENT_ADV_COMPLETE:
        advertise();
        return 0;
    case BLE_GAP_EVENT_MTU:
        return 0;
    default:
        return 0;
    }
}

static int write_value(struct os_mbuf *om, char *dst, size_t dst_len, bool allow_empty)
{
    uint16_t len = 0;
    if (ble_hs_mbuf_to_flat(om, dst, dst_len - 1, &len) != 0) {
        return BLE_ATT_ERR_UNLIKELY;
    }
    if (len >= dst_len) {
        return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    }
    dst[len] = '\0';
    if (!allow_empty && dst[0] == '\0') {
        return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    }
    return 0;
}

static int access_cb(uint16_t conn_handle, uint16_t attr_handle,
                     struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)conn_handle;
    (void)attr_handle;
    (void)arg;
    const ble_uuid_t *uuid = ctxt->chr->uuid;

    if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) {
        char json[96];
        status_json(json, sizeof json);
        int rc = os_mbuf_append(ctxt->om, json, strlen(json));
        return rc == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
    }
    if (ctxt->op != BLE_GATT_ACCESS_OP_WRITE_CHR) {
        return BLE_ATT_ERR_UNLIKELY;
    }

    if (ble_uuid_cmp(uuid, &s_ssid_uuid.u) == 0) {
        int rc = write_value(ctxt->om, s_ssid, sizeof s_ssid, false);
        if (rc == 0) {
            s_pass[0] = '\0';
        }
        return rc;
    }
    if (ble_uuid_cmp(uuid, &s_pass_uuid.u) == 0) {
        return write_value(ctxt->om, s_pass, sizeof s_pass, true);
    }
    if (ble_uuid_cmp(uuid, &s_cmd_uuid.u) == 0) {
        uint8_t cmd = 0;
        uint16_t len = 0;
        if (ble_hs_mbuf_to_flat(ctxt->om, &cmd, sizeof cmd, &len) != 0 || len != 1) {
            return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
        }
        if (cmd != 0x01) {
            return BLE_ATT_ERR_UNLIKELY;
        }
        if (s_ssid[0] == '\0') {
            return BLE_ATT_ERR_UNLIKELY;
        }
        if (nino_wifi_apply(s_ssid, s_pass) != ESP_OK) {
            return BLE_ATT_ERR_UNLIKELY;
        }
        ESP_LOGI(TAG, "credentials accepted for %s", s_ssid);
        return 0;
    }
    return BLE_ATT_ERR_UNLIKELY;
}

static const struct ble_gatt_svc_def s_svcs[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &s_svc_uuid.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid = &s_ssid_uuid.u,
                .access_cb = access_cb,
                .flags = BLE_GATT_CHR_F_WRITE,
            },
            {
                .uuid = &s_pass_uuid.u,
                .access_cb = access_cb,
                .flags = BLE_GATT_CHR_F_WRITE,
            },
            {
                .uuid = &s_cmd_uuid.u,
                .access_cb = access_cb,
                .flags = BLE_GATT_CHR_F_WRITE,
            },
            {
                .uuid = &s_status_uuid.u,
                .access_cb = access_cb,
                .val_handle = &s_status_handle,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
            },
            { 0 },
        },
    },
    { 0 },
};

static void on_reset(int reason)
{
    ESP_LOGW(TAG, "host reset, reason %d", reason);
}

static void on_sync(void)
{
    if (ble_hs_util_ensure_addr(0) != 0) {
        ESP_LOGE(TAG, "BLE address is missing");
        return;
    }
    if (ble_hs_id_infer_auto(0, &s_own_addr_type) != 0) {
        ESP_LOGE(TAG, "BLE address type is missing");
        return;
    }
    ble_att_set_preferred_mtu(256);
    advertise();
    ESP_LOGI(TAG, "advertising PROV_NINO");
}

static void host_task(void *arg)
{
    (void)arg;
    nimble_port_run();
    nimble_port_freertos_deinit();
}

void nino_ble_start(void)
{
    esp_err_t err = nimble_port_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "NimBLE did not start: %s", esp_err_to_name(err));
        return;
    }

    ble_hs_cfg.reset_cb = on_reset;
    ble_hs_cfg.sync_cb = on_sync;
    ble_hs_cfg.store_status_cb = ble_store_util_status_rr;
    ble_hs_cfg.sm_bonding = 0;
    ble_hs_cfg.sm_mitm = 0;
    ble_hs_cfg.sm_sc = 0;

    ble_svc_gap_init();
    ble_svc_gatt_init();
    if (ble_gatts_count_cfg(s_svcs) != 0 || ble_gatts_add_svcs(s_svcs) != 0) {
        ESP_LOGE(TAG, "provisioning service was not added");
        return;
    }
    ble_svc_gap_device_name_set("PROV_NINO");
    ble_store_config_init();
    ble_npl_event_init(&s_notify_ev, notify_cb, NULL);
    s_ready = true;
    nimble_port_freertos_init(host_task);
}
