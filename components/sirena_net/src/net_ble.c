/*
 * BLE advertising. NimBLE runs on the P4; the radio controller is on the C6 and
 * is reached over the same SDIO link as Wi-Fi.
 *
 * Advertising data (within the 31-byte legacy BLE maximum):
 *   flags | manufacturer data (complete name is in the scan response):
 *     [0..1] company id 0xFFFF (unassigned, for development)
 *     [2]    advertising format version (1)
 *     [3]    robot type (sirena_robot_type_t)
 *     [4]    network mode (sirena_net_mode_t)
 *     [5..7] firmware version major, minor, patch
 */
#include <stdio.h>
#include <string.h>

#include "esp_app_desc.h"
#include "esp_check.h"
#include "esp_hosted.h"
#if CONFIG_ESP_HOSTED_HOST_FEAT_BT
#include "esp_hosted_bt_host_stack.h"
#endif
#include "esp_log.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "net_private.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"
#include "sirena_profile.h"

static const char *TAG = "sirena_ble";

#define ADV_FORMAT_VERSION 1

static uint8_t s_own_addr_type;
static uint8_t s_mfg_data[8];
static struct ble_npl_event s_refresh;

void ble_store_config_init(void);

static int on_gap_event(struct ble_gap_event *event, void *arg);

static void fill_mfg_data(void)
{
    unsigned major = 0, minor = 0, patch = 0;
    sscanf(esp_app_get_description()->version, "%u.%u.%u", &major, &minor, &patch);

    s_mfg_data[0] = 0xFF;
    s_mfg_data[1] = 0xFF;
    s_mfg_data[2] = ADV_FORMAT_VERSION;
    s_mfg_data[3] = (uint8_t)sirena_profile_type();
    s_mfg_data[4] = (uint8_t)sirena_net_mode();
    s_mfg_data[5] = (uint8_t)major;
    s_mfg_data[6] = (uint8_t)minor;
    s_mfg_data[7] = (uint8_t)patch;
}

static void advertise(void)
{
    const char *name = ble_svc_gap_device_name();
    fill_mfg_data();

    struct ble_hs_adv_fields fields = {0};
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    fields.mfg_data = s_mfg_data;
    fields.mfg_data_len = sizeof(s_mfg_data);

    int rc = ble_gap_adv_set_fields(&fields);
    if (rc != 0) {
        ESP_LOGE(TAG, "set advertising data failed: %d", rc);
        return;
    }

    /* Complete name lives in scan response: Perro otherwise exceeds 31 bytes. */
    struct ble_hs_adv_fields response = {0};
    response.name = (const uint8_t *)name;
    response.name_len = strlen(name);
    response.name_is_complete = 1;
    rc = ble_gap_adv_rsp_set_fields(&response);
    if (rc != 0) {
        ESP_LOGE(TAG, "set scan response failed: %d", rc);
        return;
    }

    struct ble_gap_adv_params params = {0};
    params.conn_mode = BLE_GAP_CONN_MODE_UND;
    params.disc_mode = BLE_GAP_DISC_MODE_GEN;
    rc = ble_gap_adv_start(s_own_addr_type, NULL, BLE_HS_FOREVER, &params, on_gap_event, NULL);
    if (rc != 0) {
        ESP_LOGE(TAG, "start advertising failed: %d", rc);
        return;
    }
    ESP_LOGI(TAG, "advertising as \"%s\"", name);
}

static void refresh_advertisement(struct ble_npl_event *event)
{
    net_gatt_status();
    if (!ble_hs_synced() || !ble_gap_adv_active()) return;
    if (ble_gap_adv_stop() == 0) advertise();
}

static void on_status(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    /* NimBLE calls must run on the host task, not the ESP event loop. */
    ble_npl_eventq_put(nimble_port_get_dflt_eventq(), &s_refresh);
}

static int on_gap_event(struct ble_gap_event *event, void *arg)
{
    net_gatt_gap(event);
    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        ESP_LOGI(TAG, "app %s (handle %d)",
                 event->connect.status == 0 ? "connected" : "failed to connect",
                 event->connect.conn_handle);
        if (event->connect.status != 0) {
            advertise();
        }
        break;
    case BLE_GAP_EVENT_DISCONNECT:
        ESP_LOGI(TAG, "app disconnected (reason 0x%x)", event->disconnect.reason);
        advertise();
        break;
    case BLE_GAP_EVENT_ADV_COMPLETE:
        advertise();
        break;
    default:
        break;
    }
    return 0;
}

static void on_sync(void)
{
    int rc = ble_hs_util_ensure_addr(0);
    if (rc == 0) {
        rc = ble_hs_id_infer_auto(0, &s_own_addr_type);
    }
    if (rc != 0) {
        ESP_LOGE(TAG, "no usable BLE address: %d", rc);
        return;
    }

    uint8_t addr[6] = {0};
    ble_hs_id_copy_addr(s_own_addr_type, addr, NULL);
    ESP_LOGI(TAG, "BLE address %02x:%02x:%02x:%02x:%02x:%02x",
             addr[5], addr[4], addr[3], addr[2], addr[1], addr[0]);
    advertise();
}

static void on_reset(int reason)
{
    ESP_LOGW(TAG, "BLE host reset, reason %d", reason);
}

static void host_task(void *param)
{
    nimble_port_run();  // returns only after nimble_port_stop()
    nimble_port_freertos_deinit();
}

esp_err_t net_ble_start(const char *name)
{
    /* Hosted 2.x binds NimBLE through its VHCI driver selected in sdkconfig.
     * Before 2.5.2 the C6 controller was enabled at boot and has no lifecycle
     * RPC; newer firmware requires explicit init/enable (Espressif example). */
#if CONFIG_ESP_HOSTED_HOST_FEAT_BT
    /* Hosted 3.x moved this into one call: controller up, then HCI bound. */
    esp_hosted_bt_host_stack_cfg_t stack = ESP_HOSTED_BT_HOST_STACK_CONFIG_DEFAULT();
    ESP_RETURN_ON_ERROR(esp_hosted_bt_host_stack_setup(&stack), TAG, "C6 BLE setup");
#elif CONFIG_SIRENA_NET_C6_LEGACY_FIRMWARE
        ESP_LOGI(TAG, "using boot-enabled controller on legacy C6 firmware");
#else
        ESP_RETURN_ON_ERROR(esp_hosted_bt_controller_init(), TAG, "C6 BLE controller init");
        ESP_RETURN_ON_ERROR(esp_hosted_bt_controller_enable(), TAG, "C6 BLE controller enable");
#endif
    ESP_RETURN_ON_ERROR(nimble_port_init(), TAG, "NimBLE init");

    ble_hs_cfg.sync_cb = on_sync;
    ble_hs_cfg.reset_cb = on_reset;
    ble_hs_cfg.store_status_cb = ble_store_util_status_rr;

    ble_svc_gap_init();
    ble_svc_gatt_init();
    if (ble_svc_gap_device_name_set(name) != 0) {
        return ESP_FAIL;
    }
    ble_store_config_init();
    ESP_RETURN_ON_ERROR(net_gatt_init(), TAG, "network GATT init");

    ble_npl_event_init(&s_refresh, refresh_advertisement, NULL);
    ESP_RETURN_ON_ERROR(esp_event_handler_register(SIRENA_NET_EVENT, SIRENA_NET_EVENT_STATUS,
                                                  on_status, NULL), TAG, "status events");

    nimble_port_freertos_init(host_task);
    return ESP_OK;
}
