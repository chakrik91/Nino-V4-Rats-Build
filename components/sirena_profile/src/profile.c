#include "sirena_profile.h"

#include <ctype.h>
#include <stdio.h>
#include <string.h>

#include "esp_log.h"
#include "esp_mac.h"
#include "esp_partition.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "sdkconfig.h"

static const char *TAG = "sirena_profile";

#define ID_PARTITION "sirena_id"
#define DEV_PIN 123456u

static struct {
    bool loaded, provisioned;
    char serial[6], hw_rev[24];
    uint32_t pin;
} s_id;

sirena_robot_type_t sirena_profile_type(void)
{
#if CONFIG_SIRENA_ROBOT_PERRO
    return SIRENA_ROBOT_TYPE_PERRO;
#elif CONFIG_SIRENA_ROBOT_TWIST
    return SIRENA_ROBOT_TYPE_TWIST;
#elif CONFIG_SIRENA_ROBOT_ARM_S
    return SIRENA_ROBOT_TYPE_ARM_S;
#elif CONFIG_SIRENA_ROBOT_ARM_B
    return SIRENA_ROBOT_TYPE_ARM_B;
#else
    return SIRENA_ROBOT_TYPE_NINO;
#endif
}

const char *sirena_profile_type_name(void)
{
    switch (sirena_profile_type()) {
    case SIRENA_ROBOT_TYPE_PERRO: return "Perro";
    case SIRENA_ROBOT_TYPE_TWIST: return "Twist";
    case SIRENA_ROBOT_TYPE_ARM_S: return "ArmS";
    case SIRENA_ROBOT_TYPE_ARM_B: return "ArmB";
    case SIRENA_ROBOT_TYPE_NINO:
    default:                      return "Nino";
    }
}

/* R0001..R9999 for R&D boards, P0001..P9999 for production robots. */
static bool valid_serial(const char *serial)
{
    if (strlen(serial) != 5 || (serial[0] != 'R' && serial[0] != 'P')) return false;
    if (!strcmp(serial + 1, "0000")) return false;
    for (int i = 1; i < 5; i++) {
        if (!isdigit((unsigned char)serial[i])) return false;
    }
    return true;
}

static bool partition_blank(const esp_partition_t *part)
{
    uint8_t head[32];
    if (esp_partition_read(part, 0, head, sizeof(head)) != ESP_OK) return true;
    for (size_t i = 0; i < sizeof(head); i++) {
        if (head[i] != 0xFF) return false;
    }
    return true;
}

static void read_identity(void)
{
    char type[8] = "";
    size_t len;
    nvs_handle_t nvs;
    s_id.pin = DEV_PIN;

    const esp_partition_t *part = esp_partition_find_first(
        ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_NVS, ID_PARTITION);
    if (!part) {
        ESP_LOGW(TAG, "no %s partition: flash the current partition table", ID_PARTITION);
        return;
    }
    // Initialising NVS on a blank partition would write page headers; leave it untouched.
    if (partition_blank(part)) {
        ESP_LOGW(TAG, "board not provisioned: run tools/provision.py");
        return;
    }
    if (nvs_flash_init_partition(ID_PARTITION) != ESP_OK ||
        nvs_open_from_partition(ID_PARTITION, "sirena_id", NVS_READONLY, &nvs) != ESP_OK) {
        ESP_LOGE(TAG, "%s partition unreadable", ID_PARTITION);
        return;
    }
    len = sizeof(s_id.serial);
    bool ok = nvs_get_str(nvs, "serial", s_id.serial, &len) == ESP_OK;
    len = sizeof(type);
    ok = ok && nvs_get_str(nvs, "type", type, &len) == ESP_OK;
    len = sizeof(s_id.hw_rev);
    if (nvs_get_str(nvs, "hw_rev", s_id.hw_rev, &len) != ESP_OK) s_id.hw_rev[0] = '\0';
    uint32_t pin = 0;
    ok = ok && nvs_get_u32(nvs, "pin", &pin) == ESP_OK;
    nvs_close(nvs);

    if (!ok || !valid_serial(s_id.serial) || pin < 100000 || pin > 999999) {
        ESP_LOGE(TAG, "%s partition incomplete: re-run tools/provision.py", ID_PARTITION);
    } else if (strcmp(type, sirena_profile_type_name()) != 0) {
        // The board belongs to another robot; keep its identity out of this firmware's name.
        ESP_LOGE(TAG, "board is provisioned as %s-%s but this firmware is for %s",
                 type, s_id.serial, sirena_profile_type_name());
    } else {
        s_id.provisioned = true;
        s_id.pin = pin;
        ESP_LOGI(TAG, "serial %s-%s, hardware %s", type, s_id.serial, s_id.hw_rev);
        return;
    }
    s_id.serial[0] = '\0';
    s_id.hw_rev[0] = '\0';
}

static void load_identity(void)
{
    if (!s_id.loaded) {
        s_id.loaded = true;
        read_identity();
    }
}

bool sirena_profile_provisioned(void)
{
    load_identity();
    return s_id.provisioned;
}

const char *sirena_profile_serial(void)
{
    load_identity();
    return s_id.serial;
}

const char *sirena_profile_hw_rev(void)
{
    load_identity();
    return s_id.hw_rev;
}

uint32_t sirena_profile_pin(void)
{
    load_identity();
    return s_id.pin;
}

const char *sirena_profile_stage(void)
{
    if (sirena_profile_provisioned() && s_id.serial[0] == 'P') return "production";
    return "rd";
}

const char *sirena_profile_display_name(void)
{
    static char name[32];
    if (strcmp(sirena_profile_stage(), "production") == 0) {
        snprintf(name, sizeof(name), "%s", sirena_profile_type_name());
    } else {
        snprintf(name, sizeof(name), "%s R&D", sirena_profile_type_name());
    }
    return name;
}

const char *sirena_profile_short_id(void)
{
    static char id[6];
    if (id[0] == '\0') {
        uint8_t mac[6] = {0};
        esp_efuse_mac_get_default(mac);
        char stage = strcmp(sirena_profile_stage(), "production") == 0 ? 'P' : 'R';
        snprintf(id, sizeof(id), "%c%02X%02X", stage, mac[4], mac[5]);
    }
    return id;
}
