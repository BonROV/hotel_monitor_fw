/* Firmware identity, boot id, partition/OTA state, reset reason, heap figures. */
#include <stdio.h>
#include <string.h>

#include "esp_app_desc.h"
#include "esp_chip_info.h"
#include "esp_heap_caps.h"
#include "esp_mac.h"
#include "esp_ota_ops.h"
#include "esp_random.h"
#include "esp_log.h"
#include "esp_system.h"

#include "bsp/bsp.h"

static char s_boot_id[HH_BOOT_ID_LEN];

void bsp_sysinfo_init(void)
{
    uint32_t count = 0;
    (void)bsp_nvs_get_u32("hh_sys", "boot_count", &count);
    count++;
    (void)bsp_nvs_set_u32("hh_sys", "boot_count", count);
    snprintf(s_boot_id, sizeof(s_boot_id), "%08x-%04x", (unsigned)count,
             (unsigned)(esp_random() & 0xFFFFu));
}

#define BOOT_TRIES_KEY "boot_tries"

void bsp_boot_guard(uint8_t max_tries)
{
    uint8_t tries = 0;
    if (bsp_ota_image_verified())
    {
        /* a verified image is never abandoned, e.g. when the broker is down for several boots */
        bsp_boot_guard_clear();
        return;
    }
    (void)bsp_nvs_get_u8("hh_sys", BOOT_TRIES_KEY, &tries);
    if (tries >= max_tries)
    {
        const esp_partition_t *other = esp_ota_get_next_update_partition(NULL);
        esp_app_desc_t desc;
        (void)bsp_nvs_set_u8("hh_sys", BOOT_TRIES_KEY, 0);
        if (other != NULL && esp_ota_get_partition_description(other, &desc) == ESP_OK &&
            esp_ota_set_boot_partition(other) == ESP_OK)
        {
            ESP_LOGE("boot_guard", "%u unverified boots: booting %s (%s %s)", (unsigned)tries,
                     other->label, desc.project_name, desc.version);
            esp_restart();
        }
        ESP_LOGE("boot_guard", "%u unverified boots and no other image; continuing",
                 (unsigned)tries);
        return;
    }
    (void)bsp_nvs_set_u8("hh_sys", BOOT_TRIES_KEY, (uint8_t)(tries + 1));
}

void bsp_boot_guard_clear(void)
{
    uint8_t tries = 0;
    if (bsp_nvs_get_u8("hh_sys", BOOT_TRIES_KEY, &tries) == HH_OK && tries != 0)
    {
        (void)bsp_nvs_set_u8("hh_sys", BOOT_TRIES_KEY, 0);
    }
}

const char *bsp_boot_id(void)
{
    return s_boot_id;
}

static const char *reset_reason_str(esp_reset_reason_t r)
{
    switch (r)
    {
        case ESP_RST_POWERON:
            return "power_on";
        case ESP_RST_EXT:
            return "external";
        case ESP_RST_SW:
            return "software";
        case ESP_RST_PANIC:
            return "panic";
        case ESP_RST_INT_WDT:
            return "int_wdt";
        case ESP_RST_TASK_WDT:
            return "task_wdt";
        case ESP_RST_WDT:
            return "wdt";
        case ESP_RST_DEEPSLEEP:
            return "deepsleep";
        case ESP_RST_BROWNOUT:
            return "brownout";
        case ESP_RST_SDIO:
            return "sdio";
        default:
            return "unknown";
    }
}

static const char *ota_state_str(esp_ota_img_states_t s)
{
    switch (s)
    {
        case ESP_OTA_IMG_NEW:
            return "new";
        case ESP_OTA_IMG_PENDING_VERIFY:
            return "pending_verify";
        case ESP_OTA_IMG_VALID:
            return "valid";
        case ESP_OTA_IMG_INVALID:
            return "invalid";
        case ESP_OTA_IMG_ABORTED:
            return "aborted";
        default:
            return "undefined";
    }
}

const char *bsp_ota_running_state_str(void)
{
    esp_ota_img_states_t st = ESP_OTA_IMG_UNDEFINED;
    const esp_partition_t *running = esp_ota_get_running_partition();
    if (running != NULL)
    {
        (void)esp_ota_get_state_partition(running, &st);
    }
    return ota_state_str(st);
}

bool bsp_ota_image_verified(void)
{
    esp_ota_img_states_t st = ESP_OTA_IMG_UNDEFINED;
    const esp_partition_t *running = esp_ota_get_running_partition();
    if (running == NULL)
    {
        return false;
    }
    /* No otadata entry: the image was written over serial (flash, erase-otadata), not by an OTA.
     * The operator chose it, so it is not on trial and is never swapped for the other slot. */
    esp_err_t e = esp_ota_get_state_partition(running, &st);
    return e == ESP_ERR_NOT_FOUND || (e == ESP_OK && st == ESP_OTA_IMG_VALID);
}

void bsp_sysinfo_fill_boot(hh_boot_info_t *b)
{
    const esp_app_desc_t *desc = esp_app_get_description();
    const esp_partition_t *running = esp_ota_get_running_partition();
    uint8_t mac[6] = {0};

    snprintf(b->boot_id, sizeof(b->boot_id), "%s", s_boot_id);
    snprintf(b->fw_version, sizeof(b->fw_version), "%s", desc->version);
    snprintf(b->project, sizeof(b->project), "%s", desc->project_name);
    snprintf(b->idf, sizeof(b->idf), "%s", desc->idf_ver);
    snprintf(b->build, sizeof(b->build), "%s %s", desc->date, desc->time);
    snprintf(b->partition, sizeof(b->partition), "%s", running != NULL ? running->label : "?");
    snprintf(b->ota_state, sizeof(b->ota_state), "%s", bsp_ota_running_state_str());
    snprintf(b->reset_reason, sizeof(b->reset_reason), "%s", reset_reason_str(esp_reset_reason()));
    bsp_eth_mac(mac);
    snprintf(b->mac, sizeof(b->mac), "%02x:%02x:%02x:%02x:%02x:%02x", mac[0], mac[1], mac[2],
             mac[3], mac[4], mac[5]);
    snprintf(b->ip, sizeof(b->ip), "%s", bsp_eth_ip_str());
}

void bsp_sysinfo_fill_heap(hh_health_t *h)
{
    h->internal_free = (uint32_t)heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
    h->internal_min = (uint32_t)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL);
    h->internal_largest = (uint32_t)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL);
    h->psram_free = (uint32_t)heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
}
