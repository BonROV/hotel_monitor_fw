/* Boot-time configuration: embedded defaults + embedded site overlay, then derived names.
 * Both layers are build artefacts, so a failure here is a build bug and aborts. There is no runtime
 * overlay: changing a value means editing the YAML under config/, rebuilding and updating over OTA.
 * hh_config_t is ~4 KB, so it lives in static storage, never on a task stack. */
#include <stdio.h>
#include <string.h>

#include "esp_log.h"

#include "bsp/bsp.h"

static const char *TAG = "bsp_config";
static bsp_config_t s_cfg;

const bsp_config_t *bsp_config(void)
{
    return &s_cfg;
}

void bsp_config_boot_load(const char *defaults, size_t defaults_len, const char *site,
                          size_t site_len)
{
    static uint8_t mask[32];
    hh_cfg_error_t err;
    const char *missing = NULL;
    uint8_t mac[6];

    memset(&s_cfg, 0, sizeof(s_cfg));
    hh_config_apply_fixed(&s_cfg.cfg);
    if (hh_config_load_yaml(&s_cfg.cfg, defaults, defaults_len, mask, &err) != HH_OK)
    {
        ESP_LOGE(TAG, "embedded defaults invalid at %d:%d %s: %s", err.line, err.col, err.path,
                 err.msg);
        abort();
    }
    if (!hh_config_mask_complete(mask, &missing))
    {
        ESP_LOGE(TAG, "embedded defaults do not set %s", missing);
        abort();
    }
    if (hh_config_load_yaml(&s_cfg.cfg, site, site_len, NULL, &err) != HH_OK ||
        hh_config_validate(&s_cfg.cfg, &err) != HH_OK)
    {
        ESP_LOGE(TAG, "embedded site overlay invalid at %d:%d %s: %s", err.line, err.col, err.path,
                 err.msg);
        abort();
    }
    bsp_eth_mac(mac);
    if (hh_names_resolve(&s_cfg.cfg, mac, &s_cfg.names) != HH_OK)
    {
        ESP_LOGE(TAG, "name resolution overflow"); /* validation bounds every name: cannot happen */
        abort();
    }
    s_cfg.loaded = true;
    ESP_LOGI(TAG, "config schema %u ns=%s", (unsigned)s_cfg.cfg.schema_version, s_cfg.names.ns);
}
