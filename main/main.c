/* Herc Hotel firmware boot sequence. Order matters: outputs safe, storage, configuration, network,
 * then the supervisor which brings up transports and runs the self-test. */
#include <string.h>

#include "esp_app_desc.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"

#include "bsp/bsp.h"

static const char *TAG = "hh_main";

extern const char _binary_default_yaml_start[];
extern const char _binary_default_yaml_end[];
extern const char _binary_site_yaml_start[];
extern const char _binary_site_yaml_end[];
extern const char _binary_index_html_start[];
extern const char _binary_index_html_end[];

static size_t embedded_len(const char *start, const char *end)
{
    size_t span = (size_t)(end - start);
    size_t n = strnlen(start, span);
    return n;
}

void app_main(void)
{
    const esp_app_desc_t *desc = esp_app_get_description();

    bsp_gpio_safe_init();
    ESP_LOGI(TAG, "%s %s (idf %s, site %s)", desc->project_name, desc->version, desc->idf_ver,
             HH_SITE_NAME);

    (void)bsp_nvs_init();
    bsp_boot_guard(
        3); /* the on-board bootloader has no rollback: three unverified boots -> other slot */
    bsp_sysinfo_init();
    bsp_config_boot_load(_binary_default_yaml_start,
                         embedded_len(_binary_default_yaml_start, _binary_default_yaml_end),
                         _binary_site_yaml_start,
                         embedded_len(_binary_site_yaml_start, _binary_site_yaml_end));

    led_ctrl_start(); /* writes the ring off before anything else can light it */
    bsp_labels_start();
    bsp_camera_pre_net_init(); /* esp_video before networking, as the legacy image did */

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    bsp_eth_start();
    bsp_ota_init();
    sampler_start();
    if (bsp_config()->cfg.web.enabled)
    {
        bsp_http_set_index(_binary_index_html_start,
                           embedded_len(_binary_index_html_start, _binary_index_html_end));
        (void)bsp_http_start(bsp_config()->cfg.web.port);
        bsp_camera_start();
    }
    serial_rx_start();
    supervisor_start(HH_SITE_NAME);
    mqtt_pub_start();
    zenoh_pub_start();
}
