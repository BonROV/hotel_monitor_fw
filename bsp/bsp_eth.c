/* Ethernet on the ESP32-P4-Nano: IP101 PHY, RMII, pins from the legacy image. */
#include <stdatomic.h>
#include <stdio.h>
#include <string.h>

#include "esp_eth.h"
#include "esp_eth_phy.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "lwip/ip4_addr.h"

#include "bsp/board_hotel_revc.h"
#include "bsp/bsp.h"

static const char *TAG = "bsp_eth";

static atomic_bool s_link_up;
static atomic_bool s_ip_ok;
static char s_ip_str[16] = "0.0.0.0";
static esp_netif_t *s_netif;

static void eth_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    (void)base;
    (void)data;
    switch (id)
    {
        case ETHERNET_EVENT_CONNECTED:
            atomic_store(&s_link_up, true);
            ESP_LOGI(TAG, "link up");
            break;
        case ETHERNET_EVENT_DISCONNECTED:
            atomic_store(&s_link_up, false);
            atomic_store(&s_ip_ok, false);
            ESP_LOGW(TAG, "link down");
            break;
        default:
            break;
    }
}

static void ip_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    (void)base;
    if (id == IP_EVENT_ETH_GOT_IP)
    {
        const ip_event_got_ip_t *ev = (const ip_event_got_ip_t *)data;
        snprintf(s_ip_str, sizeof(s_ip_str), IPSTR, IP2STR(&ev->ip_info.ip));
        atomic_store(&s_ip_ok, true);
        ESP_LOGI(TAG, "ip %s", s_ip_str);
    }
    else if (id == IP_EVENT_ETH_LOST_IP)
    {
        atomic_store(&s_ip_ok, false);
        ESP_LOGW(TAG, "ip lost");
    }
}

static void apply_static(const hh_config_t *cfg)
{
    esp_netif_ip_info_t info = {0};
    esp_netif_dns_info_t dns = {0};
    info.ip.addr = ipaddr_addr(cfg->network.ip);
    info.netmask.addr = ipaddr_addr(cfg->network.netmask);
    info.gw.addr = ipaddr_addr(cfg->network.gateway);
    dns.ip.u_addr.ip4.addr = ipaddr_addr(cfg->network.dns);
    dns.ip.type = ESP_IPADDR_TYPE_V4;
    (void)esp_netif_dhcpc_stop(s_netif);
    (void)esp_netif_set_ip_info(s_netif, &info);
    (void)esp_netif_set_dns_info(s_netif, ESP_NETIF_DNS_MAIN, &dns);
}

void bsp_eth_start(void)
{
    const bsp_config_t *bc = bsp_config();

    esp_netif_config_t ncfg = ESP_NETIF_DEFAULT_ETH();
    s_netif = esp_netif_new(&ncfg);
    (void)esp_netif_set_hostname(s_netif, bc->names.hostname);

    eth_mac_config_t mac_config = ETH_MAC_DEFAULT_CONFIG();
    eth_phy_config_t phy_config = ETH_PHY_DEFAULT_CONFIG();
    phy_config.phy_addr = BOARD_ETH_PHY_ADDR;
    phy_config.reset_gpio_num = BOARD_ETH_PHY_RST_GPIO;

    eth_esp32_emac_config_t emac = ETH_ESP32_EMAC_DEFAULT_CONFIG();
    emac.smi_gpio.mdc_num = BOARD_ETH_MDC_GPIO;
    emac.smi_gpio.mdio_num = BOARD_ETH_MDIO_GPIO;

    esp_eth_mac_t *mac = esp_eth_mac_new_esp32(&emac, &mac_config);
    esp_eth_phy_t *phy = esp_eth_phy_new_ip101(&phy_config);

    esp_eth_handle_t eth = NULL;
    esp_eth_config_t config = ETH_DEFAULT_CONFIG(mac, phy);
    ESP_ERROR_CHECK(esp_eth_driver_install(&config, &eth));
    ESP_ERROR_CHECK(esp_netif_attach(s_netif, esp_eth_new_netif_glue(eth)));
    ESP_ERROR_CHECK(esp_event_handler_register(ETH_EVENT, ESP_EVENT_ANY_ID, &eth_event, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, ESP_EVENT_ANY_ID, &ip_event, NULL));

    if (bc->cfg.network.mode == HH_NET_STATIC)
    {
        apply_static(&bc->cfg);
    }
    ESP_ERROR_CHECK(esp_eth_start(eth));
}

bool bsp_eth_link_up(void)
{
    return atomic_load(&s_link_up);
}

bool bsp_eth_ip_ok(void)
{
    return atomic_load(&s_ip_ok);
}

const char *bsp_eth_ip_str(void)
{
    return s_ip_str;
}

void bsp_eth_mac(uint8_t mac[6])
{
    if (esp_read_mac(mac, ESP_MAC_ETH) != ESP_OK)
    {
        memset(mac, 0, 6);
    }
}
