/* Drive every firmware-controlled output to its documented safe level before anything else runs.
 * Nav LEDs are active-low sinks (high = off). The ring data line idles low; the pixels keep
 * whatever frame they last latched until led_ctrl writes one (Phase 4). */
#include "driver/gpio.h"

#include "bsp/board_hotel_revc.h"
#include "bsp/bsp.h"

void bsp_gpio_safe_init(void)
{
    const gpio_config_t out = {
        .pin_bit_mask = (1ULL << BOARD_NAV_PORT_GPIO) | (1ULL << BOARD_NAV_STBD_GPIO) |
                        (1ULL << BOARD_RING_DATA_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_set_level(BOARD_NAV_PORT_GPIO, 1);
    gpio_set_level(BOARD_NAV_STBD_GPIO, 1);
    gpio_set_level(BOARD_RING_DATA_GPIO, 0);
    gpio_config(&out);
    gpio_set_level(BOARD_NAV_PORT_GPIO, 1);
    gpio_set_level(BOARD_NAV_STBD_GPIO, 1);
    gpio_set_level(BOARD_RING_DATA_GPIO, 0);
}
