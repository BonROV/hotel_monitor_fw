/* LED controller: the only writer of the ring data line (SK6812 GRBW over RMT) and the nav GPIOs.
 * Ring commands arrive through a bounded queue; arbitration and expiry live in app/led_logic. */
#include <string.h>

#include "driver/gpio.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "led_strip.h"

#include "bsp/board_hotel_revc.h"
#include "bsp/bsp.h"

static const char *TAG = "led_ctrl";

#define TICK_MS 10
/* Default brightness set from the web page; overrides ring_led.default.brightness. */
#define NVS_NS         "ringdef"
#define NVS_KEY_BRIGHT "bright"

static led_strip_handle_t s_strip;
static QueueHandle_t s_cmd_queue;
static SemaphoreHandle_t s_state_lock;
static hh_ring_logic_t s_ring;
static hh_nav_logic_t s_nav;
static hh_ring_frame_t s_last_frame;
static bool s_last_frame_valid;
static bool s_nav_port_last = true, s_nav_stbd_last = true; /* "on" so the first tick writes */
static volatile uint32_t s_change_count;
static QueueHandle_t s_bright_queue; /* pending default brightness, newest wins */

static void write_ring(const hh_ring_frame_t *fr)
{
    const hh_config_t *cfg = &bsp_config()->cfg;
    if (s_strip == NULL)
    {
        return;
    }
    if (!fr->on_phase)
    {
        (void)led_strip_clear(s_strip);
        return;
    }
    for (uint32_t i = 0; i < cfg->ring.count; i++)
    {
        (void)led_strip_set_pixel_rgbw(s_strip, i, fr->r, fr->g, fr->b, fr->w);
    }
    (void)led_strip_refresh(s_strip); /* bounded: one frame of RMT output */
}

static void write_nav(bool port_on, bool stbd_on)
{
    gpio_set_level(BOARD_NAV_PORT_GPIO, port_on ? 0 : 1); /* active-low sinks */
    gpio_set_level(BOARD_NAV_STBD_GPIO, stbd_on ? 0 : 1);
}

static void led_task(void *arg)
{
    (void)arg;
    const hh_config_t *cfg = &bsp_config()->cfg;
    hh_cmd_t cmd;

    bsp_wdt_subscribe("led_ctrl");
    for (;;)
    {
        uint64_t now = bsp_time_ms();
        while (xQueueReceive(s_cmd_queue, &cmd, 0) == pdTRUE)
        {
            xSemaphoreTake(s_state_lock, portMAX_DELAY);
            hh_ring_command(&s_ring, cmd.ring.pattern, cmd.ring.r, cmd.ring.g, cmd.ring.b,
                            cmd.ring.w, cmd.ring.brightness, cmd.ring.period_ms, cmd.ring.timeout_s,
                            cmd.source == HH_CMD_SRC_ROS    ? HH_LED_SRC_ROS
                            : cmd.source == HH_CMD_SRC_HTTP ? HH_LED_SRC_HTTP
                                                            : HH_LED_SRC_MQTT,
                            now, cfg->ring.command_timeout_s);
            xSemaphoreGive(s_state_lock);
            s_change_count++;
        }
        xSemaphoreTake(s_state_lock, portMAX_DELAY);
        if (hh_ring_tick(&s_ring, now))
        {
            s_change_count++;
        }
        uint8_t def_bright;
        if (xQueueReceive(s_bright_queue, &def_bright, 0) == pdTRUE)
        {
            hh_ring_set_default_brightness(&s_ring, def_bright);
            s_change_count++;
        }
        hh_ring_frame_t fr;
        hh_ring_frame(&s_ring, now, &fr);
        bool port_on, stbd_on;
        hh_nav_frame(&s_nav, now, &port_on, &stbd_on);
        xSemaphoreGive(s_state_lock);

        if (cfg->ring.enabled &&
            (!s_last_frame_valid || memcmp(&fr, &s_last_frame, sizeof(fr)) != 0))
        {
            write_ring(&fr);
            s_last_frame = fr;
            s_last_frame_valid = true;
        }
        if (cfg->nav.enabled && (port_on != s_nav_port_last || stbd_on != s_nav_stbd_last))
        {
            write_nav(port_on, stbd_on);
            s_nav_port_last = port_on;
            s_nav_stbd_last = stbd_on;
        }
        bsp_wdt_feed();
        vTaskDelay(pdMS_TO_TICKS(TICK_MS));
    }
}

void led_ctrl_start(void)
{
    const hh_config_t *cfg = &bsp_config()->cfg;
    s_cmd_queue = xQueueCreate(1, sizeof(hh_cmd_t)); /* newest command wins */
    s_bright_queue = xQueueCreate(1, sizeof(uint8_t));
    s_state_lock = xSemaphoreCreateMutex();
    hh_ring_init(&s_ring, cfg);
    hh_nav_init(&s_nav, cfg);
    uint8_t stored;
    if (bsp_nvs_get_u8(NVS_NS, NVS_KEY_BRIGHT, &stored) == HH_OK)
    {
        s_ring.def.brightness = stored;
    }

    if (cfg->ring.enabled)
    {
        led_strip_config_t strip = {
            .strip_gpio_num = BOARD_RING_DATA_GPIO,
            .max_leds = cfg->ring.count,
            .led_model = LED_MODEL_SK6812,
            .color_component_format = LED_STRIP_COLOR_COMPONENT_FMT_GRBW,
        };
        led_strip_rmt_config_t rmt = {
            .resolution_hz = 10 * 1000 * 1000,
            .flags.with_dma = false,
        };
        if (led_strip_new_rmt_device(&strip, &rmt, &s_strip) != ESP_OK)
        {
            ESP_LOGE(TAG, "ring init failed on GPIO%d", BOARD_RING_DATA_GPIO);
            s_strip = NULL;
        }
        else
        {
            (void)led_strip_clear(s_strip); /* documented safe start: all pixels off */
        }
    }
    xTaskCreate(led_task, "led_ctrl", 3072, NULL, 8, NULL);
}

/* Called from any task (MQTT event, HTTP handler, zenoh executor). The one-deep overwrite queue
 * means a command is applied on the next 10 ms tick and a burst keeps only the latest; never "queue
 * full". */
bool led_ctrl_submit(const hh_cmd_t *cmd)
{
    const hh_config_t *cfg = &bsp_config()->cfg;
    if (s_cmd_queue == NULL || !cfg->ring.enabled || !cfg->ring.commands_enabled)
    {
        return false;
    }
    return xQueueOverwrite(s_cmd_queue, cmd) == pdTRUE;
}

bool led_ctrl_set_default_brightness(uint8_t brightness)
{
    const hh_config_t *cfg = &bsp_config()->cfg;
    if (s_bright_queue == NULL || !cfg->ring.enabled || !cfg->ring.commands_enabled ||
        bsp_nvs_set_u8(NVS_NS, NVS_KEY_BRIGHT, brightness) != HH_OK)
    {
        return false;
    }
    return xQueueOverwrite(s_bright_queue, &brightness) == pdTRUE;
}

void led_ctrl_off_now(void)
{
    if (s_strip != NULL)
    {
        (void)led_strip_clear(s_strip);
    }
}

uint32_t led_ctrl_change_count(void)
{
    return s_change_count;
}

void led_ctrl_state(bsp_led_state_t *out)
{
    uint64_t now = bsp_time_ms();
    memset(out, 0, sizeof(*out));
    if (s_state_lock == NULL)
    {
        return;
    }
    xSemaphoreTake(s_state_lock, portMAX_DELAY);
    out->ring = *hh_ring_effective(&s_ring);
    out->source = s_ring.source;
    out->expires_in_s = hh_ring_expires_in_s(&s_ring, now);
    out->def_brightness = s_ring.def.brightness;
    out->nav_pattern = s_nav.pattern;
    out->nav_period_ms = s_nav.period_ms;
    out->nav_port = s_nav.port;
    out->nav_stbd = s_nav.stbd;
    xSemaphoreGive(s_state_lock);
}
