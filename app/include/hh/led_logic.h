/* Ring and nav LED arbitration: default pattern from configuration, a single active command with
 * expiry, last valid writer wins. Pure logic; the BSP writes pixels and GPIOs. */
#ifndef HH_LED_LOGIC_H
#define HH_LED_LOGIC_H

#include <stdbool.h>
#include <stdint.h>

#include "hh/config.h"

typedef struct
{
    hh_led_pattern_t pattern;
    uint8_t r, g, b, w;
    uint8_t brightness;
    uint16_t period_ms;
} hh_ring_setting_t;

typedef enum
{
    HH_LED_SRC_DEFAULT = 0,
    HH_LED_SRC_MQTT,
    HH_LED_SRC_ROS,
    HH_LED_SRC_HTTP
} hh_led_source_t;

typedef struct
{
    hh_ring_setting_t def;
    hh_ring_setting_t cmd;
    bool cmd_active;
    hh_led_source_t source;
    uint64_t cmd_expires_ms; /* valid when cmd_active */
    uint8_t max_level;
    uint32_t change_count; /* bumps whenever the effective setting changes */
} hh_ring_logic_t;

typedef struct
{
    uint8_t r, g, b, w; /* scaled, capped; all zero in the off phase */
    bool on_phase;
} hh_ring_frame_t;

void hh_ring_init(hh_ring_logic_t *l, const hh_config_t *cfg);
/* Apply a validated command; `timeout_s` 0 = configured default. pattern 3 = restore default. */
void hh_ring_command(hh_ring_logic_t *l, uint8_t pattern, uint8_t r, uint8_t g, uint8_t b,
                     uint8_t w, uint8_t brightness, uint16_t period_ms, uint32_t timeout_s,
                     hh_led_source_t src, uint64_t now_ms, uint32_t default_timeout_s);
/* Change the default brightness (stored setting); an active command keeps its own. */
void hh_ring_set_default_brightness(hh_ring_logic_t *l, uint8_t brightness);
/* Expire the command when due; returns true when the effective setting changed. */
bool hh_ring_tick(hh_ring_logic_t *l, uint64_t now_ms);
const hh_ring_setting_t *hh_ring_effective(const hh_ring_logic_t *l);
/* Pixel values for this instant (blink phase from now_ms). */
void hh_ring_frame(const hh_ring_logic_t *l, uint64_t now_ms, hh_ring_frame_t *out);
/* Seconds until the active command expires, or 0 when none. */
uint32_t hh_ring_expires_in_s(const hh_ring_logic_t *l, uint64_t now_ms);

typedef struct
{
    hh_led_pattern_t pattern;
    uint16_t period_ms;
    bool port, stbd;
} hh_nav_logic_t;

void hh_nav_init(hh_nav_logic_t *n, const hh_config_t *cfg);
/* Commanded LED-on state for this instant (true = LED lit = GPIO driven low). */
void hh_nav_frame(const hh_nav_logic_t *n, uint64_t now_ms, bool *port_on, bool *stbd_on);

#endif
