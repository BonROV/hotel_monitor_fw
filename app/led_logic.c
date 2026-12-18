#include <string.h>

#include "hh/led_logic.h"

void hh_ring_init(hh_ring_logic_t *l, const hh_config_t *cfg)
{
    memset(l, 0, sizeof(*l));
    l->def.pattern = cfg->ring.def_pattern;
    l->def.r = cfg->ring.def_r;
    l->def.g = cfg->ring.def_g;
    l->def.b = cfg->ring.def_b;
    l->def.w = cfg->ring.def_w;
    l->def.brightness = cfg->ring.def_brightness;
    l->def.period_ms = cfg->ring.def_period_ms;
    l->max_level = cfg->ring.max_level;
    l->source = HH_LED_SRC_DEFAULT;
}

void hh_ring_command(hh_ring_logic_t *l, uint8_t pattern, uint8_t r, uint8_t g, uint8_t b,
                     uint8_t w, uint8_t brightness, uint16_t period_ms, uint32_t timeout_s,
                     hh_led_source_t src, uint64_t now_ms, uint32_t default_timeout_s)
{
    if (pattern >= 3)
    {
        /* "default": cancel any command */
        if (l->cmd_active)
        {
            l->cmd_active = false;
            l->source = HH_LED_SRC_DEFAULT;
            l->change_count++;
        }
        return;
    }
    l->cmd.pattern = (hh_led_pattern_t)pattern;
    l->cmd.r = r;
    l->cmd.g = g;
    l->cmd.b = b;
    l->cmd.w = w;
    l->cmd.brightness = brightness;
    l->cmd.period_ms = period_ms == 0 ? 500 : period_ms;
    l->cmd_active = true;
    l->source = src;
    l->cmd_expires_ms =
        now_ms + (uint64_t)(timeout_s == 0 ? default_timeout_s : timeout_s) * 1000ULL;
    l->change_count++;
}

void hh_ring_set_default_brightness(hh_ring_logic_t *l, uint8_t brightness)
{
    if (l->def.brightness != brightness)
    {
        l->def.brightness = brightness;
        l->change_count++;
    }
}

bool hh_ring_tick(hh_ring_logic_t *l, uint64_t now_ms)
{
    if (l->cmd_active && now_ms >= l->cmd_expires_ms)
    {
        l->cmd_active = false;
        l->source = HH_LED_SRC_DEFAULT;
        l->change_count++;
        return true;
    }
    return false;
}

const hh_ring_setting_t *hh_ring_effective(const hh_ring_logic_t *l)
{
    return l->cmd_active ? &l->cmd : &l->def;
}

static uint8_t scale(uint8_t v, uint8_t brightness, uint8_t cap)
{
    uint32_t s = ((uint32_t)v * brightness + 127u) / 255u;
    return (uint8_t)(s > cap ? cap : s);
}

void hh_ring_frame(const hh_ring_logic_t *l, uint64_t now_ms, hh_ring_frame_t *out)
{
    const hh_ring_setting_t *s = hh_ring_effective(l);
    bool on = true;
    if (s->pattern == HH_LED_OFF)
    {
        on = false;
    }
    else if (s->pattern == HH_LED_BLINK)
    {
        uint64_t period = s->period_ms == 0 ? 500u : s->period_ms;
        on = (now_ms % period) < period / 2u;
    }
    out->on_phase = on;
    out->r = on ? scale(s->r, s->brightness, l->max_level) : 0;
    out->g = on ? scale(s->g, s->brightness, l->max_level) : 0;
    out->b = on ? scale(s->b, s->brightness, l->max_level) : 0;
    out->w = on ? scale(s->w, s->brightness, l->max_level) : 0;
}

uint32_t hh_ring_expires_in_s(const hh_ring_logic_t *l, uint64_t now_ms)
{
    if (!l->cmd_active || l->cmd_expires_ms <= now_ms)
    {
        return 0;
    }
    return (uint32_t)((l->cmd_expires_ms - now_ms + 999u) / 1000u);
}

void hh_nav_init(hh_nav_logic_t *n, const hh_config_t *cfg)
{
    n->pattern = cfg->nav.def_pattern;
    n->period_ms = cfg->nav.def_period_ms;
    n->port = cfg->nav.def_port;
    n->stbd = cfg->nav.def_stbd;
}

void hh_nav_frame(const hh_nav_logic_t *n, uint64_t now_ms, bool *port_on, bool *stbd_on)
{
    bool on = true;
    if (n->pattern == HH_LED_OFF)
    {
        on = false;
    }
    else if (n->pattern == HH_LED_BLINK)
    {
        uint64_t period = n->period_ms == 0 ? 2000u : n->period_ms;
        on = (now_ms % period) < period / 2u;
    }
    *port_on = on && n->port;
    *stbd_on = on && n->stbd;
}
