#include "hh/json.h"
#include "hh/led_json.h"

static const char *pattern_str(hh_led_pattern_t p)
{
    switch (p)
    {
        case HH_LED_SOLID:
            return "solid";
        case HH_LED_BLINK:
            return "blink";
        default:
            return "off";
    }
}

static const char *source_str(hh_led_source_t s)
{
    switch (s)
    {
        case HH_LED_SRC_MQTT:
            return "mqtt";
        case HH_LED_SRC_ROS:
            return "ros";
        case HH_LED_SRC_HTTP:
            return "http";
        default:
            return "default";
    }
}

int hh_json_ring_state(const hh_ring_setting_t *s, hh_led_source_t source, uint32_t expires_in_s,
                       uint8_t count, const char *boot_id, uint32_t seq, uint64_t t_ms, char *out,
                       size_t cap)
{
    hh_jw_t w;
    hh_jw_init(&w, out, cap);
    hh_jw_obj_begin(&w, NULL);
    hh_jw_str(&w, "boot_id", boot_id);
    hh_jw_u32(&w, "seq", seq);
    hh_jw_u64(&w, "t_ms", t_ms);
    hh_jw_str(&w, "source", source_str(source));
    hh_jw_str(&w, "pattern", pattern_str(s->pattern));
    hh_jw_u32(&w, "r", s->r);
    hh_jw_u32(&w, "g", s->g);
    hh_jw_u32(&w, "b", s->b);
    hh_jw_u32(&w, "w", s->w);
    hh_jw_u32(&w, "brightness", s->brightness);
    hh_jw_u32(&w, "period_ms", s->period_ms);
    if (source == HH_LED_SRC_DEFAULT)
    {
        hh_jw_null(&w, "expires_in_s");
    }
    else
    {
        hh_jw_u32(&w, "expires_in_s", expires_in_s);
    }
    hh_jw_u32(&w, "count", count);
    hh_jw_obj_end(&w);
    return hh_jw_finish(&w);
}

int hh_json_nav_state(hh_led_pattern_t pattern, uint16_t period_ms, bool port, bool stbd,
                      const char *boot_id, uint32_t seq, uint64_t t_ms, char *out, size_t cap)
{
    hh_jw_t w;
    hh_jw_init(&w, out, cap);
    hh_jw_obj_begin(&w, NULL);
    hh_jw_str(&w, "boot_id", boot_id);
    hh_jw_u32(&w, "seq", seq);
    hh_jw_u64(&w, "t_ms", t_ms);
    hh_jw_str(&w, "source", "default");
    hh_jw_str(&w, "pattern", pattern_str(pattern));
    hh_jw_bool(&w, "port", port);
    hh_jw_bool(&w, "stbd", stbd);
    hh_jw_u32(&w, "period_ms", period_ms);
    hh_jw_obj_end(&w);
    return hh_jw_finish(&w);
}
