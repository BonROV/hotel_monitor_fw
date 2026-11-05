#include "hh/json.h"
#include "hh/leak.h"
#include "hh/telemetry_json.h"

static void common(hh_jw_t *w, const char *boot_id, uint32_t seq, uint64_t t_ms)
{
    hh_jw_str(w, "boot_id", boot_id);
    hh_jw_u32(w, "seq", seq);
    hh_jw_u64(w, "t_ms", t_ms);
}

int hh_json_analog(const hh_analog_sample_t *s, hh_ch_status_t status, hh_port_t port,
                   uint8_t channel_id, const char *boot_id, char *out, size_t cap)
{
    hh_jw_t w;
    bool valid = status == HH_CH_OK;
    hh_jw_init(&w, out, cap);
    hh_jw_obj_begin(&w, NULL);
    common(&w, boot_id, s->seq, s->t_ms);
    hh_jw_bool(&w, "valid", valid);
    hh_jw_str(&w, "status", hh_ch_status_str(status));
    hh_jw_u32(&w, "channel_id", channel_id);
    hh_jw_u32(&w, "type", 0); /* io_interfaces/RawAnalog TYPE_VOLTAGE */
    hh_jw_f32(&w, "scale", s->pga_fs_v);
    if (valid)
    {
        float volts = hh_raw_to_volts(s->raw, s->pga_fs_v);
        hh_jw_f32(&w, "proportional_value", (float)s->raw / 32768.0f);
        hh_jw_i32(&w, "raw", s->raw);
        hh_jw_f32(&w, "volts", volts);
        hh_jw_bool(&w, "saturated", s->raw >= 32767 || s->raw <= -32768);
        hh_jw_bool(&w, "over_vdd", volts > hh_port_vdd_v(port) + 0.3f);
    }
    else
    {
        hh_jw_null(&w, "proportional_value");
        hh_jw_null(&w, "raw");
        hh_jw_null(&w, "volts");
        hh_jw_null(&w, "saturated");
        hh_jw_null(&w, "over_vdd");
    }
    hh_jw_u32(&w, "sps", s->sps);
    hh_jw_obj_end(&w);
    return hh_jw_finish(&w);
}

int hh_json_leak(const hh_leak_sample_t *l, const hh_analog_sample_t *src,
                 hh_ch_status_t src_status, uint8_t channel_id, float wet_below_v,
                 float dry_above_v, const char *boot_id, char *out, size_t cap)
{
    hh_jw_t w;
    bool known = l->state != HH_LEAK_UNKNOWN;
    hh_jw_init(&w, out, cap);
    hh_jw_obj_begin(&w, NULL);
    common(&w, boot_id, l->seq, l->t_ms);
    hh_jw_bool(&w, "valid", known);
    hh_jw_u32(&w, "channel_id", channel_id);
    if (known)
    {
        hh_jw_bool(&w, "state", l->state == HH_LEAK_WET);
    }
    else
    {
        hh_jw_null(&w, "state");
    }
    hh_jw_str(&w, "label", hh_leak_state_str(l->state));
    if (src_status == HH_CH_OK)
    {
        hh_jw_f32(&w, "volts", hh_raw_to_volts(src->raw, src->pga_fs_v));
        hh_jw_i32(&w, "raw", src->raw);
    }
    else
    {
        hh_jw_null(&w, "volts");
        hh_jw_null(&w, "raw");
    }
    hh_jw_u32(&w, "wet_events", l->wet_events);
    if (l->last_wet_t_ms != 0)
    {
        hh_jw_u64(&w, "last_wet_t_ms", l->last_wet_t_ms);
    }
    else
    {
        hh_jw_null(&w, "last_wet_t_ms");
    }
    hh_jw_f32(&w, "wet_below_v", wet_below_v);
    hh_jw_f32(&w, "dry_above_v", dry_above_v);
    hh_jw_obj_end(&w);
    return hh_jw_finish(&w);
}

int hh_json_leak_event(const hh_leak_sample_t *l, uint8_t channel_id, hh_leak_state_t from,
                       const char *boot_id, char *out, size_t cap)
{
    hh_jw_t w;
    hh_jw_init(&w, out, cap);
    hh_jw_obj_begin(&w, NULL);
    common(&w, boot_id, l->seq, l->t_ms);
    hh_jw_u32(&w, "channel_id", channel_id);
    hh_jw_str(&w, "from", hh_leak_state_str(from));
    hh_jw_str(&w, "to", hh_leak_state_str(l->state));
    hh_jw_u32(&w, "wet_events", l->wet_events);
    hh_jw_obj_end(&w);
    return hh_jw_finish(&w);
}

int hh_json_ambient(const hh_ambient_sample_t *a, const char *boot_id, char *out, size_t cap)
{
    hh_jw_t w;
    hh_jw_init(&w, out, cap);
    hh_jw_obj_begin(&w, NULL);
    common(&w, boot_id, a->seq, a->t_ms);
    hh_jw_bool(&w, "valid", a->valid);
    if (a->valid)
    {
        hh_jw_f32(&w, "temperature_c", a->temperature_c);
        hh_jw_f32(&w, "relative_humidity", a->humidity_pct / 100.0f);
        hh_jw_f32(&w, "pressure_pa", a->pressure_pa);
        if (a->gas_ohm > 0.0f)
        {
            hh_jw_f32(&w, "gas_ohm", a->gas_ohm);
        }
        else
        {
            hh_jw_null(&w, "gas_ohm");
        }
    }
    else
    {
        hh_jw_null(&w, "temperature_c");
        hh_jw_null(&w, "relative_humidity");
        hh_jw_null(&w, "pressure_pa");
        hh_jw_null(&w, "gas_ohm");
    }
    hh_jw_obj_end(&w);
    return hh_jw_finish(&w);
}

int hh_json_bender(const hh_bender_ch_t *c, uint8_t channel_id, bool valid, const char *boot_id,
                   char *out, size_t cap)
{
    hh_jw_t w;
    hh_jw_init(&w, out, cap);
    hh_jw_obj_begin(&w, NULL);
    common(&w, boot_id, c->seq, c->t_ms);
    hh_jw_bool(&w, "valid", valid);
    hh_jw_u32(&w, "channel_id", channel_id);
    if (valid)
    {
        hh_jw_u32(&w, "status", c->last.ok ? 1 : 0);
        hh_jw_bool(&w, "fault", !c->last.ok);
        hh_jw_u32(&w, "resistance_kohm", c->last.resistance_kohm);
        hh_jw_u32(&w, "period_us", c->last.period_us);
        hh_jw_u32(&w, "high_us", c->last.high_us);
        hh_jw_u32(&w, "duty_permille", c->last.duty_permille);
    }
    else
    {
        hh_jw_null(&w, "status");
        hh_jw_null(&w, "fault");
        hh_jw_null(&w, "resistance_kohm");
        hh_jw_null(&w, "period_us");
        hh_jw_null(&w, "high_us");
        hh_jw_null(&w, "duty_permille");
    }
    hh_jw_obj_end(&w);
    return hh_jw_finish(&w);
}
