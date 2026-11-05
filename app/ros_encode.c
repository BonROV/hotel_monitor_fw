#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "picoserdes.h"

#include "hh/leak.h"
#include "hh/ros_encode.h"

#define ENCAP_LEN 4

static int begin(ucdrBuffer *w, uint8_t *buf, size_t cap)
{
    if (cap <= ENCAP_LEN)
    {
        return -1;
    }
    buf[0] = 0x00; /* CDR_LE */
    buf[1] = 0x01;
    buf[2] = 0x00;
    buf[3] = 0x00;
    ucdr_init_buffer(w, buf + ENCAP_LEN, (uint32_t)(cap - ENCAP_LEN));
    return 0;
}

static int finish(const ucdrBuffer *w, bool ok)
{
    if (!ok || w->error)
    {
        return -1;
    }
    return (int)(ENCAP_LEN + ucdr_buffer_length(w));
}

/* header.frame_id is always empty: these are environmental and power readings with no transform.
 * (rstring is a mutable char*, picoserdes only reads it.) */
static char s_no_frame[1] = "";

static ros_Header header(hh_ros_stamp_t stamp)
{
    ros_Header h;
    h.stamp.sec = stamp.sec;
    h.stamp.nanosec = stamp.nanosec;
    h.frame_id = s_no_frame;
    return h;
}

int hh_ros_encode_analog_array(const hh_snapshot_t *snap, hh_port_t port, const hh_config_t *cfg,
                               uint64_t now_ms, hh_ros_stamp_t stamp, uint8_t *buf, size_t cap)
{
    ucdrBuffer w;
    ros_RawAnalog ch[HH_MAX_CH_PER_PORT];
    ros_RawAnalogArray m;
    uint32_t n = 0;
    uint32_t stale_ms = 3u * cfg->sampling.period_ms;

    if (begin(&w, buf, cap) < 0)
    {
        return -1;
    }
    for (int c = 0; c < hh_port_num_ch[port]; c++)
    {
        const hh_analog_sample_t *s = &snap->analog[port][c];
        if (!cfg->port[port].ch[c].enabled || hh_sample_status(s, now_ms, stale_ms) != HH_CH_OK)
        {
            continue; /* invalid channels are omitted, never zero */
        }
        ch[n].channel_id = cfg->port[port].ch[c].channel_id;
        ch[n].type = 0; /* TYPE_VOLTAGE */
        ch[n].scale = s->pga_fs_v;
        ch[n].proportional_value = (float)s->raw / 32768.0f;
        n++;
    }
    m.header = header(stamp);
    m.analogs.data = ch;
    m.analogs.n_elements = n;
    m.analogs.n_deserialized = 0;
    return finish(&w, ps_ser_ros_RawAnalogArray(&w, &m));
}

int hh_ros_encode_digital_array(const hh_snapshot_t *snap, const hh_config_t *cfg,
                                hh_ros_stamp_t stamp, uint8_t *buf, size_t cap)
{
    ucdrBuffer w;
    ros_RawDigital ch[HH_NUM_LEAK_CH];
    ros_RawDigitalArray m;
    uint32_t n = 0;

    if (begin(&w, buf, cap) < 0)
    {
        return -1;
    }
    for (int c = 0; c < HH_NUM_LEAK_CH; c++)
    {
        const hh_leak_sample_t *l = &snap->leak[c];
        if (!cfg->leak.ch[c].enabled || l->state == HH_LEAK_UNKNOWN)
        {
            continue; /* unknown is omitted; consumers must treat a missing channel as unknown */
        }
        ch[n].channel_id = cfg->leak.ch[c].channel_id;
        ch[n].state = l->state == HH_LEAK_WET;
        n++;
    }
    m.header = header(stamp);
    m.digitals.data = ch;
    m.digitals.n_elements = n;
    m.digitals.n_deserialized = 0;
    return finish(&w, ps_ser_ros_RawDigitalArray(&w, &m));
}

int hh_ros_encode_temperature(float celsius, hh_ros_stamp_t stamp, uint8_t *buf, size_t cap)
{
    ucdrBuffer w;
    ros_Temperature m;
    if (begin(&w, buf, cap) < 0)
    {
        return -1;
    }
    m.header = header(stamp);
    m.temperature = (double)celsius;
    m.variance = 0.0;
    return finish(&w, ps_ser_ros_Temperature(&w, &m));
}

int hh_ros_encode_relative_humidity(float ratio, hh_ros_stamp_t stamp, uint8_t *buf, size_t cap)
{
    ucdrBuffer w;
    ros_RelativeHumidity m;
    if (begin(&w, buf, cap) < 0)
    {
        return -1;
    }
    m.header = header(stamp);
    m.relative_humidity = (double)ratio;
    m.variance = 0.0;
    return finish(&w, ps_ser_ros_RelativeHumidity(&w, &m));
}

int hh_ros_encode_fluid_pressure(float pascal, hh_ros_stamp_t stamp, uint8_t *buf, size_t cap)
{
    ucdrBuffer w;
    ros_FluidPressure m;
    if (begin(&w, buf, cap) < 0)
    {
        return -1;
    }
    m.header = header(stamp);
    m.fluid_pressure = (double)pascal;
    m.variance = 0.0;
    return finish(&w, ps_ser_ros_FluidPressure(&w, &m));
}

int hh_ros_encode_raw_packet(const uint8_t *data, size_t len, hh_ros_stamp_t stamp, uint8_t *buf,
                             size_t cap)
{
    ucdrBuffer w;
    ros_RawPacket m;
    if (begin(&w, buf, cap) < 0)
    {
        return -1;
    }
    m.header = header(stamp);
    m.data.data = (uint8_t *)data;
    m.data.n_elements = (uint32_t)len;
    m.data.n_deserialized = 0;
    return finish(&w, ps_ser_ros_RawPacket(&w, &m));
}

int hh_ros_encode_color_rgba(uint8_t r, uint8_t g, uint8_t b, uint8_t w8, uint8_t *buf, size_t cap)
{
    ucdrBuffer w;
    ros_ColorRGBA m = {(float)r / 255.0f, (float)g / 255.0f, (float)b / 255.0f, (float)w8 / 255.0f};
    if (begin(&w, buf, cap) < 0)
    {
        return -1;
    }
    return finish(&w, ps_ser_ros_ColorRGBA(&w, &m));
}

int hh_ros_encode_nav_digital(bool port_on, bool stbd_on, hh_ros_stamp_t stamp, uint8_t *buf,
                              size_t cap)
{
    ucdrBuffer w;
    ros_RawDigital ch[2] = {{.channel_id = 0, .state = port_on},
                            {.channel_id = 1, .state = stbd_on}};
    ros_RawDigitalArray m;
    if (begin(&w, buf, cap) < 0)
    {
        return -1;
    }
    m.header = header(stamp);
    m.digitals.data = ch;
    m.digitals.n_elements = 2;
    m.digitals.n_deserialized = 0;
    return finish(&w, ps_ser_ros_RawDigitalArray(&w, &m));
}

int hh_ros_encode_bender_array(const hh_bender_state_t *b, uint64_t now_ms, hh_ros_stamp_t stamp,
                               uint8_t *buf, size_t cap)
{
    ucdrBuffer w;
    ros_RawAnalog ch[HH_BENDER_CH];
    ros_RawAnalogArray m;
    uint32_t n = 0;

    if (begin(&w, buf, cap) < 0)
    {
        return -1;
    }
    for (int c = 0; c < HH_BENDER_CH; c++)
    {
        if (!hh_bender_ch_valid(&b->ch[c], now_ms))
        {
            continue;
        }
        ch[n].channel_id = b->ch[c].last.id;
        ch[n].type = 0; /* TYPE_VOLTAGE, as ixys_driver tags its kOhm readings */
        ch[n].scale = 1.0f;
        ch[n].proportional_value = (float)b->ch[c].last.resistance_kohm;
        n++;
    }
    m.header = header(stamp);
    m.analogs.data = ch;
    m.analogs.n_elements = n;
    m.analogs.n_deserialized = 0;
    return finish(&w, ps_ser_ros_RawAnalogArray(&w, &m));
}

int hh_ros_encode_bender_fault(const hh_bender_state_t *b, uint64_t now_ms, hh_ros_stamp_t stamp,
                               uint8_t *buf, size_t cap)
{
    ucdrBuffer w;
    ros_RawDigital ch[HH_BENDER_CH];
    ros_RawDigitalArray m;
    uint32_t n = 0;

    if (begin(&w, buf, cap) < 0)
    {
        return -1;
    }
    for (int c = 0; c < HH_BENDER_CH; c++)
    {
        if (!hh_bender_ch_valid(&b->ch[c], now_ms))
        {
            continue;
        }
        ch[n].channel_id = b->ch[c].last.id;
        ch[n].state = !b->ch[c].last.ok;
        n++;
    }
    m.header = header(stamp);
    m.digitals.data = ch;
    m.digitals.n_elements = n;
    m.digitals.n_deserialized = 0;
    return finish(&w, ps_ser_ros_RawDigitalArray(&w, &m));
}

/* ---- diagnostics ---- */

#define MAX_STATUS 4
#define MAX_KV     10
#define STR_POOL   1536

typedef struct
{
    char pool[STR_POOL];
    size_t used;
} arena_t;

static char *astr(arena_t *a, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
static char *astr(arena_t *a, const char *fmt, ...)
{
    va_list ap;
    char *out = a->pool + a->used;
    size_t cap = a->used < STR_POOL ? STR_POOL - a->used : 0;
    va_start(ap, fmt);
    int n = vsnprintf(out, cap, fmt, ap);
    va_end(ap);
    if (n < 0 || (size_t)n >= cap)
    {
        static char empty[] = "";
        return empty; /* out of scratch: degrade to an empty string rather than overflow */
    }
    a->used += (size_t)n + 1;
    return out;
}

typedef struct
{
    ros_DiagnosticStatus st[MAX_STATUS];
    ros_KeyValue kv[MAX_STATUS][MAX_KV];
    uint32_t n;
} diag_t;

static ros_DiagnosticStatus *add_status(diag_t *d, arena_t *a, uint8_t level, const char *node,
                                        const char *component, const char *message, const char *hw)
{
    if (d->n >= MAX_STATUS)
    {
        return NULL;
    }
    ros_DiagnosticStatus *s = &d->st[d->n];
    s->level = level;
    s->name = astr(a, "%s: %s", node, component);
    s->message = astr(a, "%s", message);
    s->hardware_id = astr(a, "%s", hw);
    s->values.data = d->kv[d->n];
    s->values.n_elements = 0;
    s->values.n_deserialized = 0;
    d->n++;
    return s;
}

static void add_kv(ros_DiagnosticStatus *s, arena_t *a, const char *key, const char *fmt, ...)
    __attribute__((format(printf, 4, 5)));
static void add_kv(ros_DiagnosticStatus *s, arena_t *a, const char *key, const char *fmt, ...)
{
    if (s == NULL || s->values.n_elements >= MAX_KV)
    {
        return;
    }
    char val[48];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(val, sizeof(val), fmt, ap);
    va_end(ap);
    ros_KeyValue *kv = &s->values.data[s->values.n_elements++];
    kv->key = astr(a, "%s", key);
    kv->value = astr(a, "%s", val);
}

int hh_ros_encode_diagnostics(const hh_health_t *h, const hh_snapshot_t *snap,
                              const hh_bender_state_t *bender, const hh_config_t *cfg,
                              uint64_t now_ms, const hh_diag_ident_t *id, hh_ros_stamp_t stamp,
                              uint8_t *buf, size_t cap)
{
    static arena_t arena;
    static diag_t d;
    ucdrBuffer w;
    ros_DiagnosticArray m;
    enum
    {
        OK = 0,
        WARN = 1,
        ERROR = 2,
        STALE = 3
    };
    static const char *const port_name[HH_NUM_PORTS] = {"j1", "j2", "j3", "j4"};

    arena.used = 0;
    d.n = 0;
    if (begin(&w, buf, cap) < 0)
    {
        return -1;
    }

    /* leak: ERROR on any WET channel, WARN while a channel is unknown */
    {
        uint8_t level = OK;
        const char *msg = "dry";
        for (int c = 0; c < HH_NUM_LEAK_CH; c++)
        {
            if (snap->leak[c].state == HH_LEAK_WET)
            {
                level = ERROR;
                msg = "WET";
            }
            else if (snap->leak[c].state == HH_LEAK_UNKNOWN && level == OK)
            {
                level = WARN;
                msg = "unknown";
            }
        }
        ros_DiagnosticStatus *s =
            add_status(&d, &arena, level, id->prefix, "leak", msg, id->prefix);
        for (int c = 0; c < HH_NUM_LEAK_CH; c++)
        {
            char key[8];
            snprintf(key, sizeof(key), "ch%d", c);
            add_kv(s, &arena, key, "%s", hh_leak_state_str(snap->leak[c].state));
        }
    }

    /* bender: level from the device's own status flag; kOhm thresholds are topside policy */
    if (bender != NULL)
    {
        uint8_t level = STALE;
        char msg[40] = "no frames";
        for (int c = 0; c < HH_BENDER_CH; c++)
        {
            if (!hh_bender_ch_valid(&bender->ch[c], now_ms))
            {
                continue;
            }
            if (!bender->ch[c].last.ok)
            {
                level = ERROR;
                snprintf(msg, sizeof(msg), "fault ch%u", (unsigned)bender->ch[c].last.id);
            }
            else if (level == STALE)
            {
                level = OK;
                snprintf(msg, sizeof(msg), "ok");
            }
        }
        if (level == STALE && (bender->bad_checksum + bender->unparsed) > 0)
        {
            level = WARN;
            snprintf(msg, sizeof(msg), "unparsed frames");
        }
        ros_DiagnosticStatus *s =
            add_status(&d, &arena, level, id->prefix, "bender", msg, id->prefix);
        for (int c = 0; c < HH_BENDER_CH; c++)
        {
            char key[8];
            snprintf(key, sizeof(key), "ch%d", c);
            if (hh_bender_ch_valid(&bender->ch[c], now_ms))
            {
                add_kv(s, &arena, key, "%u kOhm%s", (unsigned)bender->ch[c].last.resistance_kohm,
                       bender->ch[c].last.ok ? "" : " fault");
            }
            else
            {
                add_kv(s, &arena, key, "%s", bender->ch[c].seq ? "stale" : "none");
            }
        }
        add_kv(s, &arena, "bad_frames", "%u", (unsigned)(bender->bad_checksum + bender->unparsed));
    }

    /* adc: one status; an enabled port whose ADC is absent (no 24 V on J3/J4) or erroring is WARN
     */
    {
        uint8_t level = OK;
        char msg[48] = "ok";
        uint32_t errors = 0;
        for (int p = 0; p < HH_NUM_PORTS; p++)
        {
            errors += h->adc[p].errors;
            if (cfg->port[p].enabled && !h->adc[p].present)
            {
                level = WARN;
                size_t used = strlen(msg);
                snprintf(msg + (msg[0] == 'o' ? 0 : used), sizeof(msg) - (msg[0] == 'o' ? 0 : used),
                         "%s%s absent", msg[0] == 'o' ? "" : " ", port_name[p]);
            }
        }
        if (errors > 0 && level == OK)
        {
            level = WARN;
            snprintf(msg, sizeof(msg), "bus errors");
        }
        ros_DiagnosticStatus *s = add_status(&d, &arena, level, id->prefix, "adc", msg, id->prefix);
        for (int p = 0; p < HH_NUM_PORTS; p++)
        {
            add_kv(s, &arena, port_name[p], "%s",
                   !cfg->port[p].enabled ? "disabled"
                   : h->adc[p].present   ? "ok"
                                         : "absent");
        }
        add_kv(s, &arena, "errors", "%u", (unsigned)errors);
    }

    /* system: liveness and the small facts an operator asks for first */
    {
        bool ok = h->self_test_passed && (!cfg->mqtt.enabled || h->mqtt.connected);
        ros_DiagnosticStatus *s = add_status(&d, &arena, ok ? OK : WARN, id->prefix, "system",
                                             !h->self_test_passed ? "self-test pending"
                                             : ok                 ? "ok"
                                                                  : "mqtt down",
                                             id->prefix);
        add_kv(s, &arena, "device", "%s", id->device);
        add_kv(s, &arena, "fw", "%s", id->fw);
        add_kv(s, &arena, "uptime_s", "%u", (unsigned)h->uptime_s);
        add_kv(s, &arena, "internal_free", "%u", (unsigned)h->internal_free);
        add_kv(s, &arena, "sweeps", "%u", (unsigned)h->sampler.sweeps);
        add_kv(s, &arena, "overruns", "%u", (unsigned)h->sampler.overruns);
        if (cfg->mqtt.enabled)
        {
            add_kv(s, &arena, "mqtt", "%s", h->mqtt.connected ? "connected" : "down");
        }
        add_kv(s, &arena, "pub_fail", "%u", (unsigned)(h->mqtt.pub_fail + h->zenoh.pub_fail));
        if (cfg->ambient.enabled)
        {
            add_kv(s, &arena, "env", "%s", h->ambient.present ? "ok" : "absent");
        }
        if (cfg->serial.enabled)
        {
            add_kv(s, &arena, "serial_drops", "%u",
                   (unsigned)(h->serial.overflow_drops + h->serial.ring_drops +
                              h->serial.dropped_overlong));
        }
    }

    m.header = header(stamp);
    m.status.data = d.st;
    m.status.n_elements = d.n;
    m.status.n_deserialized = 0;
    return finish(&w, ps_ser_ros_DiagnosticArray(&w, &m));
}
