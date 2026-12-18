/* Schema table (the configurable keys), lookup, name rules, cross-field validation and fixed
 * values. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "config_schema.h"
#include "hh/names.h"

#define OFF(m) ((uint16_t)offsetof(hh_config_t, m))
#define SZ(m)  ((uint16_t)sizeof(((hh_config_t *)0)->m))

#define F_BOOL(p, m)                {p, HH_F_BOOL, OFF(m), 0, 0, 0, 0, 0, NULL}
#define F_U8(p, m, lo, hi)          {p, HH_F_U8, OFF(m), 0, 0, 0, lo, hi, NULL}
#define F_U16(p, m, lo, hi)         {p, HH_F_U16, OFF(m), 0, 0, 0, lo, hi, NULL}
#define F_U32(p, m, lo, hi)         {p, HH_F_U32, OFF(m), 0, 0, 0, lo, hi, NULL}
#define F_F32(p, m, lo, hi)         {p, HH_F_F32, OFF(m), 0, 0, 0, lo, hi, NULL}
#define F_STR(p, m)                 {p, HH_F_STR, OFF(m), SZ(m), 0, 0, 0, 0, NULL}
#define F_ENUM(p, m, names)         {p, HH_F_ENUM, OFF(m), SZ(m), 0, 0, 0, 0, names}
#define F_SEQU8(p, m, c, n, lo, hi) {p, HH_F_SEQ_U8, OFF(m), 0, OFF(c), n, lo, hi, NULL}

static const char *const net_modes[] = {"dhcp", "static", NULL};
static const char *const parities[] = {"none", "even", "odd", NULL};
static const char *const frame_modes[] = {"delimiter", "idle_gap", "fixed_length", NULL};
static const char *const serial_parsers[] = {"none", "bender", NULL};
static const char *const led_patterns[] = {"solid", "blink", "off", NULL}; /* hh_led_pattern_t */

/* The keys a site or vehicle may change. Everything else (topic names, rates, PGA ranges, timeouts,
 * nav-LED default, OTA policy) is fixed in hh_config_apply_fixed() below and documented in
 * docs/DESIGN.md §3. */
const hh_cfg_field_t hh_cfg_fields[] = {
    F_U8("schema_version", schema_version, HH_CFG_SCHEMA_VERSION, HH_CFG_SCHEMA_VERSION),

    F_STR("device.name", device.name),
    F_STR("device.namespace", device.namespace_),

    F_ENUM("network.mode", network.mode, net_modes),
    F_STR("network.hostname", network.hostname),
    F_STR("network.static.ip", network.ip),
    F_STR("network.static.netmask", network.netmask),
    F_STR("network.static.gateway", network.gateway),
    F_STR("network.static.dns", network.dns),

    F_BOOL("time.sntp.enabled", time.sntp_enabled),
    F_STR("time.sntp.server", time.sntp_server),

    F_BOOL("transports.mqtt.enabled", mqtt.enabled),
    F_STR("transports.mqtt.uri", mqtt.uri),
    F_STR("transports.mqtt.username", mqtt.username),
    F_STR("transports.mqtt.password", mqtt.password),

    F_BOOL("transports.zenoh.enabled", zenoh.enabled),
    F_STR("transports.zenoh.locator", zenoh.locator),
    F_U8("transports.zenoh.domain_id", zenoh.domain_id, 0, 232),

    F_BOOL("analog_ports.j1_analog.enabled", port[0].enabled),
    F_BOOL("analog_ports.j2_analog.enabled", port[1].enabled),
    F_BOOL("analog_ports.j3_analog.enabled", port[2].enabled),
    F_BOOL("analog_ports.j4_analog.enabled", port[3].enabled),

    F_BOOL("leak.enabled", leak.enabled),
    F_F32("leak.wet_below_v", leak.wet_below_v, 0.1, 5.5),
    F_F32("leak.dry_above_v", leak.dry_above_v, 0.1, 5.5),
    F_U8("leak.debounce_samples", leak.debounce_samples, 1, 50),

    F_BOOL("env.enabled", ambient.enabled),

    F_BOOL("serial_j5.enabled", serial.enabled),
    F_U32("serial_j5.baud", serial.baud, 1200, 921600),
    F_U8("serial_j5.data_bits", serial.data_bits, 5, 8),
    F_ENUM("serial_j5.parity", serial.parity, parities),
    F_U8("serial_j5.stop_bits", serial.stop_bits, 1, 2),
    F_ENUM("serial_j5.framing.mode", serial.frame_mode, frame_modes),
    F_SEQU8("serial_j5.framing.delimiters", serial.delimiters, serial.n_delimiters,
            HH_SERIAL_MAX_DELIM, 0, 255),
    F_U16("serial_j5.framing.idle_gap_ms", serial.idle_gap_ms, 1, 1000),
    F_U16("serial_j5.framing.fixed_length", serial.fixed_length, 1, 1024),
    F_ENUM("serial_j5.parser", serial.parser, serial_parsers),

    F_BOOL("ring_led.enabled", ring.enabled),
    F_U8("ring_led.count", ring.count, 1, 64),
    F_BOOL("ring_led.commands_enabled", ring.commands_enabled),
    F_U32("ring_led.command_timeout_s", ring.command_timeout_s, 1, 86400),
    F_ENUM("ring_led.default.pattern", ring.def_pattern, led_patterns),
    F_U8("ring_led.default.r", ring.def_r, 0, 255),
    F_U8("ring_led.default.g", ring.def_g, 0, 255),
    F_U8("ring_led.default.b", ring.def_b, 0, 255),
    F_U8("ring_led.default.w", ring.def_w, 0, 255),
    F_U8("ring_led.default.brightness", ring.def_brightness, 0, 255),

    F_BOOL("nav_leds.enabled", nav.enabled),
    F_BOOL("camera.enabled", camera.enabled),
    F_U8("camera.ae_target", camera.ae_target, 2, 235),
    F_BOOL("web.enabled", web.enabled),
};

const size_t hh_cfg_field_count = sizeof(hh_cfg_fields) / sizeof(hh_cfg_fields[0]);

const hh_cfg_field_t *hh_cfg_find_field(const char *path, size_t *index)
{
    for (size_t i = 0; i < hh_cfg_field_count; i++)
    {
        if (strcmp(hh_cfg_fields[i].path, path) == 0)
        {
            if (index != NULL)
            {
                *index = i;
            }
            return &hh_cfg_fields[i];
        }
    }
    return NULL;
}

bool hh_config_mask_complete(const uint8_t *set_mask, const char **first_missing)
{
    for (size_t i = 0; i < hh_cfg_field_count; i++)
    {
        if ((set_mask[i / 8] & (uint8_t)(1u << (i % 8))) == 0)
        {
            if (first_missing != NULL)
            {
                *first_missing = hh_cfg_fields[i].path;
            }
            return false;
        }
    }
    return true;
}

/* ---- name rules ---- */

bool hh_name_is_segment(const char *s)
{
    if (s == NULL || s[0] < 'a' || s[0] > 'z')
    {
        return false;
    }
    for (size_t i = 0; s[i] != '\0'; i++)
    {
        char c = s[i];
        bool ok = (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_';
        if (!ok || (c == '_' && s[i + 1] == '_'))
        {
            return false;
        }
    }
    return true;
}

bool hh_name_is_topic(const char *s, bool allow_absolute)
{
    char seg[HH_TOPIC_MAX];
    if (s == NULL || s[0] == '\0')
    {
        return false;
    }
    if (s[0] == '/')
    {
        if (!allow_absolute)
        {
            return false;
        }
        s++;
    }
    while (*s != '\0')
    {
        size_t n = 0;
        while (s[n] != '\0' && s[n] != '/')
        {
            n++;
        }
        if (n == 0 || n >= sizeof(seg))
        {
            return false;
        }
        memcpy(seg, s, n);
        seg[n] = '\0';
        if (!hh_name_is_segment(seg))
        {
            return false;
        }
        s += n;
        if (*s == '/')
        {
            s++;
            if (*s == '\0')
            {
                return false; /* trailing slash */
            }
        }
    }
    return true;
}

/* ---- validation ---- */

static hh_err_t fail(hh_cfg_error_t *err, const char *path, const char *msg)
{
    if (err != NULL)
    {
        err->line = 0;
        err->col = 0;
        snprintf(err->path, sizeof(err->path), "%s", path);
        snprintf(err->msg, sizeof(err->msg), "%s", msg);
    }
    return HH_ERR_INVALID;
}

static bool parse_ipv4(const char *s, uint32_t *out)
{
    uint32_t v = 0;
    for (int i = 0; i < 4; i++)
    {
        char *end = NULL;
        long part = strtol(s, &end, 10);
        if (end == s || part < 0 || part > 255 || (end - s) > 3)
        {
            return false;
        }
        v = (v << 8) | (uint32_t)part;
        s = end;
        if (i < 3)
        {
            if (*s != '.')
            {
                return false;
            }
            s++;
        }
    }
    if (*s != '\0')
    {
        return false;
    }
    if (out != NULL)
    {
        *out = v;
    }
    return true;
}

/* "<prefix><ipv4>:<port>" with port 1..65535 */
static bool parse_endpoint(const char *s, const char *prefix)
{
    char host[HH_IPV4_MAX];
    size_t plen = strlen(prefix);
    if (strncmp(s, prefix, plen) != 0)
    {
        return false;
    }
    s += plen;
    const char *colon = strchr(s, ':');
    if (colon == NULL || (size_t)(colon - s) >= sizeof(host))
    {
        return false;
    }
    memcpy(host, s, (size_t)(colon - s));
    host[colon - s] = '\0';
    if (!parse_ipv4(host, NULL))
    {
        return false;
    }
    char *end = NULL;
    long port = strtol(colon + 1, &end, 10);
    return end != colon + 1 && *end == '\0' && port >= 1 && port <= 65535;
}

static bool is_auto(const char *s)
{
    return strcmp(s, "auto") == 0;
}

hh_err_t hh_config_validate(const hh_config_t *cfg, hh_cfg_error_t *err)
{
    uint32_t tmp;

    if (cfg->schema_version != HH_CFG_SCHEMA_VERSION)
    {
        return fail(err, "schema_version", "unsupported schema version");
    }
    if (!is_auto(cfg->device.name) && !hh_name_is_segment(cfg->device.name))
    {
        return fail(err, "device.name", "must be 'auto' or [a-z][a-z0-9_]*");
    }
    if (!is_auto(cfg->device.namespace_) &&
        (cfg->device.namespace_[0] != '/' || !hh_name_is_topic(cfg->device.namespace_, true)))
    {
        return fail(err, "device.namespace",
                    "must be 'auto' or an absolute name like /herc/bottle");
    }
    if (!parse_ipv4(cfg->network.ip, NULL) || !parse_ipv4(cfg->network.netmask, NULL) ||
        !parse_ipv4(cfg->network.gateway, NULL) || !parse_ipv4(cfg->network.dns, NULL))
    {
        return fail(err, "network.static", "addresses must be dotted IPv4");
    }
    if (cfg->network.mode == HH_NET_STATIC)
    {
        if (parse_ipv4(cfg->network.ip, &tmp) && tmp == 0)
        {
            return fail(err, "network.static.ip", "required when mode is static");
        }
    }
    if (!is_auto(cfg->network.hostname))
    {
        size_t n = strlen(cfg->network.hostname);
        if (n == 0 || n > 32)
        {
            return fail(err, "network.hostname", "1..32 characters");
        }
    }
    if (cfg->time.sntp_enabled && cfg->time.sntp_server[0] == '\0')
    {
        return fail(err, "time.sntp.server", "required when SNTP is enabled");
    }
    if (!cfg->mqtt.enabled && !cfg->zenoh.enabled)
    {
        return fail(err, "transports", "at least one transport must be enabled");
    }
    if (cfg->mqtt.enabled && !parse_endpoint(cfg->mqtt.uri, "mqtt://"))
    {
        return fail(err, "transports.mqtt.uri", "must be mqtt://<ipv4>:<port>");
    }
    if (cfg->zenoh.enabled && !parse_endpoint(cfg->zenoh.locator, "tcp/"))
    {
        return fail(err, "transports.zenoh.locator", "must be tcp/<ipv4>:<port>");
    }
    if (cfg->leak.dry_above_v < cfg->leak.wet_below_v + 0.05f)
    {
        return fail(err, "leak.dry_above_v", "must exceed wet_below_v by at least 0.05 V");
    }
    if ((uint32_t)cfg->leak.debounce_samples * cfg->sampling.period_ms > 1000u)
    {
        return fail(err, "leak.debounce_samples", "debounce time must not exceed 1 s");
    }
    if (cfg->leak.enabled && !cfg->port[HH_PORT_J2].enabled)
    {
        return fail(err, "leak.enabled", "leak detection needs analog_ports.j2_analog enabled");
    }
    if (cfg->serial.frame_mode == HH_FRAME_DELIMITER && cfg->serial.n_delimiters == 0)
    {
        return fail(err, "serial_j5.framing.delimiters",
                    "at least one delimiter in delimiter mode");
    }
    if (cfg->serial.fixed_length > cfg->serial.max_frame_bytes)
    {
        return fail(err, "serial_j5.framing.fixed_length", "must not exceed max_frame_bytes");
    }
    /* Key-expression bound: resolve names with a placeholder MAC and check the longest topic. */
    {
        hh_names_t names;
        const uint8_t mac[6] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff};
        char full[HH_NS_MAX + HH_TOPIC_MAX + 2];
        const char *topics[] = {cfg->port[0].ros_topic,
                                cfg->port[1].ros_topic,
                                cfg->port[2].ros_topic,
                                cfg->port[3].ros_topic,
                                cfg->leak.ros_topic,
                                cfg->ambient.ros_topic_humidity,
                                cfg->serial.ros_topic,
                                cfg->serial.bender_ros_topic,
                                cfg->ring.cmd_topic,
                                cfg->nav.state_topic,
                                cfg->status.diagnostics_ros_topic};
        if (hh_names_resolve(cfg, mac, &names) != HH_OK)
        {
            return fail(err, "device", "resolved names overflow");
        }
        for (size_t i = 0; i < sizeof(topics) / sizeof(topics[0]); i++)
        {
            int n = hh_names_ros_topic(&names, topics[i], full, sizeof(full));
            if (n < 0 || n > HH_ROS_NAME_MAX)
            {
                return fail(err, "device.namespace",
                            "a full ROS topic name exceeds 120 characters");
            }
            /* io_interfaces::msg::dds_::RawAnalogArray_ is the longest type name in use (43). */
            if (hh_names_liveliness_len(&names, full, 43, cfg->zenoh.domain_id) > HH_KEYEXPR_MAX)
            {
                return fail(err, "device.namespace",
                            "a zenoh key expression exceeds 400 characters");
            }
        }
    }
    return HH_OK;
}

/* ---- fixed values ---- */

/* Values that never vary between sites or vehicles. They used to be YAML keys (149 in all, 3 of
 * which were ever overridden); keeping them here means a config file a person can read in a minute.
 * Change them here, rebuild, and record the change in docs/DESIGN.md §3. The hardware map (which
 * ADC and pin each channel is) lives in bsp/include/bsp/board_hotel_revc.h. */
static void set_str(char *dst, size_t cap, const char *s)
{
    snprintf(dst, cap, "%s", s);
}

void hh_config_apply_fixed(hh_config_t *cfg)
{
    static const char *const port_ros[HH_NUM_PORTS] = {"j1_analog", "j2_analog", "j3_analog",
                                                       "j4_analog"};
    static const char *const port_mqtt[HH_NUM_PORTS] = {"j1_analog", "j2_analog", "j3_analog",
                                                        "j4_analog"};
    static const char *const ch_names[HH_MAX_CH_PER_PORT] = {"ch0", "ch1", "ch2", "ch3"};

    cfg->time.sync_interval_s = 3600;
    cfg->time.max_age_s = 7200;

    set_str(cfg->mqtt.client_id, sizeof(cfg->mqtt.client_id), "auto"); /* <name>_<mac12> */
    cfg->mqtt.keepalive_s = 15;
    cfg->mqtt.network_timeout_ms = 2000;
    cfg->mqtt.reconnect_ms = 5000;

    set_str(cfg->zenoh.mode, sizeof(cfg->zenoh.mode), "client");
    set_str(cfg->zenoh.node_name, sizeof(cfg->zenoh.node_name), "auto"); /* = device.name */
    cfg->zenoh.reconnect_ms = 5000;

    cfg->i2c.speed_hz = 100000; /* 400 kHz unverified across the ISO1540 isolators */
    cfg->i2c.timeout_ms = 10;
    cfg->i2c.scan_period_s = 60;
    cfg->sampling.period_ms = 100; /* 10 Hz; measured sweep 42 ms avg / 80 ms max */

    for (int p = 0; p < HH_NUM_PORTS; p++)
    {
        hh_cfg_analog_port_t *port = &cfg->port[p];
        set_str(port->ros_topic, sizeof(port->ros_topic), port_ros[p]);
        port->ros_rate_hz = 10;
        set_str(port->mqtt_topic, sizeof(port->mqtt_topic), port_mqtt[p]);
        port->mqtt_rate_hz = 1;
        for (int c = 0; c < HH_MAX_CH_PER_PORT; c++)
        {
            hh_cfg_analog_ch_t *ch = &port->ch[c];
            ch->enabled = c < hh_port_num_ch[p];
            ch->channel_id = (uint8_t)c;
            ch->pga_fs_v = 6.144f; /* ADC-native scale published in RawAnalog.scale */
            ch->data_rate_sps = 128;
            set_str(ch->mqtt_name, sizeof(ch->mqtt_name), ch_names[c]);
        }
    }

    set_str(cfg->leak.ros_topic, sizeof(cfg->leak.ros_topic), "leak");
    cfg->leak.ros_rate_hz = 10;
    set_str(cfg->leak.mqtt_topic, sizeof(cfg->leak.mqtt_topic), "leak");
    cfg->leak.mqtt_refresh_s = 1;
    for (int c = 0; c < HH_NUM_LEAK_CH; c++)
    {
        cfg->leak.ch[c].enabled = true;
        cfg->leak.ch[c].channel_id = (uint8_t)c;
        set_str(cfg->leak.ch[c].mqtt_name, sizeof(cfg->leak.ch[c].mqtt_name), ch_names[c]);
    }

    cfg->ambient.period_ms = 1000;
    set_str(cfg->ambient.ros_topic_temperature, sizeof(cfg->ambient.ros_topic_temperature),
            "env/temperature");
    set_str(cfg->ambient.ros_topic_humidity, sizeof(cfg->ambient.ros_topic_humidity),
            "env/relative_humidity");
    set_str(cfg->ambient.ros_topic_pressure, sizeof(cfg->ambient.ros_topic_pressure),
            "env/pressure");
    cfg->ambient.ros_rate_hz = 1;
    set_str(cfg->ambient.mqtt_topic, sizeof(cfg->ambient.mqtt_topic), "env");
    cfg->ambient.mqtt_rate_hz = 1;
    cfg->ambient.heater_enabled = true; /* BME688 gas heater: 300 degC for 100 ms (Bosch default) */
    cfg->ambient.heater_temp_c = 300;
    cfg->ambient.heater_duration_ms = 100;

    cfg->serial.strip_delimiter = true;
    cfg->serial.drop_empty = true;
    cfg->serial.max_frame_bytes = 256; /* longer frames are dropped and counted */
    set_str(cfg->serial.ros_topic, sizeof(cfg->serial.ros_topic), "j5_serial");
    set_str(cfg->serial.mqtt_topic, sizeof(cfg->serial.mqtt_topic), "j5_serial");
    /* Bender readings mirror ixys_driver's GFD topics: RawAnalogArray with scale 1.0 and kOhm in
     * proportional_value, a RawDigitalArray for the fault flag, JSON per channel on MQTT. */
    set_str(cfg->serial.bender_ros_topic, sizeof(cfg->serial.bender_ros_topic),
            "bender/resistance");
    set_str(cfg->serial.bender_fault_ros_topic, sizeof(cfg->serial.bender_fault_ros_topic),
            "bender/fault");
    set_str(cfg->serial.bender_mqtt_topic, sizeof(cfg->serial.bender_mqtt_topic), "bender");
    cfg->serial.bender_ros_rate_hz = 10;

    cfg->ring.max_level = 255;
    cfg->ring.def_period_ms = 500; /* blink default: 2 Hz */
    set_str(cfg->ring.cmd_topic, sizeof(cfg->ring.cmd_topic), "cmd/ring");
    set_str(cfg->ring.state_topic, sizeof(cfg->ring.state_topic), "state/ring");
    cfg->ring.state_refresh_s = 10;

    cfg->nav.def_pattern = HH_LED_BLINK; /* 1 s on / 1 s off, both sides (legacy) */
    cfg->nav.def_period_ms = 2000;
    cfg->nav.def_port = true;
    cfg->nav.def_stbd = true;
    set_str(cfg->nav.state_topic, sizeof(cfg->nav.state_topic), "state/nav_leds");
    cfg->nav.state_refresh_s = 10;

    cfg->camera.jpeg_quality = 95;
    cfg->web.port = 80;

    cfg->ota.n_allowed_url_prefixes = 0; /* any http(s) URL: trusted network */
    cfg->ota.n_accept_project_names = 3;
    set_str(cfg->ota.accept_project_names[0], HH_NAME_MAX, "hotel_monitor_fw");
    set_str(cfg->ota.accept_project_names[1], HH_NAME_MAX,
            "herc_hotel_fw"); /* images built before the rename */
    set_str(cfg->ota.accept_project_names[2], HH_NAME_MAX, "herc_hotel_p4"); /* legacy back-out */
    cfg->ota.self_test_timeout_s = 120;
    cfg->ota.stable_window_s = 30;

    set_str(cfg->status.mqtt_health_topic, sizeof(cfg->status.mqtt_health_topic), "status/health");
    cfg->status.health_period_s = 10;
    set_str(cfg->status.diagnostics_ros_topic, sizeof(cfg->status.diagnostics_ros_topic),
            "/diagnostics"); /* absolute: not prefixed with the namespace */
    cfg->status.diagnostics_rate_hz = 1;
}
