/* ROS 2 over zenoh (Pico-ROS client to rmw_zenohd). One task owns the session: open with bounded
 * timeouts, declare node/publishers/subscriber, publish from the snapshot at configured rates
 * within a work budget, reconnect with backoff. A ColorRGBA subscriber turns ring commands into
 * queue entries. */
#include <stdatomic.h>
#include <stdio.h>
#include <string.h>

#include "esp_app_desc.h"
#include "esp_log.h"
#include "esp_random.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "picoros.h"
#include "picoserdes.h"

#include "bsp/bsp.h"
#include "hh/cdr_cmd.h"
#include "hh/rate.h"
#include "hh/ros_encode.h"
#include "hh/serial_framer.h"

static const char *TAG = "bsp_zenoh";

/* zenoh-pico is configured in the top-level CMakeLists.txt (PICOROS_ZENOH_CMAKE_ARGS). rmw_zenohd
 * expects a 60 s lease with a keep-alive every 30 s; anything else gets the session expired by the
 * router. */
_Static_assert(Z_FEATURE_MULTI_THREAD == 1, "zenoh-pico must run its executor task");
_Static_assert(Z_TRANSPORT_LEASE == 60000,
               "Z_TRANSPORT_LEASE must be 60000 ms to match rmw_zenohd");
_Static_assert(Z_TRANSPORT_LEASE_EXPIRE_FACTOR == 2,
               "Z_TRANSPORT_LEASE_EXPIRE_FACTOR must be 2 (keep-alive every 30 s)");

#define TICK_MS        20
#define BUDGET_MS      500
#define PUB_FAIL_LIMIT 10
#define TOPIC_CAP      (HH_NS_MAX + HH_TOPIC_MAX + 2)

typedef enum
{
    ZS_DISABLED,
    ZS_DOWN,
    ZS_UP
} zstate_t;

static atomic_int s_state = ZS_DISABLED;
static atomic_uint s_reconnects, s_pub_fail, s_rx_count, s_rx_drops;

static picoros_interface_t s_ifx;
static picoros_node_t s_node;
static picoros_publisher_t s_pub_port[HH_NUM_PORTS];
static picoros_publisher_t s_pub_leak, s_pub_temp, s_pub_hum, s_pub_press, s_pub_serial, s_pub_ring,
    s_pub_nav, s_pub_diag, s_pub_bender, s_pub_bender_fault;
static picoros_subscriber_t s_sub_ring;
/* The zenoh executor task: name, priority and stack (bytes), see docs/DESIGN.md task table. */
static z_task_attr_t s_exec_attr = {.name = "zenoh_exec", .priority = 6, .stack_depth = 6144};

static char s_locator[HH_FRAME_MAX];
static char s_mode[8] = "client";
static char s_topic_port[HH_NUM_PORTS][TOPIC_CAP];
static char s_topic_leak[TOPIC_CAP], s_topic_temp[TOPIC_CAP], s_topic_hum[TOPIC_CAP],
    s_topic_press[TOPIC_CAP], s_topic_serial[TOPIC_CAP], s_topic_ring_state[TOPIC_CAP],
    s_topic_ring_cmd[TOPIC_CAP], s_topic_nav[TOPIC_CAP], s_topic_diag[TOPIC_CAP],
    s_topic_bender[TOPIC_CAP], s_topic_bender_fault[TOPIC_CAP];

static hh_snapshot_t s_snap;
static hh_health_t s_health;
static hh_bender_state_t s_bender;
static uint8_t s_payload[2048]; /* diagnostics with 11 statuses is the largest message */
static uint8_t s_serial_frame[HH_SERIAL_FRAME_MAX];
static hh_rate_t s_port_rate[HH_NUM_PORTS], s_leak_rate, s_ambient_rate, s_diag_rate, s_led_refresh,
    s_bender_rate;
static uint32_t s_port_gen[HH_NUM_PORTS], s_leak_gen, s_ambient_seq, s_led_change_seen = UINT32_MAX;
static uint32_t s_bender_seq;
static uint8_t s_bender_valid_mask;
static bool s_bender_on;
static hh_leak_state_t s_leak_last[HH_NUM_LEAK_CH];
static uint64_t s_budget_end;
static uint8_t s_fail_streak;
static bool s_opened; /* picoros_interface_is_up() dereferences NULL before the first z_open */

/* ---- helpers ---- */

/* Pico-ROS expects the fully-qualified name without the leading '/'. */
static void topic(char *out, const char *rel)
{
    char full[TOPIC_CAP];
    if (hh_names_ros_topic(&bsp_config()->names, rel, full, sizeof(full)) < 0)
    {
        out[0] = '\0';
        return;
    }
    snprintf(out, TOPIC_CAP, "%s", full[0] == '/' ? full + 1 : full);
}

static hh_ros_stamp_t stamp_now(void)
{
    hh_ros_stamp_t s;
    (void)bsp_time_utc(&s.sec, &s.nanosec); /* 0/0 while not synchronised */
    return s;
}

static bool pub(picoros_publisher_t *p, int len)
{
    if (len <= 0)
    {
        return true; /* nothing to send is not a transport failure */
    }
    if (bsp_time_ms() > s_budget_end)
    {
        return false;
    }
    if (picoros_publish(p, s_payload, (size_t)len) != PICOROS_OK)
    {
        atomic_fetch_add(&s_pub_fail, 1);
        if (++s_fail_streak >= PUB_FAIL_LIMIT)
        {
            atomic_store(&s_state, ZS_DOWN);
        }
        return false;
    }
    s_fail_streak = 0;
    return true;
}

/* ---- subscriber (runs on the zenoh executor task; Pico-ROS hands over a z_malloc'd copy of the
 * sample, freed when we return, so this must stay short and must not block) ---- */

static void on_ring_cmd(uint8_t *data, size_t len)
{
    hh_color_rgba_t c;
    hh_cmd_t cmd;
    atomic_fetch_add(&s_rx_count, 1);
    if (hh_cdr_decode_color_rgba(data, len, &c) != HH_CDR_OK)
    {
        atomic_fetch_add(&s_rx_drops, 1);
        return;
    }
    memset(&cmd, 0, sizeof(cmd));
    cmd.type = HH_CMD_RING;
    cmd.source = HH_CMD_SRC_ROS;
    cmd.ring.r = (uint8_t)(c.r * 255.0f + 0.5f);
    cmd.ring.g = (uint8_t)(c.g * 255.0f + 0.5f);
    cmd.ring.b = (uint8_t)(c.b * 255.0f + 0.5f);
    cmd.ring.w = (uint8_t)(c.a * 255.0f + 0.5f);
    cmd.ring.brightness = 255;
    cmd.ring.pattern =
        (cmd.ring.r | cmd.ring.g | cmd.ring.b | cmd.ring.w) ? HH_LED_SOLID : HH_LED_OFF;
    cmd.ring.period_ms = 500;
    cmd.ring.timeout_s = 0; /* configured default */
    if (!bsp_cmd_submit(&cmd))
    {
        atomic_fetch_add(&s_rx_drops, 1);
    }
}

/* ---- session ---- */

static bool declare_pub(picoros_publisher_t *p, const char *name, const char *type,
                        const char *hash)
{
    memset(p, 0, sizeof(*p));
    /* Pico-ROS passes opts straight to z_declare_publisher(); zeroed opts would mean priority 0,
     * zenoh's control priority, instead of Z_PRIORITY_DEFAULT. */
    z_publisher_options_default(&p->opts);
    p->topic.name = name;
    p->topic.type = type;
    p->topic.rihs_hash = hash;
    return picoros_publisher_declare(&s_node, p) == PICOROS_OK;
}

static bool session_open(void)
{
    const bsp_config_t *bc = bsp_config();
    const hh_config_t *cfg = &bc->cfg;

    memset(&s_ifx, 0, sizeof(s_ifx));
    snprintf(s_locator, sizeof(s_locator), "%s", cfg->zenoh.locator);
    s_ifx.mode = s_mode;
    s_ifx.locator = s_locator;
    s_ifx.executor_task_attributes = &s_exec_attr;
    if (picoros_interface_init(&s_ifx) != PICOROS_OK)
    {
        return false;
    }

    memset(&s_node, 0, sizeof(s_node));
    s_node.name = bc->names.node_name;
    s_node.domain_id = cfg->zenoh.domain_id;
    uint8_t mac[6];
    bsp_eth_mac(mac);
    memcpy(s_node.guid, mac, 6);
    for (int i = 6; i < RMW_GID_SIZE; i++)
    {
        s_node.guid[i] = (uint8_t)esp_random();
    }
    if (picoros_node_init(&s_node) != PICOROS_OK)
    {
        picoros_interface_close();
        return false;
    }

    bool ok = true;
    for (int p = 0; p < HH_NUM_PORTS; p++)
    {
        if (cfg->port[p].enabled && cfg->port[p].ros_rate_hz > 0)
        {
            ok =
                ok && declare_pub(&s_pub_port[p], s_topic_port[p], ROSTYPE_NAME(ros_RawAnalogArray),
                                  ROSTYPE_HASH(ros_RawAnalogArray));
        }
    }
    if (cfg->leak.enabled && cfg->leak.ros_rate_hz > 0)
    {
        ok = ok && declare_pub(&s_pub_leak, s_topic_leak, ROSTYPE_NAME(ros_RawDigitalArray),
                               ROSTYPE_HASH(ros_RawDigitalArray));
    }
    if (cfg->ambient.enabled && cfg->ambient.ros_rate_hz > 0)
    {
        ok = ok && declare_pub(&s_pub_temp, s_topic_temp, ROSTYPE_NAME(ros_Temperature),
                               ROSTYPE_HASH(ros_Temperature));
        ok = ok && declare_pub(&s_pub_hum, s_topic_hum, ROSTYPE_NAME(ros_RelativeHumidity),
                               ROSTYPE_HASH(ros_RelativeHumidity));
        ok = ok && declare_pub(&s_pub_press, s_topic_press, ROSTYPE_NAME(ros_FluidPressure),
                               ROSTYPE_HASH(ros_FluidPressure));
    }
    if (cfg->serial.enabled)
    {
        ok = ok && declare_pub(&s_pub_serial, s_topic_serial, ROSTYPE_NAME(ros_RawPacket),
                               ROSTYPE_HASH(ros_RawPacket));
    }
    if (s_bender_on)
    {
        ok = ok && declare_pub(&s_pub_bender, s_topic_bender, ROSTYPE_NAME(ros_RawAnalogArray),
                               ROSTYPE_HASH(ros_RawAnalogArray));
        ok =
            ok && declare_pub(&s_pub_bender_fault, s_topic_bender_fault,
                              ROSTYPE_NAME(ros_RawDigitalArray), ROSTYPE_HASH(ros_RawDigitalArray));
    }
    if (cfg->ring.enabled)
    {
        ok = ok && declare_pub(&s_pub_ring, s_topic_ring_state, ROSTYPE_NAME(ros_ColorRGBA),
                               ROSTYPE_HASH(ros_ColorRGBA));
    }
    if (cfg->nav.enabled)
    {
        ok = ok && declare_pub(&s_pub_nav, s_topic_nav, ROSTYPE_NAME(ros_RawDigitalArray),
                               ROSTYPE_HASH(ros_RawDigitalArray));
    }
    if (cfg->status.diagnostics_rate_hz > 0)
    {
        ok = ok && declare_pub(&s_pub_diag, s_topic_diag, ROSTYPE_NAME(ros_DiagnosticArray),
                               ROSTYPE_HASH(ros_DiagnosticArray));
    }
    if (ok && cfg->ring.enabled && cfg->ring.commands_enabled)
    {
        memset(&s_sub_ring, 0, sizeof(s_sub_ring));
        s_sub_ring.topic.name = s_topic_ring_cmd;
        s_sub_ring.topic.type = ROSTYPE_NAME(ros_ColorRGBA);
        s_sub_ring.topic.rihs_hash = ROSTYPE_HASH(ros_ColorRGBA);
        s_sub_ring.user_callback = on_ring_cmd;
        ok = picoros_subscriber_declare(&s_node, &s_sub_ring) == PICOROS_OK;
    }
    if (!ok)
    {
        ESP_LOGW(TAG, "declare failed; closing session");
        picoros_interface_close();
        return false;
    }
    s_opened = true;
    return true;
}

static void session_close(void)
{
    if (!s_opened)
    {
        return;
    }
    s_opened = false;
    picoros_interface_close();
    atomic_fetch_add(&s_reconnects, 1);
}

/* ---- publishing ---- */

static void publish_all(const hh_config_t *cfg, uint64_t now)
{
    hh_ros_stamp_t st = stamp_now();

    bsp_snapshot_read(&s_snap);
    if (s_snap.generation == 0)
    {
        return;
    }
    for (int p = 0; p < HH_NUM_PORTS; p++)
    {
        if (!cfg->port[p].enabled || !hh_rate_due(&s_port_rate[p], now) ||
            s_port_gen[p] == s_snap.generation)
        {
            continue;
        }
        s_port_gen[p] = s_snap.generation;
        memset(s_payload, 0, 256);
        if (!pub(&s_pub_port[p], hh_ros_encode_analog_array(&s_snap, (hh_port_t)p, cfg, now, st,
                                                            s_payload, sizeof(s_payload))))
        {
            return;
        }
    }
    if (cfg->leak.enabled)
    {
        bool changed = false;
        for (int c = 0; c < HH_NUM_LEAK_CH; c++)
        {
            changed = changed || s_snap.leak[c].state != s_leak_last[c];
        }
        if ((hh_rate_due(&s_leak_rate, now) && s_leak_gen != s_snap.generation) || changed)
        {
            s_leak_gen = s_snap.generation;
            for (int c = 0; c < HH_NUM_LEAK_CH; c++)
            {
                s_leak_last[c] = s_snap.leak[c].state;
            }
            memset(s_payload, 0, 128);
            if (!pub(&s_pub_leak,
                     hh_ros_encode_digital_array(&s_snap, cfg, st, s_payload, sizeof(s_payload))))
            {
                return;
            }
        }
    }
    if (cfg->ambient.enabled && hh_rate_due(&s_ambient_rate, now) && s_snap.ambient.valid &&
        s_snap.ambient.seq != s_ambient_seq)
    {
        s_ambient_seq = s_snap.ambient.seq;
        memset(s_payload, 0, 128);
        if (!pub(&s_pub_temp, hh_ros_encode_temperature(s_snap.ambient.temperature_c, st, s_payload,
                                                        sizeof(s_payload))))
        {
            return;
        }
        memset(s_payload, 0, 128);
        if (!pub(&s_pub_hum, hh_ros_encode_relative_humidity(s_snap.ambient.humidity_pct / 100.0f,
                                                             st, s_payload, sizeof(s_payload))))
        {
            return;
        }
        memset(s_payload, 0, 128);
        if (!pub(&s_pub_press, hh_ros_encode_fluid_pressure(s_snap.ambient.pressure_pa, st,
                                                            s_payload, sizeof(s_payload))))
        {
            return;
        }
    }
    if (cfg->serial.enabled)
    {
        size_t len;
        uint64_t t_ms;
        while (serial_frame_pop(BSP_SERIAL_CONSUMER_ROS, s_serial_frame, sizeof(s_serial_frame),
                                &len, &t_ms))
        {
            memset(s_payload, 0, 64);
            if (!pub(&s_pub_serial, hh_ros_encode_raw_packet(s_serial_frame, len, st, s_payload,
                                                             sizeof(s_payload))))
            {
                return;
            }
        }
    }
    if (s_bender_on)
    {
        /* on new frames (rate-limited) and whenever a channel goes stale, so an omitted channel is
         * visible without waiting for the next frame */
        uint8_t mask = 0;
        bsp_bender_read(&s_bender);
        for (int c = 0; c < HH_BENDER_CH; c++)
        {
            mask |= (uint8_t)(hh_bender_ch_valid(&s_bender.ch[c], now) << c);
        }
        bool fresh = s_bender.seq != s_bender_seq && hh_rate_due(&s_bender_rate, now);
        if (fresh || mask != s_bender_valid_mask)
        {
            s_bender_seq = s_bender.seq;
            s_bender_valid_mask = mask;
            memset(s_payload, 0, 128);
            if (!pub(&s_pub_bender,
                     hh_ros_encode_bender_array(&s_bender, now, st, s_payload, sizeof(s_payload))))
            {
                return;
            }
            memset(s_payload, 0, 96);
            if (!pub(&s_pub_bender_fault,
                     hh_ros_encode_bender_fault(&s_bender, now, st, s_payload, sizeof(s_payload))))
            {
                return;
            }
        }
    }
    {
        uint32_t change = led_ctrl_change_count();
        bool refresh = hh_rate_due(&s_led_refresh, now);
        if (change != s_led_change_seen || refresh)
        {
            bsp_led_state_t led;
            s_led_change_seen = change;
            led_ctrl_state(&led);
            if (cfg->ring.enabled)
            {
                hh_ring_frame_t fr = {0};
                /* effective colour at full brightness scaling, not the blink phase */
                fr.r = (uint8_t)(((uint32_t)led.ring.r * led.ring.brightness + 127u) / 255u);
                fr.g = (uint8_t)(((uint32_t)led.ring.g * led.ring.brightness + 127u) / 255u);
                fr.b = (uint8_t)(((uint32_t)led.ring.b * led.ring.brightness + 127u) / 255u);
                fr.w = (uint8_t)(((uint32_t)led.ring.w * led.ring.brightness + 127u) / 255u);
                if (led.ring.pattern == HH_LED_OFF)
                {
                    fr.r = fr.g = fr.b = fr.w = 0;
                }
                if (!pub(&s_pub_ring, hh_ros_encode_color_rgba(fr.r, fr.g, fr.b, fr.w, s_payload,
                                                               sizeof(s_payload))))
                {
                    return;
                }
            }
            if (cfg->nav.enabled)
            {
                memset(s_payload, 0, 96);
                if (!pub(&s_pub_nav, hh_ros_encode_nav_digital(led.nav_port, led.nav_stbd, st,
                                                               s_payload, sizeof(s_payload))))
                {
                    return;
                }
            }
        }
    }
    if (cfg->status.diagnostics_rate_hz > 0 && hh_rate_due(&s_diag_rate, now))
    {
        supervisor_fill_health(&s_health);
        if (s_bender_on)
        {
            bsp_bender_read(&s_bender);
        }
        hh_diag_ident_t ident = {.prefix = bsp_config()->names.mqtt_root,
                                 .device = bsp_config()->names.device_name,
                                 .fw = esp_app_get_description()->version};
        memset(s_payload, 0, sizeof(s_payload));
        (void)pub(&s_pub_diag,
                  hh_ros_encode_diagnostics(&s_health, &s_snap, s_bender_on ? &s_bender : NULL, cfg,
                                            now, &ident, st, s_payload, sizeof(s_payload)));
    }
}

static void zenoh_task(void *arg)
{
    (void)arg;
    const bsp_config_t *bc = bsp_config();
    const hh_config_t *cfg = &bc->cfg;
    uint64_t now = bsp_time_ms();
    uint64_t next_attempt = 0;

    for (int p = 0; p < HH_NUM_PORTS; p++)
    {
        topic(s_topic_port[p], cfg->port[p].ros_topic);
        hh_rate_init_hz(&s_port_rate[p], cfg->port[p].ros_rate_hz, now);
    }
    topic(s_topic_leak, cfg->leak.ros_topic);
    topic(s_topic_temp, cfg->ambient.ros_topic_temperature);
    topic(s_topic_hum, cfg->ambient.ros_topic_humidity);
    topic(s_topic_press, cfg->ambient.ros_topic_pressure);
    topic(s_topic_serial, cfg->serial.ros_topic);
    topic(s_topic_bender, cfg->serial.bender_ros_topic);
    topic(s_topic_bender_fault, cfg->serial.bender_fault_ros_topic);
    s_bender_on = cfg->serial.enabled && cfg->serial.parser == HH_SERIAL_PARSER_BENDER;
    hh_rate_init_hz(&s_bender_rate, cfg->serial.bender_ros_rate_hz, now);
    topic(s_topic_ring_state, cfg->ring.state_topic);
    topic(s_topic_ring_cmd, cfg->ring.cmd_topic);
    topic(s_topic_nav, cfg->nav.state_topic);
    topic(s_topic_diag, cfg->status.diagnostics_ros_topic);
    hh_rate_init_hz(&s_leak_rate, cfg->leak.ros_rate_hz, now);
    hh_rate_init_hz(&s_ambient_rate, cfg->ambient.ros_rate_hz, now);
    hh_rate_init_hz(&s_diag_rate, cfg->status.diagnostics_rate_hz, now);
    hh_rate_init(&s_led_refresh, (uint32_t)cfg->ring.state_refresh_s * 1000u, now);
    atomic_store(&s_state, ZS_DOWN);

    for (;;)
    {
        vTaskDelay(pdMS_TO_TICKS(TICK_MS));
        now = bsp_time_ms();
        if (atomic_load(&s_state) == ZS_DOWN)
        {
            if (!bsp_eth_ip_ok() || now < next_attempt)
            {
                continue;
            }
            session_close(); /* no-op unless a previous session is still open */
            if (session_open())
            {
                ESP_LOGI(TAG, "session up: %s domain %u node %s", cfg->zenoh.locator,
                         (unsigned)cfg->zenoh.domain_id, bc->names.node_name);
                s_fail_streak = 0;
                s_led_change_seen = UINT32_MAX;
                atomic_store(&s_state, ZS_UP);
            }
            else
            {
                next_attempt = now + cfg->zenoh.reconnect_ms;
            }
            continue;
        }
        s_budget_end = now + BUDGET_MS;
        publish_all(cfg, now);
        if (atomic_load(&s_state) == ZS_DOWN)
        {
            ESP_LOGW(TAG, "publish failures: reconnecting");
            session_close();
            next_attempt = now + cfg->zenoh.reconnect_ms;
        }
    }
}

void zenoh_pub_start(void)
{
    if (!bsp_config()->cfg.zenoh.enabled)
    {
        atomic_store(&s_state, ZS_DISABLED);
        return;
    }
    xTaskCreate(zenoh_task, "zenoh_pub", 6144, NULL, 5, NULL);
}

bool bsp_zenoh_up(void)
{
    return atomic_load(&s_state) == ZS_UP;
}

void bsp_zenoh_fill_health(hh_health_t *h)
{
    int st = atomic_load(&s_state);
    snprintf(h->zenoh.state, sizeof(h->zenoh.state), "%s",
             st == ZS_UP     ? "up"
             : st == ZS_DOWN ? "down"
                             : "disabled");
    h->zenoh.reconnects = atomic_load(&s_reconnects);
    h->zenoh.pub_fail = atomic_load(&s_pub_fail);
    h->zenoh.rx_count = atomic_load(&s_rx_count);
    h->zenoh.rx_drops = atomic_load(&s_rx_drops);
}
