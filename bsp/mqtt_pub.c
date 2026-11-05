/* MQTT telemetry publisher: one JSON object per channel, rates from configuration, leak state on
 * change (retained) plus a bounded refresh, ambient at its rate. Publishes only while connected and
 * stops after the first failed call or 500 ms of work per tick. */
#include <stdio.h>
#include <string.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "bsp/bsp.h"
#include "hh/bender.h"
#include "hh/json.h"
#include "hh/leak.h"
#include "hh/led_json.h"
#include "hh/serial_framer.h"
#include "hh/rate.h"
#include "hh/telemetry_json.h"

static const char *TAG = "mqtt_pub";

#define TICK_MS   20
#define BUDGET_MS 500

static hh_snapshot_t s_snap;
static char s_payload[512];
static hh_rate_t s_port_rate[HH_NUM_PORTS];
static uint32_t s_port_gen[HH_NUM_PORTS];
static hh_rate_t s_leak_refresh;
static hh_leak_state_t s_leak_last[HH_NUM_LEAK_CH];
static bool s_leak_known[HH_NUM_LEAK_CH];
static hh_rate_t s_ambient_rate;
static uint32_t s_ambient_seq;
static bool s_was_connected;
static uint64_t s_budget_end;
static uint8_t s_frame[HH_SERIAL_FRAME_MAX];
static uint32_t s_led_change_seen = UINT32_MAX;
static hh_rate_t s_led_refresh;
static uint32_t s_led_seq;
static hh_bender_state_t s_bender;
static uint32_t s_bender_seq[HH_BENDER_CH];
static bool s_bender_valid[HH_BENDER_CH];

static bool pub(const char *topic, int n, int qos, bool retain)
{
    if (n <= 0 || bsp_time_ms() > s_budget_end)
    {
        return false;
    }
    return bsp_mqtt_publish(topic, s_payload, (size_t)n, qos, retain) == HH_OK;
}

static void publish_config_leak(const hh_config_t *cfg)
{
    hh_jw_t w;
    hh_jw_init(&w, s_payload, sizeof(s_payload));
    hh_jw_obj_begin(&w, NULL);
    hh_jw_f32(&w, "wet_below_v", cfg->leak.wet_below_v);
    hh_jw_f32(&w, "dry_above_v", cfg->leak.dry_above_v);
    hh_jw_u32(&w, "debounce_samples", cfg->leak.debounce_samples);
    hh_jw_obj_end(&w);
    (void)pub("config/leak", hh_jw_finish(&w), 1, true);
}

static void publish_ports(const hh_config_t *cfg, uint64_t now, uint32_t stale_ms)
{
    char topic[HH_TOPIC_MAX * 2 + 8];
    for (int p = 0; p < HH_NUM_PORTS; p++)
    {
        const hh_cfg_analog_port_t *pc = &cfg->port[p];
        if (!pc->enabled || !hh_rate_due(&s_port_rate[p], now) ||
            s_port_gen[p] == s_snap.generation)
        {
            continue;
        }
        s_port_gen[p] = s_snap.generation;
        for (int c = 0; c < hh_port_num_ch[p]; c++)
        {
            if (!pc->ch[c].enabled)
            {
                continue;
            }
            const hh_analog_sample_t *s = &s_snap.analog[p][c];
            hh_ch_status_t st = hh_sample_status(s, now, stale_ms);
            snprintf(topic, sizeof(topic), "%s/%s/state", pc->mqtt_topic, pc->ch[c].mqtt_name);
            if (!pub(topic,
                     hh_json_analog(s, st, (hh_port_t)p, pc->ch[c].channel_id, bsp_boot_id(),
                                    s_payload, sizeof(s_payload)),
                     0, false))
            {
                return;
            }
        }
    }
}

static void publish_leak(const hh_config_t *cfg, uint64_t now, uint32_t stale_ms)
{
    char topic[HH_TOPIC_MAX * 2 + 8];
    bool refresh = hh_rate_due(&s_leak_refresh, now);
    if (!cfg->leak.enabled)
    {
        return;
    }
    for (int c = 0; c < HH_NUM_LEAK_CH; c++)
    {
        const hh_leak_sample_t *l = &s_snap.leak[c];
        if (!cfg->leak.ch[c].enabled)
        {
            continue;
        }
        bool changed = !s_leak_known[c] || l->state != s_leak_last[c];
        if (!changed && !refresh)
        {
            continue;
        }
        const hh_analog_sample_t *src = &s_snap.analog[HH_PORT_J2][c];
        snprintf(topic, sizeof(topic), "%s/%s/state", cfg->leak.mqtt_topic,
                 cfg->leak.ch[c].mqtt_name);
        if (!pub(topic,
                 hh_json_leak(l, src, hh_sample_status(src, now, stale_ms),
                              cfg->leak.ch[c].channel_id, cfg->leak.wet_below_v,
                              cfg->leak.dry_above_v, bsp_boot_id(), s_payload, sizeof(s_payload)),
                 1, true))
        {
            return;
        }
        if (changed && s_leak_known[c])
        {
            (void)pub("event/leak",
                      hh_json_leak_event(l, cfg->leak.ch[c].channel_id, s_leak_last[c],
                                         bsp_boot_id(), s_payload, sizeof(s_payload)),
                      1, false);
        }
        s_leak_last[c] = l->state;
        s_leak_known[c] = true;
    }
}

static void publish_ambient(const hh_config_t *cfg, uint64_t now)
{
    char topic[HH_TOPIC_MAX + 8];
    if (!cfg->ambient.enabled || !hh_rate_due(&s_ambient_rate, now) ||
        s_snap.ambient.seq == s_ambient_seq)
    {
        return;
    }
    s_ambient_seq = s_snap.ambient.seq;
    snprintf(topic, sizeof(topic), "%s/state", cfg->ambient.mqtt_topic);
    (void)pub(topic, hh_json_ambient(&s_snap.ambient, bsp_boot_id(), s_payload, sizeof(s_payload)),
              0, false);
}

static void publish_serial(const hh_config_t *cfg)
{
    size_t len;
    uint64_t t_ms;
    if (!cfg->serial.enabled)
    {
        return;
    }
    while (serial_frame_pop(BSP_SERIAL_CONSUMER_MQTT, s_frame, sizeof(s_frame), &len, &t_ms))
    {
        if (bsp_time_ms() > s_budget_end ||
            bsp_mqtt_publish(cfg->serial.mqtt_topic, (const char *)s_frame, len, 0, false) != HH_OK)
        {
            return;
        }
    }
}

/* One JSON object per Bender channel on each accepted frame, plus one `valid:false` when a channel
 * goes stale. */
static void publish_bender(const hh_config_t *cfg, uint64_t now)
{
    char topic[HH_TOPIC_MAX + 16];
    if (!cfg->serial.enabled || cfg->serial.parser != HH_SERIAL_PARSER_BENDER)
    {
        return;
    }
    bsp_bender_read(&s_bender);
    for (int c = 0; c < HH_BENDER_CH; c++)
    {
        const hh_bender_ch_t *ch = &s_bender.ch[c];
        bool valid = hh_bender_ch_valid(ch, now);
        if (ch->seq == s_bender_seq[c] && valid == s_bender_valid[c])
        {
            continue;
        }
        snprintf(topic, sizeof(topic), "%s/ch%d/state", cfg->serial.bender_mqtt_topic, c);
        if (!pub(topic,
                 hh_json_bender(ch, (uint8_t)c, valid, bsp_boot_id(), s_payload, sizeof(s_payload)),
                 0, false))
        {
            return;
        }
        s_bender_seq[c] = ch->seq;
        s_bender_valid[c] = valid;
    }
}

static void publish_led_state(const hh_config_t *cfg, uint64_t now)
{
    bsp_led_state_t st;
    uint32_t change = led_ctrl_change_count();
    bool refresh = hh_rate_due(&s_led_refresh, now);
    if (change == s_led_change_seen && !refresh)
    {
        return;
    }
    s_led_change_seen = change;
    led_ctrl_state(&st);
    s_led_seq++;
    if (cfg->ring.enabled)
    {
        (void)pub(cfg->ring.state_topic,
                  hh_json_ring_state(&st.ring, st.source, st.expires_in_s, cfg->ring.count,
                                     bsp_boot_id(), s_led_seq, now, s_payload, sizeof(s_payload)),
                  1, true);
    }
    if (cfg->nav.enabled)
    {
        (void)pub(cfg->nav.state_topic,
                  hh_json_nav_state(st.nav_pattern, st.nav_period_ms, st.nav_port, st.nav_stbd,
                                    bsp_boot_id(), s_led_seq, now, s_payload, sizeof(s_payload)),
                  1, true);
    }
}

static void mqtt_pub_task(void *arg)
{
    (void)arg;
    const hh_config_t *cfg = &bsp_config()->cfg;
    uint64_t now = bsp_time_ms();
    uint32_t stale_ms = 3u * cfg->sampling.period_ms;

    for (int p = 0; p < HH_NUM_PORTS; p++)
    {
        hh_rate_init_hz(&s_port_rate[p], cfg->port[p].mqtt_rate_hz, now);
    }
    hh_rate_init(&s_leak_refresh, (uint32_t)cfg->leak.mqtt_refresh_s * 1000u, now);
    hh_rate_init_hz(&s_ambient_rate, cfg->ambient.mqtt_rate_hz, now);
    hh_rate_init(&s_led_refresh, (uint32_t)cfg->ring.state_refresh_s * 1000u, now);
    ESP_LOGI(TAG, "started");

    for (;;)
    {
        vTaskDelay(pdMS_TO_TICKS(TICK_MS));
        bool connected = bsp_mqtt_connected();
        if (!connected)
        {
            s_was_connected = false;
            continue;
        }
        now = bsp_time_ms();
        s_budget_end = now + BUDGET_MS;
        if (!s_was_connected)
        {
            s_was_connected = true;
            memset(s_leak_known, 0, sizeof(s_leak_known)); /* rebuild retained state */
            s_led_change_seen = UINT32_MAX;
            publish_config_leak(cfg);
        }
        publish_serial(cfg);
        publish_bender(cfg, now);
        publish_led_state(cfg, now);
        bsp_snapshot_read(&s_snap);
        if (s_snap.generation == 0)
        {
            continue;
        }
        publish_ports(cfg, now, stale_ms);
        publish_leak(cfg, now, stale_ms);
        publish_ambient(cfg, now);
    }
}

void mqtt_pub_start(void)
{
    if (bsp_config()->cfg.mqtt.enabled)
    {
        xTaskCreate(mqtt_pub_task, "mqtt_pub", 6144, NULL, 5, NULL);
    }
}
