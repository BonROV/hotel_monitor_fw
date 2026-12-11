/* Supervisor task: starts transports once there is an IP, consumes commands, runs the boot
 * self-test that gates OTA rollback, and publishes health. */
#include <stdio.h>
#include <string.h>

#include "esp_log.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "bsp/bsp.h"
#include "hh/json.h"
#include "hh/selftest.h"

static const char *TAG = "supervisor";

#define PERIOD_MS         1000
#define MIN_INTERNAL_FREE 32768
#define DEDUPE_WINDOW     4

static char s_site[16];
static char s_self_test[48] = "pending";
static bool s_decided;
static bool s_passed;
static uint32_t s_stable_ms;
static uint32_t s_health_seq;
static uint32_t s_result_seq;
static char s_seen_ids[DEDUPE_WINDOW][HH_CMD_ID_MAX];
static uint8_t s_seen_next;
static volatile bool s_rebooting;

static void fill_boot(hh_boot_info_t *b)
{
    const bsp_config_t *bc = bsp_config();
    memset(b, 0, sizeof(*b));
    bsp_sysinfo_fill_boot(b);
    snprintf(b->site, sizeof(b->site), "%s", s_site);
    snprintf(b->self_test, sizeof(b->self_test), "%s", s_self_test);
    snprintf(b->ns, sizeof(b->ns), "%s", bc->names.ns);
    snprintf(b->mqtt_root, sizeof(b->mqtt_root), "%s", bc->names.mqtt_root);
    b->config_schema = bc->cfg.schema_version;
}

int supervisor_boot_json(char *out, size_t cap)
{
    hh_boot_info_t b;
    fill_boot(&b);
    return hh_json_boot(&b, out, cap);
}

static hh_snapshot_t s_snap;

void supervisor_fill_health(hh_health_t *h)
{
    memset(h, 0, sizeof(*h));
    bsp_snapshot_read(&s_snap);
    h->sampler.sweeps = s_snap.stats.sweeps;
    h->sampler.overruns = s_snap.stats.overruns;
    h->sampler.bus_errors = s_snap.stats.bus_errors;
    h->sampler.bus_resets = s_snap.stats.bus_resets;
    h->sampler.sweep_ms_avg_x10 = s_snap.stats.sweep_ms_avg_x10;
    h->sampler.sweep_ms_max = s_snap.stats.sweep_ms_max;
    for (int p = 0; p < HH_NUM_PORTS; p++)
    {
        h->adc[p].present = s_snap.stats.adc_present[p];
        h->adc[p].errors = s_snap.stats.adc_errors[p];
    }
    h->ambient.present = s_snap.stats.ambient_present;
    h->ambient.errors = s_snap.stats.ambient_errors;
    serial_fill_health(h);
    bsp_camera_fill_health(h);
    bsp_zenoh_fill_health(h);
    bsp_time_fill_health(h);
    if (s_snap.scan_t_ms != 0)
    {
        size_t n = 0;
        h->i2c.scan_valid = true;
        h->i2c.scan_age_s = (uint32_t)((bsp_time_ms() - s_snap.scan_t_ms) / 1000ULL);
        for (uint8_t i = 0; i < s_snap.scan_n_found && n + 6 < sizeof(h->i2c.found); i++)
        {
            n += (size_t)snprintf(h->i2c.found + n, sizeof(h->i2c.found) - n, "%s0x%02x",
                                  i ? " " : "", s_snap.scan_found[i]);
        }
    }
    snprintf(h->boot_id, sizeof(h->boot_id), "%s", bsp_boot_id());
    h->seq = ++s_health_seq;
    h->t_ms = bsp_time_ms();
    h->uptime_s = (uint32_t)(h->t_ms / 1000ULL);
    bsp_sysinfo_fill_heap(h);
    bsp_tasks_fill(h);
    bsp_mqtt_fill_health(h);
    bsp_ota_fill_health(h);
    h->self_test_passed = s_passed;
}

int supervisor_status_json(char *out, size_t cap)
{
    static char boot[1024];
    static char health[1536];
    hh_health_t h;
    hh_jw_t w;

    if (supervisor_boot_json(boot, sizeof(boot)) < 0)
    {
        return -1;
    }
    supervisor_fill_health(&h);
    s_health_seq--; /* status reads do not consume health sequence numbers */
    if (hh_json_health(&h, health, sizeof(health)) < 0)
    {
        return -1;
    }
    hh_jw_init(&w, out, cap);
    hh_jw_obj_begin(&w, NULL);
    hh_jw_raw(&w, "boot", boot);
    hh_jw_raw(&w, "health", health);
    /* Build-time endpoints, for the dashboard's connectivity card (no secrets). */
    const bsp_config_t *bc = bsp_config();
    const hh_config_t *cfg = &bc->cfg;
    hh_jw_obj_begin(&w, "links");
    hh_jw_obj_begin(&w, "network");
    hh_jw_str(&w, "mode", cfg->network.mode == HH_NET_STATIC ? "static" : "dhcp");
    hh_jw_str(&w, "hostname", bc->names.hostname);
    hh_jw_str(&w, "device_name", bc->names.device_name);
    hh_jw_obj_end(&w);
    hh_jw_obj_begin(&w, "mqtt");
    hh_jw_bool(&w, "enabled", cfg->mqtt.enabled);
    hh_jw_str(&w, "uri", cfg->mqtt.uri);
    hh_jw_str(&w, "client_id", bc->names.client_id);
    hh_jw_u32(&w, "keepalive_s", cfg->mqtt.keepalive_s);
    hh_jw_obj_end(&w);
    hh_jw_obj_begin(&w, "zenoh");
    hh_jw_bool(&w, "enabled", cfg->zenoh.enabled);
    hh_jw_str(&w, "locator", cfg->zenoh.locator);
    hh_jw_u32(&w, "domain_id", cfg->zenoh.domain_id);
    hh_jw_str(&w, "node_name", bc->names.node_name);
    hh_jw_obj_end(&w);
    hh_jw_obj_begin(&w, "sntp");
    hh_jw_bool(&w, "enabled", cfg->time.sntp_enabled);
    hh_jw_str(&w, "server", cfg->time.sntp_server);
    hh_jw_obj_end(&w);
    hh_jw_obj_end(&w);
    hh_jw_obj_end(&w);
    return hh_jw_finish(&w);
}

static void publish_boot(void)
{
    static char buf[1024];
    int n = supervisor_boot_json(buf, sizeof(buf));
    if (n > 0)
    {
        (void)bsp_mqtt_publish("status/boot", buf, (size_t)n, 1, true);
    }
}

static void publish_health(void)
{
    static char buf[1536];
    hh_health_t h;
    supervisor_fill_health(&h);
    int n = hh_json_health(&h, buf, sizeof(buf));
    if (n > 0)
    {
        (void)bsp_mqtt_publish(bsp_config()->cfg.status.mqtt_health_topic, buf, (size_t)n, 0,
                               false);
    }
}

static void publish_result(const hh_cmd_t *cmd, bool accepted, const char *reason)
{
    char buf[320];
    hh_cmd_result_t r = {
        .seq = ++s_result_seq,
        .t_ms = bsp_time_ms(),
        .cmd = hh_cmd_type_name(cmd->type),
        .id = cmd->id,
        .source = hh_cmd_source_name(cmd->source),
        .accepted = accepted,
        .reason = reason,
    };
    snprintf(r.boot_id, sizeof(r.boot_id), "%s", bsp_boot_id());
    int n = hh_json_cmd_result(&r, buf, sizeof(buf));
    if (n > 0)
    {
        (void)bsp_mqtt_publish("event/cmd_result", buf, (size_t)n, 1, false);
    }
    ESP_LOGI(TAG, "cmd %s from %s: %s%s%s", r.cmd, r.source, accepted ? "accepted" : "rejected",
             reason != NULL ? " " : "", reason != NULL ? reason : "");
}

/* Also kept for GET /api/ota; duplicates do not come through here. */
static void ota_url_result(const hh_cmd_t *cmd, bool accepted, const char *reason)
{
    bsp_ota_note_cmd(cmd->id, accepted, reason);
    publish_result(cmd, accepted, reason);
}

/* Side-effecting commands with an id are executed once per id within a small window. */
static bool duplicate_id(const hh_cmd_t *cmd)
{
    if (cmd->id[0] == '\0')
    {
        return false;
    }
    for (int i = 0; i < DEDUPE_WINDOW; i++)
    {
        if (strcmp(s_seen_ids[i], cmd->id) == 0)
        {
            return true;
        }
    }
    snprintf(s_seen_ids[s_seen_next], HH_CMD_ID_MAX, "%s", cmd->id);
    s_seen_next = (uint8_t)((s_seen_next + 1) % DEDUPE_WINDOW);
    return false;
}

void bsp_request_reboot(const char *why)
{
    ESP_LOGW(TAG, "planned reboot: %s", why);
    s_rebooting = true;
    led_ctrl_off_now();
    bsp_mqtt_publish_offline_and_wait(1000);
    esp_restart();
}

static void handle_cmd(const hh_cmd_t *cmd)
{
    bool unverified = !bsp_ota_image_verified();
    hh_err_t rc;

    if (duplicate_id(cmd))
    {
        publish_result(cmd, false, "duplicate");
        return;
    }
    switch (cmd->type)
    {
        case HH_CMD_REBOOT:
            if (unverified)
            {
                publish_result(cmd, false, "unverified");
                return;
            }
            publish_result(cmd, true, NULL);
            vTaskDelay(pdMS_TO_TICKS(200));
            bsp_request_reboot("command");
            break;

        case HH_CMD_OTA_URL:
            if (unverified)
            {
                ota_url_result(cmd, false, "unverified");
                return;
            }
            rc = bsp_ota_start(cmd->url, cmd->sha256);
            ota_url_result(cmd, rc == HH_OK,
                           rc == HH_ERR_STATE     ? "busy"
                           : rc == HH_ERR_INVALID ? "url_not_allowed"
                           : rc != HH_OK          ? "task_create"
                                                  : NULL);
            break;

        case HH_CMD_OTA_BOOT_PREVIOUS:
            rc = bsp_ota_boot_previous();
            if (rc != HH_OK)
            {
                publish_result(cmd, false,
                               rc == HH_ERR_STATE ? "other_slot_invalid" : "no_other_image");
            }
            break;

        default:
            publish_result(cmd, false, "disabled");
            break;
    }
}

static void run_selftest(uint32_t uptime_ms)
{
    const bsp_config_t *bc = bsp_config();
    hh_selftest_inputs_t in = {
        .config_loaded = bc->loaded,
        .link_up = bsp_eth_link_up(),
        .ip_ok = bsp_eth_ip_ok(),
        .httpd_ok = bsp_http_running(),
        .sampler_present = false, /* Phase 3 */
        .sweeps = 0,
        .stable_ms = s_stable_ms,
        .internal_free = 0,
#if CONFIG_HH_TEST_FORCE_SELFTEST_FAIL
        .force_fail = true,
#endif
    };
    hh_health_t h;
    bsp_sysinfo_fill_heap(&h);
    in.internal_free = h.internal_free;
    in.sweeps = bsp_snapshot_generation();

    char reason[32];
    hh_selftest_result_t r = hh_selftest_eval(
        &in, uptime_ms, (uint32_t)bc->cfg.ota.self_test_timeout_s * 1000u,
        (uint32_t)bc->cfg.ota.stable_window_s * 1000u, MIN_INTERNAL_FREE, reason, sizeof(reason));

    if (r == HH_SELFTEST_PENDING)
    {
        return;
    }
    s_decided = true;
    if (r == HH_SELFTEST_PASS)
    {
        s_passed = true;
        snprintf(s_self_test, sizeof(s_self_test), "pass");
        if (bc->cfg.mqtt.enabled && !bsp_mqtt_boot_acked())
        {
            ESP_LOGW(TAG, "self-test passed without the MQTT broker");
        }
        if (bc->cfg.zenoh.enabled && !bsp_zenoh_up())
        {
            ESP_LOGW(TAG, "self-test passed without a zenoh session");
        }
        bsp_boot_guard_clear();
        if (!bsp_ota_image_verified())
        {
            ESP_LOGI(TAG, "self-test passed: marking image valid");
            (void)bsp_ota_mark_valid();
        }
        publish_boot();
        return;
    }

    snprintf(s_self_test, sizeof(s_self_test), "fail:%s", reason);
    ESP_LOGE(TAG, "self-test failed: %s", reason);
    publish_boot();
    vTaskDelay(pdMS_TO_TICKS(500));
    if (!bsp_ota_image_verified())
    {
        bsp_ota_boot_other_and_reboot(reason);
    }
    /* otherwise: keep running, degraded; visible in boot and health */
}

static void supervisor_task(void *arg)
{
    (void)arg;
    uint64_t next_health = 0;
    bsp_wdt_subscribe("supervisor");

    for (;;)
    {
        uint64_t now = bsp_time_ms();
        hh_cmd_t cmd;

        if (bsp_eth_ip_ok() && !bsp_mqtt_started())
        {
            bsp_mqtt_start();
        }
        if (bsp_eth_ip_ok())
        {
            bsp_time_sntp_start();
        }
        while (bsp_cmd_receive(&cmd, 0))
        {
            handle_cmd(&cmd);
        }
        if (bsp_tasks_max_progress_age_ms() > 2000)
        {
            s_stable_ms = 0;
        }
        else
        {
            s_stable_ms += PERIOD_MS;
        }
        if (!s_decided)
        {
            run_selftest((uint32_t)now);
        }
        if (now >= next_health && bsp_mqtt_connected())
        {
            publish_health();
            next_health = now + (uint64_t)bsp_config()->cfg.status.health_period_s * 1000ULL;
        }
        bsp_wdt_feed();
        vTaskDelay(pdMS_TO_TICKS(PERIOD_MS));
    }
}

void supervisor_start(const char *site_name)
{
    snprintf(s_site, sizeof(s_site), "%s", site_name);
    xTaskCreate(supervisor_task, "supervisor", 5120, NULL, 6, NULL);
}
