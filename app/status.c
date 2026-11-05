#include <stdio.h>
#include <string.h>

#include "hh/json.h"
#include "hh/status.h"

int hh_json_boot(const hh_boot_info_t *b, char *out, size_t cap)
{
    hh_jw_t w;
    hh_jw_init(&w, out, cap);
    hh_jw_obj_begin(&w, NULL);
    hh_jw_str(&w, "boot_id", b->boot_id);
    hh_jw_str(&w, "fw_version", b->fw_version);
    hh_jw_str(&w, "project", b->project);
    hh_jw_str(&w, "idf", b->idf);
    hh_jw_str(&w, "build", b->build);
    hh_jw_str(&w, "site", b->site);
    hh_jw_str(&w, "partition", b->partition);
    hh_jw_str(&w, "ota_state", b->ota_state);
    hh_jw_str(&w, "self_test", b->self_test);
    hh_jw_str(&w, "reset_reason", b->reset_reason);
    hh_jw_str(&w, "mac", b->mac);
    hh_jw_str(&w, "ip", b->ip);
    hh_jw_str(&w, "namespace", b->ns);
    hh_jw_str(&w, "mqtt_root", b->mqtt_root);
    hh_jw_u32(&w, "config_schema", b->config_schema);
    hh_jw_obj_end(&w);
    return hh_jw_finish(&w);
}

int hh_json_health(const hh_health_t *h, char *out, size_t cap)
{
    hh_jw_t w;
    hh_jw_init(&w, out, cap);
    hh_jw_obj_begin(&w, NULL);
    hh_jw_str(&w, "boot_id", h->boot_id);
    hh_jw_u32(&w, "seq", h->seq);
    hh_jw_u64(&w, "t_ms", h->t_ms);
    hh_jw_u32(&w, "uptime_s", h->uptime_s);
    hh_jw_obj_begin(&w, "heap");
    hh_jw_u32(&w, "internal_free", h->internal_free);
    hh_jw_u32(&w, "internal_min", h->internal_min);
    hh_jw_u32(&w, "internal_largest", h->internal_largest);
    hh_jw_u32(&w, "psram_free", h->psram_free);
    hh_jw_obj_end(&w);
    hh_jw_obj_begin(&w, "tasks");
    for (uint8_t i = 0; i < h->n_tasks && i < HH_MAX_TASKS; i++)
    {
        hh_jw_obj_begin(&w, h->tasks[i].name);
        hh_jw_u32(&w, "stack_hwm", h->tasks[i].stack_hwm);
        hh_jw_u32(&w, "progress_age_ms", h->tasks[i].progress_age_ms);
        hh_jw_obj_end(&w);
    }
    hh_jw_obj_end(&w);
    hh_jw_obj_begin(&w, "mqtt");
    hh_jw_bool(&w, "connected", h->mqtt.connected);
    hh_jw_u32(&w, "reconnects", h->mqtt.reconnects);
    hh_jw_u32(&w, "pub_fail", h->mqtt.pub_fail);
    hh_jw_u32(&w, "cmd_rejects", h->mqtt.cmd_rejects);
    hh_jw_obj_end(&w);
    hh_jw_obj_begin(&w, "ota");
    hh_jw_str(&w, "state", h->ota.state);
    hh_jw_u32(&w, "progress_pct", h->ota.progress_pct);
    hh_jw_obj_end(&w);
    hh_jw_bool(&w, "self_test_passed", h->self_test_passed);
    hh_jw_obj_begin(&w, "sampler");
    hh_jw_u32(&w, "sweeps", h->sampler.sweeps);
    hh_jw_u32(&w, "overruns", h->sampler.overruns);
    hh_jw_u32(&w, "bus_errors", h->sampler.bus_errors);
    hh_jw_u32(&w, "bus_resets", h->sampler.bus_resets);
    hh_jw_u32(&w, "sweep_ms_avg_x10", h->sampler.sweep_ms_avg_x10);
    hh_jw_u32(&w, "sweep_ms_max", h->sampler.sweep_ms_max);
    hh_jw_obj_end(&w);
    hh_jw_obj_begin(&w, "adc");
    for (int p = 0; p < HH_NUM_PORTS; p++)
    {
        char key[8];
        snprintf(key, sizeof(key), "0x%02x", hh_port_i2c_addr[p]);
        hh_jw_obj_begin(&w, key);
        hh_jw_bool(&w, "present", h->adc[p].present);
        hh_jw_u32(&w, "errors", h->adc[p].errors);
        hh_jw_obj_end(&w);
    }
    hh_jw_obj_end(&w);
    hh_jw_obj_begin(&w, "i2c");
    hh_jw_str(&w, "found", h->i2c.scan_valid ? h->i2c.found : NULL);
    if (h->i2c.scan_valid)
    {
        hh_jw_u32(&w, "scan_age_s", h->i2c.scan_age_s);
    }
    else
    {
        hh_jw_null(&w, "scan_age_s");
    }
    hh_jw_obj_end(&w);
    hh_jw_obj_begin(&w, "env");
    hh_jw_bool(&w, "present", h->ambient.present);
    hh_jw_u32(&w, "errors", h->ambient.errors);
    hh_jw_obj_end(&w);
    hh_jw_obj_begin(&w, "serial");
    hh_jw_u32(&w, "frames", h->serial.frames);
    hh_jw_u32(&w, "overflow_drops", h->serial.overflow_drops);
    hh_jw_u32(&w, "ring_drops", h->serial.ring_drops);
    hh_jw_u32(&w, "dropped_overlong", h->serial.dropped_overlong);
    hh_jw_u32(&w, "dropped_empty", h->serial.dropped_empty);
    hh_jw_u32(&w, "bender_frames", h->serial.bender_frames);
    hh_jw_u32(&w, "bender_bad_checksum", h->serial.bender_bad_checksum);
    hh_jw_u32(&w, "bender_unparsed", h->serial.bender_unparsed);
    hh_jw_obj_end(&w);
    hh_jw_obj_begin(&w, "sntp");
    hh_jw_bool(&w, "enabled", h->sntp.enabled);
    hh_jw_bool(&w, "synced", h->sntp.synced);
    if (h->sntp.last_sync_age_s == UINT32_MAX)
    {
        hh_jw_null(&w, "last_sync_age_s");
    }
    else
    {
        hh_jw_u32(&w, "last_sync_age_s", h->sntp.last_sync_age_s);
    }
    if (h->sntp.synced)
    {
        hh_jw_u64(&w, "utc_ms", h->sntp.utc_ms);
    }
    else
    {
        hh_jw_null(&w, "utc_ms");
    }
    hh_jw_obj_end(&w);
    hh_jw_obj_begin(&w, "zenoh");
    hh_jw_str(&w, "state", h->zenoh.state);
    hh_jw_u32(&w, "reconnects", h->zenoh.reconnects);
    hh_jw_u32(&w, "pub_fail", h->zenoh.pub_fail);
    hh_jw_u32(&w, "rx_count", h->zenoh.rx_count);
    hh_jw_u32(&w, "rx_drops", h->zenoh.rx_drops);
    hh_jw_obj_end(&w);
    hh_jw_obj_begin(&w, "camera");
    hh_jw_bool(&w, "ready", h->camera.ready);
    hh_jw_u32(&w, "capture_ok", h->camera.capture_ok);
    hh_jw_u32(&w, "capture_errors", h->camera.capture_errors);
    hh_jw_obj_end(&w);
    hh_jw_obj_end(&w);
    return hh_jw_finish(&w);
}

int hh_json_cmd_result(const hh_cmd_result_t *r, char *out, size_t cap)
{
    hh_jw_t w;
    hh_jw_init(&w, out, cap);
    hh_jw_obj_begin(&w, NULL);
    hh_jw_str(&w, "boot_id", r->boot_id);
    hh_jw_u32(&w, "seq", r->seq);
    hh_jw_u64(&w, "t_ms", r->t_ms);
    hh_jw_str(&w, "cmd", r->cmd);
    hh_jw_str(&w, "id", (r->id != NULL && r->id[0] != '\0') ? r->id : NULL);
    hh_jw_str(&w, "source", r->source);
    hh_jw_str(&w, "result", r->accepted ? "accepted" : "rejected");
    hh_jw_str(&w, "reason", r->accepted ? NULL : r->reason);
    hh_jw_obj_end(&w);
    return hh_jw_finish(&w);
}

int hh_json_ota_status(const hh_ota_status_t *s, char *out, size_t cap)
{
    hh_jw_t w;
    hh_jw_init(&w, out, cap);
    hh_jw_obj_begin(&w, NULL);
    hh_jw_str(&w, "boot_id", s->boot_id);
    hh_jw_str(&w, "state", s->state);
    hh_jw_u32(&w, "progress_pct", s->progress_pct);
    hh_jw_str(&w, "url_host", s->url_host != NULL ? s->url_host : "");
    hh_jw_str(&w, "error", s->error);
    hh_jw_obj_end(&w);
    return hh_jw_finish(&w);
}
