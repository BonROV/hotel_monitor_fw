/* One httpd for the API, the dashboard and the camera. No authentication: trusted-network
 * assumption. POST bodies must carry Content-Type application/json so cross-origin forms cannot
 * trigger them without a CORS preflight. */
#include <stdio.h>
#include <string.h>

#include "cJSON.h"
#include "esp_http_server.h"
#include "esp_log.h"

#include "bsp/bsp.h"
#include "hh/json.h"
#include "hh/led_json.h"
#include "hh/telemetry_json.h"

static const char *TAG = "bsp_http";

static httpd_handle_t s_server;
static bool s_all_registered;

#define BODY_MAX 512

static esp_err_t send_json(httpd_req_t *req, const char *status, const char *json)
{
    httpd_resp_set_status(req, status);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t send_err(httpd_req_t *req, const char *status, const char *reason)
{
    char buf[96];
    snprintf(buf, sizeof(buf), "{\"accepted\":false,\"reason\":\"%s\"}", reason);
    return send_json(req, status, buf);
}

/* Read a body into buf after checking its Content-Type (CSRF guard: forms cannot send these).
 * Returns -1 after an error response has been sent. */
static int read_json_body(httpd_req_t *req, char *buf, size_t cap)
{
    char ctype[48] = "";
    (void)httpd_req_get_hdr_value_str(req, "Content-Type", ctype, sizeof(ctype));
    if (strncmp(ctype, "application/json", 16) != 0)
    {
        send_err(req, "415 Unsupported Media Type", "content_type");
        return -1;
    }
    if (req->content_len >= cap)
    {
        send_err(req, "413 Payload Too Large", "oversize");
        return -1;
    }
    size_t got = 0;
    while (got < req->content_len)
    {
        int r = httpd_req_recv(req, buf + got, req->content_len - got);
        if (r <= 0)
        {
            send_err(req, "400 Bad Request", "body");
            return -1;
        }
        got += (size_t)r;
    }
    buf[got] = '\0';
    return (int)got;
}

static esp_err_t submit_cmd(httpd_req_t *req, const char *leaf, const char *body, size_t len)
{
    hh_cmd_t cmd;
    char reason[HH_CMD_REASON_MAX];
    if (!hh_cmd_parse(leaf, body, len, HH_CMD_SRC_HTTP, &cmd, reason))
    {
        return send_err(req, "400 Bad Request", reason);
    }
    if (!bsp_cmd_submit(&cmd))
    {
        return cmd.type == HH_CMD_RING ? send_err(req, "409 Conflict", "disabled")
                                       : send_err(req, "503 Service Unavailable", "queue_full");
    }
    return send_json(req, "202 Accepted", "{\"accepted\":true}");
}

static esp_err_t h_status(httpd_req_t *req)
{
    static char buf[3584];
    int n = supervisor_status_json(buf, sizeof(buf));
    if (n < 0)
    {
        return send_err(req, "500 Internal Server Error", "overflow");
    }
    return send_json(req, "200 OK", buf);
}

static esp_err_t h_ota_get(httpd_req_t *req)
{
    char buf[1024];
    if (bsp_ota_status_json(buf, sizeof(buf)) < 0)
    {
        return send_err(req, "500 Internal Server Error", "overflow");
    }
    return send_json(req, "200 OK", buf);
}

/* ---- live values ---- */

static char s_snap_json[8192];

static esp_err_t h_snapshot(httpd_req_t *req)
{
    static hh_snapshot_t snap;
    const hh_config_t *cfg = &bsp_config()->cfg;
    char item[512];
    hh_jw_t w;
    uint64_t now = bsp_time_ms();
    uint32_t stale_ms = 3u * cfg->sampling.period_ms;

    bsp_snapshot_read(&snap);
    hh_jw_init(&w, s_snap_json, sizeof(s_snap_json));
    hh_jw_obj_begin(&w, NULL);
    hh_jw_u32(&w, "generation", snap.generation);
    hh_jw_u64(&w, "t_ms", snap.t_ms);
    hh_jw_u64(&w, "now_ms", now);
    hh_jw_obj_begin(&w, "analog");
    for (int p = 0; p < HH_NUM_PORTS; p++)
    {
        hh_jw_obj_begin(&w, cfg->port[p].mqtt_topic);
        for (int c = 0; c < hh_port_num_ch[p]; c++)
        {
            const hh_analog_sample_t *s = &snap.analog[p][c];
            if (hh_json_analog(s, hh_sample_status(s, now, stale_ms), (hh_port_t)p,
                               cfg->port[p].ch[c].channel_id, bsp_boot_id(), item,
                               sizeof(item)) > 0)
            {
                hh_jw_raw(&w, cfg->port[p].ch[c].mqtt_name, item);
            }
        }
        hh_jw_obj_end(&w);
    }
    hh_jw_obj_end(&w);
    hh_jw_obj_begin(&w, "leak");
    for (int c = 0; c < HH_NUM_LEAK_CH; c++)
    {
        const hh_analog_sample_t *src = &snap.analog[HH_PORT_J2][c];
        if (hh_json_leak(&snap.leak[c], src, hh_sample_status(src, now, stale_ms),
                         cfg->leak.ch[c].channel_id, cfg->leak.wet_below_v, cfg->leak.dry_above_v,
                         bsp_boot_id(), item, sizeof(item)) > 0)
        {
            hh_jw_raw(&w, cfg->leak.ch[c].mqtt_name, item);
        }
    }
    hh_jw_obj_end(&w);
    if (hh_json_ambient(&snap.ambient, bsp_boot_id(), item, sizeof(item)) > 0)
    {
        hh_jw_raw(&w, "env", item);
    }
    if (cfg->serial.enabled && cfg->serial.parser == HH_SERIAL_PARSER_BENDER)
    {
        static hh_bender_state_t bender;
        bsp_bender_read(&bender);
        hh_jw_obj_begin(&w, "bender");
        for (int c = 0; c < HH_BENDER_CH; c++)
        {
            char key[8];
            snprintf(key, sizeof(key), "ch%d", c);
            if (hh_json_bender(&bender.ch[c], (uint8_t)c, hh_bender_ch_valid(&bender.ch[c], now),
                               bsp_boot_id(), item, sizeof(item)) > 0)
            {
                hh_jw_raw(&w, key, item);
            }
        }
        hh_jw_obj_end(&w);
    }
    else
    {
        hh_jw_null(&w, "bender");
    }
    {
        bsp_led_state_t led;
        uint32_t led_seq = led_ctrl_change_count();
        led_ctrl_state(&led);
        if (cfg->ring.enabled &&
            hh_json_ring_state(&led.ring, led.source, led.expires_in_s, cfg->ring.count,
                               bsp_boot_id(), led_seq, now, item, sizeof(item)) > 0)
        {
            hh_jw_raw(&w, "ring", item);
        }
        else
        {
            hh_jw_null(&w, "ring");
        }
        hh_jw_u32(&w, "ring_default_brightness", led.def_brightness);
        if (cfg->nav.enabled &&
            hh_json_nav_state(led.nav_pattern, led.nav_period_ms, led.nav_port, led.nav_stbd,
                              bsp_boot_id(), led_seq, now, item, sizeof(item)) > 0)
        {
            hh_jw_raw(&w, "nav_leds", item);
        }
        else
        {
            hh_jw_null(&w, "nav_leds");
        }
    }
    hh_jw_obj_end(&w);
    if (hh_jw_finish(&w) < 0)
    {
        return send_err(req, "500 Internal Server Error", "overflow");
    }
    return send_json(req, "200 OK", s_snap_json);
}

static esp_err_t h_ota_post(httpd_req_t *req)
{
    char body[BODY_MAX];
    int n = read_json_body(req, body, sizeof(body));
    return n < 0 ? ESP_OK : submit_cmd(req, "ota", body, (size_t)n);
}

static esp_err_t h_boot_previous(httpd_req_t *req)
{
    static const char body[] = "{\"action\":\"boot_previous\"}";
    char tmp[64]; /* body ignored; read for the Content-Type guard */
    if (read_json_body(req, tmp, sizeof(tmp)) < 0)
    {
        return ESP_OK;
    }
    return submit_cmd(req, "ota", body, sizeof(body) - 1);
}

static esp_err_t h_reboot(httpd_req_t *req)
{
    char body[BODY_MAX];
    int n = read_json_body(req, body, sizeof(body));
    return n < 0 ? ESP_OK : submit_cmd(req, "reboot", body, (size_t)n);
}

static char s_labels_json[1024];

static esp_err_t h_labels_get(httpd_req_t *req)
{
    if (bsp_labels_json(s_labels_json, sizeof(s_labels_json)) < 0)
    {
        return send_err(req, "500 Internal Server Error", "overflow");
    }
    return send_json(req, "200 OK", s_labels_json);
}

static esp_err_t h_labels_post(httpd_req_t *req)
{
    char body[BODY_MAX];
    char reason[32];
    int n = read_json_body(req, body, sizeof(body));
    if (n < 0)
    {
        return ESP_OK;
    }
    if (!bsp_labels_apply_json(body, (size_t)n, reason, sizeof(reason)))
    {
        return send_err(
            req, strcmp(reason, "nvs") == 0 ? "500 Internal Server Error" : "400 Bad Request",
            reason);
    }
    return h_labels_get(req);
}

static esp_err_t h_ring(httpd_req_t *req)
{
    char body[BODY_MAX];
    int n = read_json_body(req, body, sizeof(body));
    return n < 0 ? ESP_OK : submit_cmd(req, "ring", body, (size_t)n);
}

/* Body: {"brightness":0..255}. Stored on the board; survives restarts and updates. */
static esp_err_t h_ring_default(httpd_req_t *req)
{
    char body[BODY_MAX];
    int n = read_json_body(req, body, sizeof(body));
    if (n < 0)
    {
        return ESP_OK;
    }
    cJSON *root =
        hh_json_depth_ok(body, (size_t)n, 1) ? cJSON_ParseWithLength(body, (size_t)n) : NULL;
    const cJSON *b = cJSON_IsObject(root) ? root->child : NULL;
    int v = -1;
    if (b != NULL && b->next == NULL && strcmp(b->string, "brightness") == 0 && cJSON_IsNumber(b) &&
        b->valuedouble >= 0 && b->valuedouble <= 255 && b->valuedouble == (double)b->valueint)
    {
        v = b->valueint;
    }
    cJSON_Delete(root);
    if (v < 0)
    {
        return send_err(req, "400 Bad Request", "range");
    }
    if (!bsp_config()->cfg.ring.enabled || !bsp_config()->cfg.ring.commands_enabled)
    {
        return send_err(req, "409 Conflict", "disabled");
    }
    if (!led_ctrl_set_default_brightness((uint8_t)v))
    {
        return send_err(req, "500 Internal Server Error", "nvs");
    }
    snprintf(body, sizeof(body), "{\"brightness\":%d}", v);
    return send_json(req, "200 OK", body);
}

static const char *s_index;
static size_t s_index_len;

void bsp_http_set_index(const char *html, size_t len)
{
    s_index = html;
    s_index_len = len;
}

static esp_err_t h_index(httpd_req_t *req)
{
    if (s_index == NULL)
    {
        return send_err(req, "404 Not Found", "no_ui");
    }
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache");
    return httpd_resp_send(req, s_index, (ssize_t)s_index_len);
}

static const httpd_uri_t s_uris[] = {
    {.uri = "/", .method = HTTP_GET, .handler = h_index},
    {.uri = "/api/status", .method = HTTP_GET, .handler = h_status},
    {.uri = "/api/ota", .method = HTTP_GET, .handler = h_ota_get},
    {.uri = "/api/ota", .method = HTTP_POST, .handler = h_ota_post},
    {.uri = "/api/ota/boot_previous", .method = HTTP_POST, .handler = h_boot_previous},
    {.uri = "/api/reboot", .method = HTTP_POST, .handler = h_reboot},
    {.uri = "/api/ring", .method = HTTP_POST, .handler = h_ring},
    {.uri = "/api/ring/default", .method = HTTP_POST, .handler = h_ring_default},
    {.uri = "/api/labels", .method = HTTP_GET, .handler = h_labels_get},
    {.uri = "/api/labels", .method = HTTP_POST, .handler = h_labels_post},
    {.uri = "/api/snapshot", .method = HTTP_GET, .handler = h_snapshot},
};

hh_err_t bsp_http_start(uint16_t port)
{
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.server_port = port;
    cfg.max_uri_handlers = 24;
    cfg.lru_purge_enable = true;
    cfg.stack_size = 10240;

    if (httpd_start(&s_server, &cfg) != ESP_OK)
    {
        ESP_LOGE(TAG, "httpd start failed");
        return HH_ERR_BUS;
    }
    s_all_registered = true;
    for (size_t i = 0; i < sizeof(s_uris) / sizeof(s_uris[0]); i++)
    {
        if (httpd_register_uri_handler(s_server, &s_uris[i]) != ESP_OK)
        {
            ESP_LOGE(TAG, "register %s failed", s_uris[i].uri);
            s_all_registered = false;
        }
    }
    ESP_LOGI(TAG, "listening on %u", (unsigned)port);
    return s_all_registered ? HH_OK : HH_ERR_BOUNDS;
}

hh_err_t bsp_http_register_uri(const struct httpd_uri *uri)
{
    if (s_server == NULL)
    {
        return HH_ERR_STATE;
    }
    if (httpd_register_uri_handler(s_server, uri) != ESP_OK)
    {
        ESP_LOGE(TAG, "register %s failed", uri->uri);
        s_all_registered = false;
        return HH_ERR_BOUNDS;
    }
    return HH_OK;
}

bool bsp_http_running(void)
{
    return s_server != NULL && s_all_registered;
}
