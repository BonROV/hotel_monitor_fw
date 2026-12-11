/* User-written analog channel labels: display annotations for the web page only. They live in
 * their own NVS namespace, are never read by sampling, publishing, leak logic or the transports,
 * and never appear in MQTT or ROS payloads. The firmware behaves identically with them erased. */
#include <ctype.h>
#include <stdio.h>
#include <string.h>

#include "cJSON.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "bsp/bsp.h"
#include "hh/json.h"

#define NS "labels"

static char s_label[HH_NUM_PORTS][HH_MAX_CH_PER_PORT][BSP_LABEL_MAX + 1];
static SemaphoreHandle_t s_lock;

static void nvs_key(int p, int c, char *out, size_t cap)
{
    snprintf(out, cap, "a%dc%d", p, c);
}

void bsp_labels_start(void)
{
    s_lock = xSemaphoreCreateMutex();
    for (int p = 0; p < HH_NUM_PORTS; p++)
    {
        for (int c = 0; c < hh_port_num_ch[p]; c++)
        {
            char key[8];
            size_t len = 0;
            nvs_key(p, c, key, sizeof(key));
            if (bsp_nvs_get_blob(NS, key, s_label[p][c], BSP_LABEL_MAX, &len) == HH_OK)
            {
                s_label[p][c][len] = '\0';
            }
            else
            {
                s_label[p][c][0] = '\0';
            }
        }
    }
}

int bsp_labels_json(char *out, size_t cap)
{
    const hh_config_t *cfg = &bsp_config()->cfg;
    hh_jw_t w;
    hh_jw_init(&w, out, cap);
    hh_jw_obj_begin(&w, NULL);
    hh_jw_obj_begin(&w, "analog");
    xSemaphoreTake(s_lock, portMAX_DELAY);
    for (int p = 0; p < HH_NUM_PORTS; p++)
    {
        hh_jw_obj_begin(&w, cfg->port[p].mqtt_topic);
        for (int c = 0; c < hh_port_num_ch[p]; c++)
        {
            hh_jw_str(&w, cfg->port[p].ch[c].mqtt_name, s_label[p][c]);
        }
        hh_jw_obj_end(&w);
    }
    xSemaphoreGive(s_lock);
    hh_jw_obj_end(&w);
    hh_jw_obj_end(&w);
    return hh_jw_finish(&w);
}

static bool label_ok(const char *s)
{
    size_t n = strlen(s);
    if (n > BSP_LABEL_MAX)
    {
        return false;
    }
    for (size_t i = 0; i < n; i++)
    {
        if (s[i] < 0x20 || s[i] > 0x7e)
        {
            return false;
        }
    }
    return true;
}

static int find_port(const hh_config_t *cfg, const char *name)
{
    for (int p = 0; p < HH_NUM_PORTS; p++)
    {
        if (strcmp(cfg->port[p].mqtt_topic, name) == 0)
        {
            return p;
        }
    }
    return -1;
}

static int find_ch(const hh_config_t *cfg, int p, const char *name)
{
    for (int c = 0; c < hh_port_num_ch[p]; c++)
    {
        if (strcmp(cfg->port[p].ch[c].mqtt_name, name) == 0)
        {
            return c;
        }
    }
    return -1;
}

/* Body: {"analog":{"<port>":{"<ch>":"label", ...}, ...}}; omitted channels are unchanged, an empty
 * string clears one. Validated completely before anything is written. */
bool bsp_labels_apply_json(const char *body, size_t len, char *reason, size_t reason_cap)
{
    const hh_config_t *cfg = &bsp_config()->cfg;
    cJSON *root = hh_json_depth_ok(body, len, 3) ? cJSON_ParseWithLength(body, len) : NULL;
    const char *why = NULL;
    bool ok = false;

    if (root == NULL || !cJSON_IsObject(root))
    {
        why = "json";
        goto out;
    }
    const cJSON *analog = cJSON_GetObjectItemCaseSensitive(root, "analog");
    if (root->child == NULL || root->child->next != NULL || analog == NULL ||
        !cJSON_IsObject(analog))
    {
        why = "unknown_key";
        goto out;
    }
    for (const cJSON *port = analog->child; port != NULL; port = port->next)
    {
        int p = port->string ? find_port(cfg, port->string) : -1;
        if (p < 0 || !cJSON_IsObject(port))
        {
            why = "unknown_key";
            goto out;
        }
        for (const cJSON *ch = port->child; ch != NULL; ch = ch->next)
        {
            if (ch->string == NULL || find_ch(cfg, p, ch->string) < 0)
            {
                why = "unknown_key";
                goto out;
            }
            if (!cJSON_IsString(ch) || !label_ok(ch->valuestring))
            {
                why = "range";
                goto out;
            }
        }
    }
    ok = true;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    for (const cJSON *port = analog->child; port != NULL; port = port->next)
    {
        int p = find_port(cfg, port->string);
        for (const cJSON *ch = port->child; ch != NULL; ch = ch->next)
        {
            int c = find_ch(cfg, p, ch->string);
            const char *v = ch->valuestring;
            char key[8];
            nvs_key(p, c, key, sizeof(key));
            hh_err_t rc =
                v[0] == '\0' ? bsp_nvs_erase_key(NS, key) : bsp_nvs_set_blob(NS, key, v, strlen(v));
            if (rc != HH_OK)
            {
                ok = false;
                why = "nvs";
                continue;
            }
            snprintf(s_label[p][c], sizeof(s_label[p][c]), "%s", v);
        }
    }
    xSemaphoreGive(s_lock);
out:
    cJSON_Delete(root);
    if (!ok && reason != NULL)
    {
        snprintf(reason, reason_cap, "%s", why ? why : "error");
    }
    return ok;
}
