/* cJSON-based command parser. Payloads are small (<= 384 B) and parsed in a transport task, so the
 * allocations cJSON makes are outside every critical path. */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "cJSON.h"

#include "hh/cmd.h"
#include "hh/json.h"

static void set_reason(char reason[HH_CMD_REASON_MAX], const char *r)
{
    snprintf(reason, HH_CMD_REASON_MAX, "%s", r);
}

const char *hh_cmd_type_name(hh_cmd_type_t t)
{
    switch (t)
    {
        case HH_CMD_REBOOT:
            return "reboot";
        case HH_CMD_OTA_URL:
            return "ota";
        case HH_CMD_OTA_BOOT_PREVIOUS:
            return "ota";
        case HH_CMD_RING:
            return "ring";
        default:
            return "none";
    }
}

const char *hh_cmd_source_name(hh_cmd_source_t s)
{
    switch (s)
    {
        case HH_CMD_SRC_MQTT:
            return "mqtt";
        case HH_CMD_SRC_ROS:
            return "ros";
        case HH_CMD_SRC_HTTP:
            return "http";
        default:
            return "unknown";
    }
}

/* Every key in `obj` must be in `allowed` (NULL-terminated). */
static bool only_known_keys(const cJSON *obj, const char *const *allowed)
{
    for (const cJSON *it = obj->child; it != NULL; it = it->next)
    {
        bool ok = false;
        for (int i = 0; allowed[i] != NULL; i++)
        {
            if (it->string != NULL && strcmp(it->string, allowed[i]) == 0)
            {
                ok = true;
                break;
            }
        }
        if (!ok)
        {
            return false;
        }
    }
    return true;
}

static bool copy_str(const cJSON *item, char *dst, size_t cap)
{
    if (item == NULL)
    {
        dst[0] = '\0';
        return true;
    }
    if (!cJSON_IsString(item) || item->valuestring == NULL || strlen(item->valuestring) >= cap)
    {
        return false;
    }
    memcpy(dst, item->valuestring, strlen(item->valuestring) + 1);
    return true;
}

/* Optional integer field with range; absent -> default. */
static bool get_uint(const cJSON *obj, const char *k, uint32_t lo, uint32_t hi, uint32_t def,
                     uint32_t *out, char reason[HH_CMD_REASON_MAX])
{
    const cJSON *it = cJSON_GetObjectItemCaseSensitive(obj, k);
    if (it == NULL)
    {
        *out = def;
        return true;
    }
    if (!cJSON_IsNumber(it) || !isfinite(it->valuedouble))
    {
        set_reason(reason, "nonfinite");
        return false;
    }
    double d = it->valuedouble;
    if (d != floor(d) || d < (double)lo || d > (double)hi)
    {
        set_reason(reason, "range");
        return false;
    }
    *out = (uint32_t)d;
    return true;
}

static bool url_ok(const char *url)
{
    size_t n = strlen(url);
    if (n < 10 || n >= HH_CMD_URL_MAX)
    {
        return false;
    }
    if (strncmp(url, "http://", 7) != 0 && strncmp(url, "https://", 8) != 0)
    {
        return false;
    }
    for (size_t i = 0; i < n; i++)
    {
        if ((unsigned char)url[i] <= 0x20 || (unsigned char)url[i] >= 0x7f)
        {
            return false;
        }
    }
    return true;
}

static bool sha_ok(const char *s)
{
    if (strlen(s) != 64)
    {
        return false;
    }
    for (int i = 0; i < 64; i++)
    {
        char c = s[i];
        if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f')))
        {
            return false;
        }
    }
    return true;
}

static bool parse_reboot(const cJSON *obj, hh_cmd_t *out, char reason[HH_CMD_REASON_MAX])
{
    static const char *const keys[] = {"reboot", "id", NULL};
    const cJSON *v = cJSON_GetObjectItemCaseSensitive(obj, "reboot");
    if (!only_known_keys(obj, keys))
    {
        set_reason(reason, "unknown_key");
        return false;
    }
    if (!cJSON_IsTrue(v))
    {
        set_reason(reason, "missing");
        return false;
    }
    out->type = HH_CMD_REBOOT;
    return true;
}

static bool parse_ota(const cJSON *obj, hh_cmd_t *out, char reason[HH_CMD_REASON_MAX])
{
    static const char *const keys[] = {"url", "sha256", "action", "id", NULL};
    const cJSON *url = cJSON_GetObjectItemCaseSensitive(obj, "url");
    const cJSON *action = cJSON_GetObjectItemCaseSensitive(obj, "action");
    if (!only_known_keys(obj, keys))
    {
        set_reason(reason, "unknown_key");
        return false;
    }
    if (action != NULL)
    {
        if (url != NULL || !cJSON_IsString(action) ||
            strcmp(action->valuestring, "boot_previous") != 0)
        {
            set_reason(reason, "range");
            return false;
        }
        out->type = HH_CMD_OTA_BOOT_PREVIOUS;
        return true;
    }
    if (!copy_str(url, out->url, sizeof(out->url)) || !url_ok(out->url))
    {
        set_reason(reason, url == NULL ? "missing" : "range");
        return false;
    }
    if (!copy_str(cJSON_GetObjectItemCaseSensitive(obj, "sha256"), out->sha256,
                  sizeof(out->sha256)) ||
        (out->sha256[0] != '\0' && !sha_ok(out->sha256)))
    {
        set_reason(reason, "range");
        return false;
    }
    out->type = HH_CMD_OTA_URL;
    return true;
}

static bool parse_ring(const cJSON *obj, hh_cmd_t *out, char reason[HH_CMD_REASON_MAX])
{
    static const char *const keys[] = {"pattern",    "r",         "g",         "b",  "w",
                                       "brightness", "period_ms", "timeout_s", "id", NULL};
    static const char *const patterns[] = {"solid", "blink", "off", "default"};
    const cJSON *p = cJSON_GetObjectItemCaseSensitive(obj, "pattern");
    uint32_t v;

    if (!only_known_keys(obj, keys))
    {
        set_reason(reason, "unknown_key");
        return false;
    }
    if (!cJSON_IsString(p))
    {
        set_reason(reason, "missing");
        return false;
    }
    int pi = -1;
    for (int i = 0; i < 4; i++)
    {
        if (strcmp(p->valuestring, patterns[i]) == 0)
        {
            pi = i;
        }
    }
    if (pi < 0)
    {
        set_reason(reason, "range");
        return false;
    }
    out->ring.pattern = (uint8_t)pi;
    if (!get_uint(obj, "r", 0, 255, 0, &v, reason))
        return false;
    out->ring.r = (uint8_t)v;
    if (!get_uint(obj, "g", 0, 255, 0, &v, reason))
        return false;
    out->ring.g = (uint8_t)v;
    if (!get_uint(obj, "b", 0, 255, 0, &v, reason))
        return false;
    out->ring.b = (uint8_t)v;
    if (!get_uint(obj, "w", 0, 255, 0, &v, reason))
        return false;
    out->ring.w = (uint8_t)v;
    if (!get_uint(obj, "brightness", 0, 255, 255, &v, reason))
        return false;
    out->ring.brightness = (uint8_t)v;
    if (!get_uint(obj, "period_ms", 100, 10000, 500, &v, reason))
        return false;
    out->ring.period_ms = (uint16_t)v;
    if (!get_uint(obj, "timeout_s", 1, 86400, 0, &v, reason))
        return false;
    out->ring.timeout_s = v;
    out->type = HH_CMD_RING;
    return true;
}

bool hh_cmd_parse(const char *leaf, const char *payload, size_t len, hh_cmd_source_t source,
                  hh_cmd_t *out, char reason[HH_CMD_REASON_MAX])
{
    bool is_ota = strcmp(leaf, "ota") == 0;
    size_t limit = is_ota ? HH_CMD_OTA_PAYLOAD_MAX : HH_CMD_PAYLOAD_MAX;
    char text[HH_CMD_OTA_PAYLOAD_MAX + 1];
    bool ok;

    memset(out, 0, sizeof(*out));
    out->source = source;
    reason[0] = '\0';

    if (len == 0)
    {
        set_reason(reason, "missing");
        return false;
    }
    if (len > limit)
    {
        set_reason(reason, "oversize");
        return false;
    }
    memcpy(text, payload, len);
    text[len] = '\0';

    /* Legacy tooling publishes a bare URL to cmd/ota. */
    if (is_ota && text[0] != '{')
    {
        size_t n = strlen(text);
        while (n > 0 && (text[n - 1] == '\n' || text[n - 1] == '\r' || text[n - 1] == ' '))
        {
            text[--n] = '\0';
        }
        if (n >= sizeof(out->url) || !url_ok(text))
        {
            set_reason(reason, "range");
            return false;
        }
        memcpy(out->url, text, n + 1);
        out->type = HH_CMD_OTA_URL;
        return true;
    }

    /* commands are flat objects */
    cJSON *obj = hh_json_depth_ok(text, len, 1) ? cJSON_ParseWithLength(text, len) : NULL;
    if (obj == NULL || !cJSON_IsObject(obj))
    {
        cJSON_Delete(obj);
        set_reason(reason, "parse");
        return false;
    }
    if (!copy_str(cJSON_GetObjectItemCaseSensitive(obj, "id"), out->id, sizeof(out->id)))
    {
        cJSON_Delete(obj);
        set_reason(reason, "range");
        return false;
    }

    if (strcmp(leaf, "reboot") == 0)
    {
        ok = parse_reboot(obj, out, reason);
    }
    else if (is_ota)
    {
        ok = parse_ota(obj, out, reason);
    }
    else if (strcmp(leaf, "ring") == 0)
    {
        ok = parse_ring(obj, out, reason);
    }
    else
    {
        set_reason(reason, "unknown_cmd");
        ok = false;
    }
    cJSON_Delete(obj);
    return ok;
}
