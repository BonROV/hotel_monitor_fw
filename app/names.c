/* Derived names and key-expression length bounds. */
#include <stdio.h>
#include <string.h>

#include "hh/names.h"

static bool is_auto(const char *s)
{
    return strcmp(s, "auto") == 0;
}

static hh_err_t copy_or(const char *src, const char *fallback, char *dst, size_t cap)
{
    const char *s = is_auto(src) ? fallback : src;
    size_t n = strlen(s);
    if (n >= cap)
    {
        return HH_ERR_BOUNDS;
    }
    memcpy(dst, s, n + 1);
    return HH_OK;
}

hh_err_t hh_names_resolve(const hh_config_t *cfg, const uint8_t mac[6], hh_names_t *out)
{
    char tmp[HH_NAME_MAX * 2];
    hh_err_t rc;

    memset(out, 0, sizeof(*out));

    snprintf(tmp, sizeof(tmp), "hotel_%02x%02x%02x", mac[3], mac[4], mac[5]);
    if ((rc = copy_or(cfg->device.name, tmp, out->device_name, sizeof(out->device_name))) != HH_OK)
    {
        return rc;
    }

    snprintf(tmp, sizeof(tmp), "/%s", out->device_name);
    if ((rc = copy_or(cfg->device.namespace_, tmp, out->ns, sizeof(out->ns))) != HH_OK)
    {
        return rc;
    }
    snprintf(out->mqtt_root, sizeof(out->mqtt_root), "%s", out->ns + 1);

    snprintf(tmp, sizeof(tmp), "%s_%02x%02x%02x%02x%02x%02x", out->device_name, mac[0], mac[1],
             mac[2], mac[3], mac[4], mac[5]);
    if ((rc = copy_or(cfg->mqtt.client_id, tmp, out->client_id, sizeof(out->client_id))) != HH_OK)
    {
        return rc;
    }

    snprintf(tmp, sizeof(tmp), "%s", out->device_name);
    for (char *p = tmp; *p != '\0'; p++)
    {
        if (*p == '_')
        {
            *p = '-';
        }
    }
    if ((rc = copy_or(cfg->network.hostname, tmp, out->hostname, sizeof(out->hostname))) != HH_OK)
    {
        return rc;
    }

    return copy_or(cfg->zenoh.node_name, out->device_name, out->node_name, sizeof(out->node_name));
}

int hh_names_ros_topic(const hh_names_t *n, const char *cfg_topic, char *out, size_t cap)
{
    int w = cfg_topic[0] == '/' ? snprintf(out, cap, "%s", cfg_topic)
                                : snprintf(out, cap, "%s/%s", n->ns, cfg_topic);
    return (w < 0 || (size_t)w >= cap) ? -1 : w;
}

int hh_names_mqtt_topic(const hh_names_t *n, const char *cfg_topic, char *out, size_t cap)
{
    int w = snprintf(out, cap, "%s/%s", n->mqtt_root, cfg_topic);
    return (w < 0 || (size_t)w >= cap) ? -1 : w;
}

/* "@ros2_lv/<dom>/<zid:32>/<nid>/<eid>/MP/%/%/<node>/%<topic>/<type>/RIHS01_<hash:64>/::,:,:,:,,"
 */
size_t hh_names_liveliness_len(const hh_names_t *n, const char *full_topic, size_t type_name_len,
                               uint8_t domain_id)
{
    size_t len = strlen("@ros2_lv/") +
                 (domain_id >= 100  ? 3u
                  : domain_id >= 10 ? 2u
                                    : 1u) +
                 1 + 32 + 1 + 10 + 1 + 10 + 1 + 2 + 1 + 1 + 1 + 1 + 1 + strlen(n->node_name) + 1 +
                 1 + strlen(full_topic) /* mangled: '/' -> '%' keeps length */ + 1 + type_name_len +
                 1 + strlen("RIHS01_") + HH_TYPE_HASH_HEX + 1 + strlen("::,:,:,:,,");
    return len;
}
