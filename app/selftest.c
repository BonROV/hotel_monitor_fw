#include <stdio.h>
#include <string.h>

#include "hh/selftest.h"

hh_selftest_result_t hh_selftest_eval(const hh_selftest_inputs_t *in, uint32_t uptime_ms,
                                      uint32_t timeout_ms, uint32_t stable_window_ms,
                                      uint32_t min_internal_free, char *reason, size_t reason_cap)
{
    const char *unmet = NULL;

    if (in->force_fail)
    {
        unmet = "forced";
    }
    else if (!in->config_loaded)
    {
        unmet = "config";
    }
    else if (!in->link_up)
    {
        unmet = "link";
    }
    else if (!in->ip_ok)
    {
        unmet = "ip";
    }
    else if (!in->httpd_ok)
    {
        unmet = "httpd";
    }
    else if (in->mqtt_enabled && !in->mqtt_boot_acked)
    {
        unmet = "mqtt_puback";
    }
    else if (!in->mqtt_enabled && in->zenoh_enabled && !in->zenoh_up)
    {
        unmet = "zenoh_session";
    }
    else if (in->sampler_present && in->sweeps < 10)
    {
        unmet = "sweeps";
    }
    else if (in->internal_free < min_internal_free)
    {
        unmet = "heap";
    }
    else if (in->stable_ms < stable_window_ms)
    {
        unmet = "stable_window";
    }

    if (unmet == NULL)
    {
        snprintf(reason, reason_cap, "pass");
        return HH_SELFTEST_PASS;
    }
    snprintf(reason, reason_cap, "%s", unmet);
    if (in->force_fail || uptime_ms >= timeout_ms)
    {
        return HH_SELFTEST_FAIL;
    }
    return HH_SELFTEST_PENDING;
}
