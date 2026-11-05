/* Boot self-test: decides when a new image (or a trial configuration) has proven itself. */
#ifndef HH_SELFTEST_H
#define HH_SELFTEST_H

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    bool config_loaded;
    bool link_up;
    bool ip_ok;
    bool httpd_ok;
    bool mqtt_enabled;
    bool mqtt_boot_acked; /* PUBACK received for status/boot */
    bool zenoh_enabled;
    bool zenoh_up;
    bool sampler_present;   /* false until the sampler exists (Phase 3) */
    uint32_t sweeps;        /* completed I2C sweeps */
    uint32_t stable_ms;     /* continuous progress from every WDT-subscribed task */
    uint32_t internal_free; /* bytes */
    bool force_fail;        /* test hook */
} hh_selftest_inputs_t;

typedef enum
{
    HH_SELFTEST_PENDING = 0,
    HH_SELFTEST_PASS,
    HH_SELFTEST_FAIL,
} hh_selftest_result_t;

/* Evaluate once per second. `reason` (>= 32 bytes) receives the first unmet criterion. */
hh_selftest_result_t hh_selftest_eval(const hh_selftest_inputs_t *in, uint32_t uptime_ms,
                                      uint32_t timeout_ms, uint32_t stable_window_ms,
                                      uint32_t min_internal_free, char *reason, size_t reason_cap);

#endif
