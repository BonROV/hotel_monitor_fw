/* Leak detection: threshold with hysteresis and debounce on each raw sample. No filtering. */
#ifndef HH_LEAK_H
#define HH_LEAK_H

#include <stdbool.h>
#include <stdint.h>

#include "hh/snapshot.h"

typedef struct
{
    hh_leak_state_t state;
    uint8_t wet_count;
    uint8_t dry_count;
    uint32_t wet_events;
    uint64_t last_wet_t_ms;
    uint32_t seq;
} hh_leak_fsm_t;

void hh_leak_init(hh_leak_fsm_t *f);

/* Feed one sample. An invalid sample drops the state to UNKNOWN. Returns true when the state
 * changed. */
bool hh_leak_update(hh_leak_fsm_t *f, bool sample_valid, float volts, float wet_below_v,
                    float dry_above_v, uint8_t debounce, uint64_t t_ms);

void hh_leak_export(const hh_leak_fsm_t *f, uint64_t t_ms, hh_leak_sample_t *out);

const char *hh_leak_state_str(hh_leak_state_t s);

#endif
