/* Periodic publish scheduling without catch-up bursts. */
#ifndef HH_RATE_H
#define HH_RATE_H

#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    uint32_t period_ms; /* 0 = disabled */
    uint64_t next_ms;
} hh_rate_t;

void hh_rate_init(hh_rate_t *r, uint32_t period_ms, uint64_t now_ms);
void hh_rate_init_hz(hh_rate_t *r, uint32_t hz, uint64_t now_ms);

/* True once per period. A late caller gets exactly one true and the schedule re-anchors to now. */
bool hh_rate_due(hh_rate_t *r, uint64_t now_ms);

#endif
