#include "hh/rate.h"

void hh_rate_init(hh_rate_t *r, uint32_t period_ms, uint64_t now_ms)
{
    r->period_ms = period_ms;
    r->next_ms = now_ms;
}

void hh_rate_init_hz(hh_rate_t *r, uint32_t hz, uint64_t now_ms)
{
    hh_rate_init(r, hz == 0 ? 0 : 1000u / hz, now_ms);
}

bool hh_rate_due(hh_rate_t *r, uint64_t now_ms)
{
    if (r->period_ms == 0 || now_ms < r->next_ms)
    {
        return false;
    }
    r->next_ms += r->period_ms;
    if (r->next_ms <= now_ms)
    {
        r->next_ms = now_ms + r->period_ms; /* missed more than one period: no burst */
    }
    return true;
}
