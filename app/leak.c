#include <string.h>

#include "hh/leak.h"

void hh_leak_init(hh_leak_fsm_t *f)
{
    memset(f, 0, sizeof(*f));
    f->state = HH_LEAK_UNKNOWN;
}

bool hh_leak_update(hh_leak_fsm_t *f, bool sample_valid, float volts, float wet_below_v,
                    float dry_above_v, uint8_t debounce, uint64_t t_ms)
{
    hh_leak_state_t before = f->state;

    if (!sample_valid)
    {
        f->state = HH_LEAK_UNKNOWN;
        f->wet_count = 0;
        f->dry_count = 0;
        return before != f->state;
    }
    f->seq++;

    if (volts <= wet_below_v)
    {
        f->dry_count = 0;
        if (f->wet_count < 255)
        {
            f->wet_count++;
        }
        if (f->wet_count >= debounce && f->state != HH_LEAK_WET)
        {
            f->state = HH_LEAK_WET;
            f->wet_events++;
            f->last_wet_t_ms = t_ms;
        }
    }
    else if (volts >= dry_above_v)
    {
        f->wet_count = 0;
        if (f->dry_count < 255)
        {
            f->dry_count++;
        }
        if (f->dry_count >= debounce && f->state != HH_LEAK_DRY)
        {
            f->state = HH_LEAK_DRY;
        }
    }
    else
    {
        /* inside the hysteresis band: hold the current state, restart both counts */
        f->wet_count = 0;
        f->dry_count = 0;
    }
    return before != f->state;
}

void hh_leak_export(const hh_leak_fsm_t *f, uint64_t t_ms, hh_leak_sample_t *out)
{
    out->state = f->state;
    out->seq = f->seq;
    out->t_ms = t_ms;
    out->wet_events = f->wet_events;
    out->last_wet_t_ms = f->last_wet_t_ms;
}

const char *hh_leak_state_str(hh_leak_state_t s)
{
    switch (s)
    {
        case HH_LEAK_DRY:
            return "dry";
        case HH_LEAK_WET:
            return "wet";
        default:
            return "unknown";
    }
}
