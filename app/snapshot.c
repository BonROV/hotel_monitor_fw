#include "hh/snapshot.h"

hh_ch_status_t hh_sample_status(const hh_analog_sample_t *s, uint64_t now_ms,
                                uint32_t stale_after_ms)
{
    /* now_ms > t_ms guards the unsigned age against a reader clock sampled before the sweep stamp
     */
    if (s->status == HH_CH_OK && now_ms > s->t_ms && now_ms - s->t_ms > stale_after_ms)
    {
        return HH_CH_STALE;
    }
    return s->status;
}

float hh_raw_to_volts(int16_t raw, float pga_fs_v)
{
    return ((float)raw / 32768.0f) * pga_fs_v;
}

float hh_port_vdd_v(hh_port_t port)
{
    /* J3/J4 ADCs run from TPS7A1601 regulators set to ~5.345 V; J1/J2 run from isolated 5 V modules
     * whose exact output is not characterised (reported, not measured). */
    switch (port)
    {
        case HH_PORT_J3:
        case HH_PORT_J4:
            return 5.345f;
        default:
            return 5.0f;
    }
}
