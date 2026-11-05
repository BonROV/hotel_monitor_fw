#include <string.h>

#include "hh/bender.h"

/* Decimal field: 1..10 digits, no sign, ends at a space or at `end`; value must be <= max. */
static bool field_u32(const uint8_t **p, const uint8_t *end, uint32_t max, uint32_t *out)
{
    const uint8_t *s = *p;
    uint64_t v = 0;
    int digits = 0;
    while (s < end && *s != ' ')
    {
        if (*s < '0' || *s > '9' || ++digits > 10)
        {
            return false;
        }
        v = v * 10u + (uint64_t)(*s - '0');
        s++;
    }
    if (digits == 0 || v > max)
    {
        return false;
    }
    *out = (uint32_t)v;
    *p = s;
    return true;
}

static int hex_nibble(uint8_t c)
{
    if (c >= '0' && c <= '9')
    {
        return c - '0';
    }
    if (c >= 'A' && c <= 'F')
    {
        return c - 'A' + 10;
    }
    if (c >= 'a' && c <= 'f')
    {
        return c - 'a' + 10;
    }
    return -1;
}

hh_bender_result_t hh_bender_parse(const uint8_t *frame, size_t len, hh_bender_frame_t *out)
{
    const uint8_t *p = frame;
    const uint8_t *end = frame + len;
    uint32_t v[6];

    if (len < 4 || memcmp(frame, "BGF ", 4) != 0)
    {
        return HH_BENDER_NOT_BGF;
    }
    /* "*XX" tail: the checksum covers everything before the '*' */
    if (len < 4 + 3 || end[-3] != '*')
    {
        return HH_BENDER_MALFORMED;
    }
    const uint8_t *star = end - 3;
    int hi = hex_nibble(end[-2]), lo = hex_nibble(end[-1]);
    if (hi < 0 || lo < 0)
    {
        return HH_BENDER_MALFORMED;
    }

    p += 4;
    static const uint32_t max[6] = {HH_BENDER_CH - 1, 1, UINT32_MAX, UINT32_MAX, 1000, UINT32_MAX};
    for (int i = 0; i < 6; i++)
    {
        if (!field_u32(&p, star, max[i], &v[i]) || p >= star || *p != ' ')
        {
            return HH_BENDER_MALFORMED; /* every field, including the last, ends with a space */
        }
        p++;
    }
    if (p != star)
    {
        return HH_BENDER_MALFORMED; /* extra field or extra spaces */
    }

    uint8_t sum = 0;
    for (const uint8_t *q = frame; q < star; q++)
    {
        sum = (uint8_t)(sum + *q);
    }
    if (sum != (uint8_t)((hi << 4) | lo))
    {
        return HH_BENDER_BAD_CHECKSUM;
    }

    out->id = (uint8_t)v[0];
    out->ok = v[1] == 1;
    out->period_us = v[2];
    out->high_us = v[3];
    out->duty_permille = (uint16_t)v[4];
    out->resistance_kohm = v[5];
    return HH_BENDER_OK;
}

void hh_bender_apply(hh_bender_state_t *st, hh_bender_result_t r, const hh_bender_frame_t *f,
                     uint64_t t_ms)
{
    switch (r)
    {
        case HH_BENDER_OK:
        {
            hh_bender_ch_t *c = &st->ch[f->id];
            c->last = *f;
            c->seq++;
            c->t_ms = t_ms;
            st->seq++;
            break;
        }
        case HH_BENDER_BAD_CHECKSUM:
            st->bad_checksum++;
            break;
        default:
            st->unparsed++;
            break;
    }
}

hh_bender_result_t hh_bender_update(hh_bender_state_t *st, const uint8_t *frame, size_t len,
                                    uint64_t t_ms)
{
    hh_bender_frame_t f;
    hh_bender_result_t r = hh_bender_parse(frame, len, &f);
    hh_bender_apply(st, r, &f, t_ms);
    return r;
}

bool hh_bender_ch_valid(const hh_bender_ch_t *c, uint64_t now_ms)
{
    /* A frame stamped a few ms after the caller read its clock (the receiver runs at a higher
     * priority) is fresh, not infinitely old: never let the age underflow. */
    return c->seq != 0 && (now_ms <= c->t_ms || now_ms - c->t_ms < HH_BENDER_STALE_MS);
}
