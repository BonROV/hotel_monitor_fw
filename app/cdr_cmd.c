#include "hh/cdr_cmd.h"

#include <math.h>
#include <string.h>

// CDR encapsulation identifiers (OMG DDS-RTPS 10.2): 0x0000 CDR_BE, 0x0001 CDR_LE, 0x0002
// PL_CDR_BE, 0x0003 PL_CDR_LE. The two option bytes that follow are ignored (ROS 2 writes 00 00).
#define CDR_LE_ID0 0x00u
#define CDR_LE_ID1 0x01u

static float read_f32_le(const uint8_t *p)
{
    uint32_t u =
        (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
    float f;
    memcpy(&f, &u, sizeof f);
    return f;
}

hh_cdr_status_t hh_cdr_decode_color_rgba(const uint8_t *buf, size_t len, hh_color_rgba_t *out)
{
    if (buf == NULL || out == NULL || len < HH_CDR_COLOR_RGBA_SIZE)
    {
        return HH_CDR_ERR_SHORT;
    }
    if (buf[0] != CDR_LE_ID0 || buf[1] != CDR_LE_ID1)
    {
        return HH_CDR_ERR_ENCAPSULATION;
    }
    float v[4];
    for (size_t i = 0; i < 4; i++)
    {
        v[i] = read_f32_le(buf + 4 + 4 * i);
        if (!isfinite(v[i]))
        {
            return HH_CDR_ERR_NONFINITE;
        }
        if (v[i] < 0.0f || v[i] > 1.0f)
        {
            return HH_CDR_ERR_RANGE;
        }
    }
    out->r = v[0];
    out->g = v[1];
    out->b = v[2];
    out->a = v[3];
    return HH_CDR_OK;
}

const char *hh_cdr_status_str(hh_cdr_status_t st)
{
    switch (st)
    {
        case HH_CDR_OK:
            return "ok";
        case HH_CDR_ERR_SHORT:
            return "short";
        case HH_CDR_ERR_ENCAPSULATION:
            return "encapsulation";
        case HH_CDR_ERR_NONFINITE:
            return "nonfinite";
        case HH_CDR_ERR_RANGE:
            return "range";
    }
    return "?";
}
