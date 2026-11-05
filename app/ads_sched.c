/* ADS1115 register maths and sweep estimate. Datasheet: config register bit fields. */
#include "hh/ads_sched.h"

static const uint16_t dr_table[] = {8, 16, 32, 64, 128, 250, 475, 860};
static const float pga_table[] = {6.144f, 4.096f, 2.048f, 1.024f, 0.512f, 0.256f};

static int dr_code(uint16_t sps)
{
    for (int i = 0; i < 8; i++)
    {
        if (dr_table[i] == sps)
        {
            return i;
        }
    }
    return -1;
}

static int pga_code(float fs)
{
    for (int i = 0; i < 6; i++)
    {
        float d = pga_table[i] - fs;
        if (d < 0.0005f && d > -0.0005f)
        {
            return i;
        }
    }
    return -1;
}

uint16_t hh_ads_config_word(uint8_t ch, float pga_fs_v, uint16_t data_rate_sps)
{
    int pga = pga_code(pga_fs_v);
    int dr = dr_code(data_rate_sps);
    if (pga < 0)
    {
        pga = 0; /* widest range is the safe fallback */
    }
    if (dr < 0)
    {
        dr = 4; /* 128 SPS */
    }
    uint32_t w = (1u << 15)                               /* OS: start single conversion */
                 | ((0x4u + ((uint32_t)ch & 0x3u)) << 12) /* MUX: AINx vs GND */
                 | ((uint32_t)pga << 9)                   /* PGA */
                 | (1u << 8)                              /* MODE: single-shot */
                 | ((uint32_t)dr << 5)                    /* DR */
                 | 0x3u;                                  /* COMP_QUE: comparator disabled */
    return (uint16_t)w;
}

bool hh_ads_config_matches(uint16_t written, uint16_t readback)
{
    return (written & 0x7FFFu) == (readback & 0x7FFFu);
}

uint32_t hh_ads_tconv_ms(uint16_t data_rate_sps)
{
    if (data_rate_sps == 0)
    {
        data_rate_sps = 128;
    }
    /* ceil(1.1 s / DR + 0.3 ms) computed in tenths of a millisecond. */
    uint32_t tenths = (11000u + data_rate_sps - 1u) / data_rate_sps + 3u;
    return (tenths + 9u) / 10u;
}

/* Transaction costs in microseconds: bits on the wire plus driver overhead. */
