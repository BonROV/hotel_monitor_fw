#include "hh/types.h"

const uint8_t hh_port_num_ch[HH_NUM_PORTS] = {1, 4, 2, 4};
const uint8_t hh_port_i2c_addr[HH_NUM_PORTS] = {0x48, 0x49, 0x4A, 0x4B};

const char *hh_ch_status_str(hh_ch_status_t s)
{
    switch (s)
    {
        case HH_CH_OK:
            return "ok";
        case HH_CH_DISABLED:
            return "disabled";
        case HH_CH_ABSENT:
            return "absent";
        case HH_CH_BUS_ERROR:
            return "bus_error";
        case HH_CH_TIMEOUT:
            return "timeout";
        case HH_CH_CFG_MISMATCH:
            return "cfg_mismatch";
        case HH_CH_STALE:
            return "stale";
        default:
            return "unknown";
    }
}
