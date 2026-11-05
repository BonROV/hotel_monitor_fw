/* Shared application types: channel identity and sample validity. */
#ifndef HH_TYPES_H
#define HH_TYPES_H

#include <stdbool.h>
#include <stdint.h>

/* Fixed hardware map of the Hotel rev-c carrier. */
#define HH_NUM_PORTS       4
#define HH_MAX_CH_PER_PORT 4
#define HH_NUM_LEAK_CH     4

typedef enum
{
    HH_PORT_J1 = 0, /* ADS1115 0x48, AIN0 */
    HH_PORT_J2 = 1, /* ADS1115 0x49, AIN0-3 */
    HH_PORT_J3 = 2, /* ADS1115 0x4A, AIN0-1 */
    HH_PORT_J4 = 3, /* ADS1115 0x4B, AIN0-3 */
} hh_port_t;

/* Number of wired channels per port, indexed by hh_port_t. */
extern const uint8_t hh_port_num_ch[HH_NUM_PORTS];
/* ADS1115 7-bit address per port, indexed by hh_port_t. */
extern const uint8_t hh_port_i2c_addr[HH_NUM_PORTS];

typedef enum
{
    HH_CH_OK = 0,
    HH_CH_DISABLED,     /* disabled in configuration */
    HH_CH_ABSENT,       /* ADC did not acknowledge (e.g. no 24 V on J3/J4) */
    HH_CH_BUS_ERROR,    /* I2C transaction failed */
    HH_CH_TIMEOUT,      /* conversion did not complete in time */
    HH_CH_CFG_MISMATCH, /* config readback differed from what was written (chip reset) */
    HH_CH_STALE,        /* sample older than the staleness limit */
} hh_ch_status_t;

const char *hh_ch_status_str(hh_ch_status_t s);

#endif
