/* Sampled-data model shared by the sampler and the transports. One snapshot is committed per sweep.
 */
#ifndef HH_SNAPSHOT_H
#define HH_SNAPSHOT_H

#include <stdbool.h>
#include <stdint.h>

#include "hh/types.h"

#define HH_SCAN_MAX_FOUND 16

typedef struct
{
    hh_ch_status_t status; /* at sample time; staleness is evaluated by the reader */
    int16_t raw;           /* ADS1115 count, valid when status == HH_CH_OK */
    uint16_t sps;
    float pga_fs_v; /* full scale used for this sample */
    uint32_t seq;   /* per-channel sample counter, counts only HH_CH_OK samples */
    uint64_t t_ms;  /* sweep start, monotonic */
} hh_analog_sample_t;

typedef enum
{
    HH_LEAK_UNKNOWN = 0,
    HH_LEAK_DRY,
    HH_LEAK_WET,
} hh_leak_state_t;

typedef struct
{
    hh_leak_state_t state;
    uint32_t seq;
    uint64_t t_ms;
    uint32_t wet_events;    /* transitions to WET since boot */
    uint64_t last_wet_t_ms; /* 0 = never */
} hh_leak_sample_t;

typedef struct
{
    bool valid;
    uint32_t seq;
    uint64_t t_ms;
    float temperature_c;
    float humidity_pct; /* 0..100 as the Bosch driver reports */
    float pressure_pa;
    float gas_ohm; /* 0 when the heater is off or the reading is unstable */
} hh_ambient_sample_t;

typedef struct
{
    uint32_t sweeps;
    uint32_t overruns;
    uint32_t bus_errors;
    uint32_t bus_resets;
    uint32_t sweep_ms_last;
    uint32_t sweep_ms_max;
    uint32_t sweep_ms_avg_x10;
    uint32_t adc_errors[HH_NUM_PORTS];
    bool adc_present[HH_NUM_PORTS];
    uint32_t ambient_errors;
    bool ambient_present;
} hh_sampler_stats_t;

typedef struct
{
    uint32_t generation; /* increments per commit; 0 = nothing sampled yet */
    uint64_t t_ms;       /* sweep start of this snapshot */
    hh_analog_sample_t analog[HH_NUM_PORTS][HH_MAX_CH_PER_PORT];
    hh_leak_sample_t leak[HH_NUM_LEAK_CH];
    hh_ambient_sample_t ambient;
    hh_sampler_stats_t stats;
    uint8_t scan_found[HH_SCAN_MAX_FOUND];
    uint8_t scan_n_found;
    uint64_t scan_t_ms; /* completion time of the last full scan, 0 = none */
} hh_snapshot_t;

/* Status as a reader should present it: OK samples older than `stale_after_ms` become STALE. */
hh_ch_status_t hh_sample_status(const hh_analog_sample_t *s, uint64_t now_ms,
                                uint32_t stale_after_ms);

/* ADC-pin volts from a count and PGA full scale. */
float hh_raw_to_volts(int16_t raw, float pga_fs_v);

/* Documented domain supply per port (metadata used only for an over-range warning). */
float hh_port_vdd_v(hh_port_t port);

#endif
