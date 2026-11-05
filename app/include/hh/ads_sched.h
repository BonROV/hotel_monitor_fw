/* ADS1115 register encoding and conversion timing (pure functions, host-testable). */
#ifndef HH_ADS_SCHED_H
#define HH_ADS_SCHED_H

#include <stdbool.h>
#include <stdint.h>

/* Config register word that starts a single-shot conversion of AINx vs GND with the given PGA
 * full scale and data rate; comparator disabled. */
uint16_t hh_ads_config_word(uint8_t ch, float pga_fs_v, uint16_t data_rate_sps);

/* True when a config readback matches what was written, ignoring the OS bit. */
bool hh_ads_config_matches(uint16_t written, uint16_t readback);

/* Conversion wait in ms: 1.1/DR plus 0.3 ms margin, rounded up. */
uint32_t hh_ads_tconv_ms(uint16_t data_rate_sps);

#endif
