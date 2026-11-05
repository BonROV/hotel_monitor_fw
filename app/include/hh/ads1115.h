/* ADS1115 single-shot conversions, split into start / readback / read so one task can run several
 * chips in parallel. Register map: 0 conversion, 1 config. */
#ifndef DRIVERS_ADS1115_H
#define DRIVERS_ADS1115_H

#include <stdint.h>

#include "hh/i2c_bus.h"

hh_err_t hh_ads1115_start(const hh_i2c_bus_t *bus, uint8_t addr, uint16_t config);
hh_err_t hh_ads1115_read_config(const hh_i2c_bus_t *bus, uint8_t addr, uint16_t *config);
hh_err_t hh_ads1115_read_conversion(const hh_i2c_bus_t *bus, uint8_t addr, int16_t *raw);

#endif
