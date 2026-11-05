/* Abstract I2C master operations. The BSP supplies them; drivers never include SDK headers. */
#ifndef DRIVERS_I2C_BUS_H
#define DRIVERS_I2C_BUS_H

#include <stddef.h>
#include <stdint.h>

#include "hh/err.h"

typedef struct hh_i2c_bus
{
    /* HH_ERR_NOT_FOUND = address NACK (device absent), HH_ERR_TIMEOUT, HH_ERR_BUS otherwise. */
    hh_err_t (*write)(void *ctx, uint8_t addr, const uint8_t *data, size_t len);
    hh_err_t (*write_read)(void *ctx, uint8_t addr, const uint8_t *wr, size_t wlen, uint8_t *rd,
                           size_t rlen);
    void *ctx;
} hh_i2c_bus_t;

#endif
