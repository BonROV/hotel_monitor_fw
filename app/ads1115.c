#include "hh/ads1115.h"

#define REG_CONVERSION 0x00u
#define REG_CONFIG     0x01u

hh_err_t hh_ads1115_start(const hh_i2c_bus_t *bus, uint8_t addr, uint16_t config)
{
    const uint8_t wr[3] = {REG_CONFIG, (uint8_t)(config >> 8), (uint8_t)(config & 0xFFu)};
    return bus->write(bus->ctx, addr, wr, sizeof(wr));
}

hh_err_t hh_ads1115_read_config(const hh_i2c_bus_t *bus, uint8_t addr, uint16_t *config)
{
    const uint8_t reg = REG_CONFIG;
    uint8_t rd[2];
    hh_err_t rc = bus->write_read(bus->ctx, addr, &reg, 1, rd, sizeof(rd));
    if (rc == HH_OK)
    {
        *config = (uint16_t)(((uint16_t)rd[0] << 8) | rd[1]);
    }
    return rc;
}

hh_err_t hh_ads1115_read_conversion(const hh_i2c_bus_t *bus, uint8_t addr, int16_t *raw)
{
    const uint8_t reg = REG_CONVERSION;
    uint8_t rd[2];
    hh_err_t rc = bus->write_read(bus->ctx, addr, &reg, 1, rd, sizeof(rd));
    if (rc == HH_OK)
    {
        *raw = (int16_t)(((uint16_t)rd[0] << 8) | rd[1]);
    }
    return rc;
}
