/* I2C master adapter: persistent device handles, error mapping, quiet probing, bus reset. */
#include <string.h>

#include "driver/i2c_master.h"
#include "esp_log.h"

#include "bsp/board_hotel_revc.h"
#include "bsp/bsp.h"

static const char *TAG = "bsp_i2c";

#define N_DEVICES 5
static const uint8_t s_addrs[N_DEVICES] = {0x48, 0x49, 0x4A, 0x4B, 0x77};

static i2c_master_bus_handle_t s_bus;
static i2c_master_dev_handle_t s_dev[N_DEVICES];
static int s_timeout_ms = 10;
static hh_i2c_bus_t s_ops;

static hh_err_t map(esp_err_t e)
{
    switch (e)
    {
        case ESP_OK:
            return HH_OK;
        case ESP_ERR_INVALID_STATE:
            return HH_ERR_NOT_FOUND; /* address NACK */
        case ESP_ERR_TIMEOUT:
            return HH_ERR_TIMEOUT;
        default:
            return HH_ERR_BUS;
    }
}

static i2c_master_dev_handle_t handle_for(uint8_t addr)
{
    for (int i = 0; i < N_DEVICES; i++)
    {
        if (s_addrs[i] == addr)
        {
            return s_dev[i];
        }
    }
    return NULL;
}

static hh_err_t op_write(void *ctx, uint8_t addr, const uint8_t *data, size_t len)
{
    (void)ctx;
    i2c_master_dev_handle_t d = handle_for(addr);
    if (d == NULL)
    {
        return HH_ERR_INVALID;
    }
    return map(i2c_master_transmit(d, data, len, s_timeout_ms));
}

static hh_err_t op_write_read(void *ctx, uint8_t addr, const uint8_t *wr, size_t wlen, uint8_t *rd,
                              size_t rlen)
{
    (void)ctx;
    i2c_master_dev_handle_t d = handle_for(addr);
    if (d == NULL)
    {
        return HH_ERR_INVALID;
    }
    return map(i2c_master_transmit_receive(d, wr, wlen, rd, rlen, s_timeout_ms));
}

hh_err_t bsp_i2c_init(uint32_t speed_hz, uint8_t timeout_ms)
{
    i2c_master_bus_config_t cfg = {
        .i2c_port = BOARD_I2C_PORT,
        .sda_io_num = BOARD_I2C_SDA_GPIO,
        .scl_io_num = BOARD_I2C_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    s_timeout_ms = timeout_ms;
    /* A NACK from an unpowered isolated ADC is an expected state reported through health; the
     * driver\'s own ERROR log for it would otherwise print once a second. */
    esp_log_level_set("i2c.master", ESP_LOG_NONE);
    esp_err_t e = i2c_new_master_bus(&cfg, &s_bus);
    if (e != ESP_OK)
    {
        ESP_LOGE(TAG, "bus init failed: %s", esp_err_to_name(e));
        return HH_ERR_BUS;
    }
    for (int i = 0; i < N_DEVICES; i++)
    {
        i2c_device_config_t dc = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = s_addrs[i],
            .scl_speed_hz = speed_hz,
        };
        if (i2c_master_bus_add_device(s_bus, &dc, &s_dev[i]) != ESP_OK)
        {
            ESP_LOGE(TAG, "add device 0x%02x failed", s_addrs[i]);
            return HH_ERR_BUS;
        }
    }
    s_ops.write = op_write;
    s_ops.write_read = op_write_read;
    s_ops.ctx = NULL;
    ESP_LOGI(TAG, "bus ready SDA %d SCL %d %u Hz", BOARD_I2C_SDA_GPIO, BOARD_I2C_SCL_GPIO,
             (unsigned)speed_hz);
    return HH_OK;
}

const hh_i2c_bus_t *bsp_i2c_bus(void)
{
    return &s_ops;
}

bool bsp_i2c_probe(uint8_t addr)
{
    return s_bus != NULL && i2c_master_probe(s_bus, addr, s_timeout_ms) == ESP_OK;
}

hh_err_t bsp_i2c_reset(void)
{
    return s_bus != NULL && i2c_master_bus_reset(s_bus) == ESP_OK ? HH_OK : HH_ERR_BUS;
}
