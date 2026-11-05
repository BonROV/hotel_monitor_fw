/* The sampler owns the I2C bus. Each sweep converts one input on every present ADS1115 in parallel,
 * runs the leak logic on the raw J2 samples, drives the BME688 state machine between slots, and
 * commits one snapshot. No heap after init; all buffers are static. */
#include <string.h>

#include "bme68x.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "bsp/bsp.h"
#include "hh/ads1115.h"
#include "hh/ads_sched.h"
#include "hh/leak.h"

static const char *TAG = "sampler";

#define REPROBE_SWEEPS  10 /* absent chips are probed once per second at 100 ms sweeps */
#define BUS_FAIL_STREAK 3
#define SCAN_PER_SWEEP  8
#define BME_MAX_TRIES   5
#define BME_ADDR        0x77

static hh_snapshot_t s_local;  /* owned by the sampler */
static hh_snapshot_t s_shared; /* copied under s_lock */
static SemaphoreHandle_t s_lock;
static hh_leak_fsm_t s_leak[HH_NUM_LEAK_CH];
static bool s_present[HH_NUM_PORTS];
static uint16_t s_cfg_word[HH_NUM_PORTS];
static bool s_started[HH_NUM_PORTS];

/* BME688 */
static struct bme68x_dev s_bme;
static struct bme68x_conf s_bme_conf;
static struct bme68x_heatr_conf s_bme_heatr;
static uint8_t s_bme_addr = BME_ADDR;
static bool s_bme_ready;
static enum
{
    BME_IDLE,
    BME_WAIT
} s_bme_state;
static uint64_t s_bme_ready_at;
static uint64_t s_bme_next;
static uint64_t s_bme_reinit_at;
static uint8_t s_bme_tries;

static BME68X_INTF_RET_TYPE bme_read(uint8_t reg, uint8_t *data, uint32_t len, void *intf_ptr)
{
    (void)intf_ptr;
    return bsp_i2c_bus()->write_read(NULL, s_bme_addr, &reg, 1, data, len) == HH_OK ? 0 : -1;
}

static BME68X_INTF_RET_TYPE bme_write(uint8_t reg, const uint8_t *data, uint32_t len,
                                      void *intf_ptr)
{
    uint8_t buf[32];
    (void)intf_ptr;
    if (len + 1 > sizeof(buf))
    {
        return -1;
    }
    buf[0] = reg;
    memcpy(&buf[1], data, len);
    return bsp_i2c_bus()->write(NULL, s_bme_addr, buf, len + 1) == HH_OK ? 0 : -1;
}

static void bme_delay_us(uint32_t period, void *intf_ptr)
{
    (void)intf_ptr;
    if (period >= 1000)
    {
        vTaskDelay(pdMS_TO_TICKS((period + 999) / 1000));
    }
    else
    {
        esp_rom_delay_us(period);
    }
}

static bool bme_init(const hh_config_t *cfg)
{
    if (!bsp_i2c_probe(BME_ADDR))
    {
        return false;
    }
    memset(&s_bme, 0, sizeof(s_bme));
    s_bme.intf = BME68X_I2C_INTF;
    s_bme.read = bme_read;
    s_bme.write = bme_write;
    s_bme.delay_us = bme_delay_us;
    s_bme.intf_ptr = &s_bme_addr;
    s_bme.amb_temp = 25;
    if (bme68x_init(&s_bme) != BME68X_OK)
    {
        return false;
    }
    s_bme_conf.filter = BME68X_FILTER_OFF;
    s_bme_conf.odr = BME68X_ODR_NONE;
    s_bme_conf.os_hum = BME68X_OS_2X;
    s_bme_conf.os_pres = BME68X_OS_4X;
    s_bme_conf.os_temp = BME68X_OS_8X;
    s_bme_heatr.enable = cfg->ambient.heater_enabled ? BME68X_ENABLE : BME68X_DISABLE;
    s_bme_heatr.heatr_temp = cfg->ambient.heater_temp_c;
    s_bme_heatr.heatr_dur = cfg->ambient.heater_duration_ms;
    if (bme68x_set_conf(&s_bme_conf, &s_bme) != BME68X_OK ||
        bme68x_set_heatr_conf(BME68X_FORCED_MODE, &s_bme_heatr, &s_bme) != BME68X_OK)
    {
        return false;
    }
    ESP_LOGI(TAG, "BME688 ready at 0x%02x", BME_ADDR);
    return true;
}

/* Trigger, then read only once the sensor reports new data: the Bosch driver never polls here. */
static void bme_step(const hh_config_t *cfg, uint64_t now)
{
    hh_ambient_sample_t *a = &s_local.ambient;
    if (!cfg->ambient.enabled)
    {
        return;
    }
    if (!s_bme_ready)
    {
        if (now >= s_bme_reinit_at)
        {
            s_bme_ready = bme_init(cfg);
            s_bme_reinit_at = now + 10000;
            s_local.stats.ambient_present = s_bme_ready;
        }
        return;
    }
    if (s_bme_state == BME_IDLE && now >= s_bme_next)
    {
        if (bme68x_set_op_mode(BME68X_FORCED_MODE, &s_bme) != BME68X_OK)
        {
            s_local.stats.ambient_errors++;
            s_bme_ready = false;
            a->valid = false;
            return;
        }
        uint32_t dur_us = bme68x_get_meas_dur(BME68X_FORCED_MODE, &s_bme_conf, &s_bme);
        s_bme_ready_at = now + dur_us / 1000u + s_bme_heatr.heatr_dur + 20u;
        s_bme_state = BME_WAIT;
        s_bme_tries = 0;
        s_bme_next += cfg->ambient.period_ms;
        if (s_bme_next <= now)
        {
            s_bme_next = now + cfg->ambient.period_ms;
        }
    }
    else if (s_bme_state == BME_WAIT && now >= s_bme_ready_at)
    {
        /* After the computed measurement time the data is normally ready on the first read; the
         * driver's own retry (up to 5 x 10 ms) only runs when it is not. */
        struct bme68x_data d;
        uint8_t n = 0;
        int8_t rc = bme68x_get_data(BME68X_FORCED_MODE, &d, &n, &s_bme);
        if (rc == BME68X_W_NO_NEW_DATA && ++s_bme_tries <= BME_MAX_TRIES)
        {
            return; /* try again next sweep */
        }
        if (rc != BME68X_OK || n == 0)
        {
            s_local.stats.ambient_errors++;
            a->valid = false;
            if (rc < 0)
            {
                s_bme_ready = false; /* bus-level failure: re-initialise later */
            }
        }
        else
        {
            a->valid = true;
            a->seq++;
            a->t_ms = now;
            a->temperature_c = d.temperature;
            a->humidity_pct = d.humidity;
            a->pressure_pa = d.pressure;
            a->gas_ohm = (d.status & BME68X_GASM_VALID_MSK) ? d.gas_resistance : 0.0f;
        }
        s_bme_state = BME_IDLE;
    }
}

static uint8_t s_scan_next = 0x08;
static uint8_t s_scan_tmp[HH_SCAN_MAX_FOUND];
static uint8_t s_scan_tmp_n;
static uint64_t s_scan_next_at;

static void scan_step(const hh_config_t *cfg, uint64_t now)
{
    if (cfg->i2c.scan_period_s == 0 || now < s_scan_next_at)
    {
        return;
    }
    for (int i = 0; i < SCAN_PER_SWEEP && s_scan_next <= 0x77; i++, s_scan_next++)
    {
        if (bsp_i2c_probe(s_scan_next) && s_scan_tmp_n < HH_SCAN_MAX_FOUND)
        {
            s_scan_tmp[s_scan_tmp_n++] = s_scan_next;
        }
    }
    if (s_scan_next > 0x77)
    {
        memcpy(s_local.scan_found, s_scan_tmp, sizeof(s_scan_tmp));
        s_local.scan_n_found = s_scan_tmp_n;
        s_local.scan_t_ms = now;
        s_scan_next = 0x08;
        s_scan_tmp_n = 0;
        s_scan_next_at = now + (uint64_t)cfg->i2c.scan_period_s * 1000ULL;
    }
}

static void mark_port(hh_port_t p, hh_ch_status_t st)
{
    for (int c = 0; c < hh_port_num_ch[p]; c++)
    {
        s_local.analog[p][c].status = st;
    }
}

static void sweep(const hh_config_t *cfg, uint64_t t0)
{
    const hh_i2c_bus_t *bus = bsp_i2c_bus();
    bool any_fail = false;
    bool any_ok = false;

    for (int slot = 0; slot < HH_MAX_CH_PER_PORT; slot++)
    {
        uint32_t tconv = 0;
        memset(s_started, 0, sizeof(s_started));
        for (int p = 0; p < HH_NUM_PORTS; p++)
        {
            if (slot >= hh_port_num_ch[p])
            {
                continue;
            }
            hh_analog_sample_t *s = &s_local.analog[p][slot];
            const hh_cfg_analog_ch_t *cc = &cfg->port[p].ch[slot];
            s->t_ms = t0;
            s->pga_fs_v = cc->pga_fs_v;
            s->sps = cc->data_rate_sps;
            if (!cfg->port[p].enabled || !cc->enabled)
            {
                s->status = HH_CH_DISABLED;
                continue;
            }
            if (!s_present[p])
            {
                s->status = HH_CH_ABSENT;
                continue;
            }
            s_cfg_word[p] = hh_ads_config_word((uint8_t)slot, cc->pga_fs_v, cc->data_rate_sps);
            hh_err_t rc = hh_ads1115_start(bus, hh_port_i2c_addr[p], s_cfg_word[p]);
            if (rc == HH_OK)
            {
                s_started[p] = true;
                uint32_t t = hh_ads_tconv_ms(cc->data_rate_sps);
                tconv = t > tconv ? t : tconv;
            }
            else if (rc == HH_ERR_NOT_FOUND)
            {
                s_present[p] = false;
                mark_port((hh_port_t)p, HH_CH_ABSENT);
                ESP_LOGW(TAG, "ADC 0x%02x stopped responding", hh_port_i2c_addr[p]);
            }
            else
            {
                s->status = rc == HH_ERR_TIMEOUT ? HH_CH_TIMEOUT : HH_CH_BUS_ERROR;
                s_local.stats.adc_errors[p]++;
                s_local.stats.bus_errors++;
                any_fail = true;
            }
        }
        if (tconv == 0)
        {
            continue;
        }
        vTaskDelay(pdMS_TO_TICKS(tconv));
        for (int p = 0; p < HH_NUM_PORTS; p++)
        {
            if (!s_started[p])
            {
                continue;
            }
            hh_analog_sample_t *s = &s_local.analog[p][slot];
            uint16_t rb = 0;
            hh_err_t rc = hh_ads1115_read_config(bus, hh_port_i2c_addr[p], &rb);
            if (rc == HH_OK && (rb & 0x8000u) == 0)
            {
                vTaskDelay(pdMS_TO_TICKS(2)); /* conversion still running: one short retry */
                rc = hh_ads1115_read_config(bus, hh_port_i2c_addr[p], &rb);
                if (rc == HH_OK && (rb & 0x8000u) == 0)
                {
                    rc = HH_ERR_TIMEOUT;
                }
            }
            if (rc == HH_OK && !hh_ads_config_matches(s_cfg_word[p], rb))
            {
                s->status = HH_CH_CFG_MISMATCH; /* chip reset (e.g. 24 V dropout) */
                s_local.stats.adc_errors[p]++;
                continue;
            }
            int16_t raw = 0;
            if (rc == HH_OK)
            {
                rc = hh_ads1115_read_conversion(bus, hh_port_i2c_addr[p], &raw);
            }
            if (rc == HH_OK)
            {
                s->status = HH_CH_OK;
                s->raw = raw;
                s->seq++;
                any_ok = true;
            }
            else if (rc == HH_ERR_NOT_FOUND)
            {
                s_present[p] = false;
                mark_port((hh_port_t)p, HH_CH_ABSENT);
            }
            else
            {
                s->status = rc == HH_ERR_TIMEOUT ? HH_CH_TIMEOUT : HH_CH_BUS_ERROR;
                s_local.stats.adc_errors[p]++;
                s_local.stats.bus_errors++;
                any_fail = true;
            }
        }
    }

    static uint8_t fail_streak;
    if (any_fail && !any_ok)
    {
        if (++fail_streak >= BUS_FAIL_STREAK)
        {
            fail_streak = 0;
            s_local.stats.bus_resets++;
            (void)bsp_i2c_reset();
            ESP_LOGW(TAG, "bus reset after repeated failures");
        }
    }
    else
    {
        fail_streak = 0;
    }
}

/* Presence is proven by a full config write, not by an address probe: with its 24 V domain off, an
 * isolated ADS1115 behind the ISO1540 still acknowledges the address phase, so i2c_master_probe()
 * reports it present and every following transfer NACKs. */
static void reprobe(const hh_config_t *cfg)
{
    const hh_i2c_bus_t *bus = bsp_i2c_bus();
    for (int p = 0; p < HH_NUM_PORTS; p++)
    {
        if (!s_present[p] && cfg->port[p].enabled)
        {
            uint16_t word = hh_ads_config_word(0, cfg->port[p].ch[0].pga_fs_v,
                                               cfg->port[p].ch[0].data_rate_sps);
            if (hh_ads1115_start(bus, hh_port_i2c_addr[p], word) == HH_OK)
            {
                s_present[p] = true;
                ESP_LOGI(TAG, "ADC 0x%02x present", hh_port_i2c_addr[p]);
            }
        }
        s_local.stats.adc_present[p] = s_present[p];
    }
}

static void leak_step(const hh_config_t *cfg, uint64_t t0)
{
    for (int c = 0; c < HH_NUM_LEAK_CH; c++)
    {
        const hh_analog_sample_t *src = &s_local.analog[HH_PORT_J2][c];
        bool valid = cfg->leak.enabled && cfg->leak.ch[c].enabled && src->status == HH_CH_OK;
        float volts = valid ? hh_raw_to_volts(src->raw, src->pga_fs_v) : 0.0f;
        (void)hh_leak_update(&s_leak[c], valid, volts, cfg->leak.wet_below_v, cfg->leak.dry_above_v,
                             cfg->leak.debounce_samples, t0);
        hh_leak_export(&s_leak[c], t0, &s_local.leak[c]);
    }
}

static void commit(void)
{
    s_local.generation++;
    if (xSemaphoreTake(s_lock, pdMS_TO_TICKS(5)) == pdTRUE)
    {
        s_shared = s_local;
        xSemaphoreGive(s_lock);
    }
}

static void sampler_task(void *arg)
{
    (void)arg;
    const hh_config_t *cfg = &bsp_config()->cfg;
    const TickType_t period = pdMS_TO_TICKS(cfg->sampling.period_ms);
    TickType_t wake = xTaskGetTickCount();
    uint32_t sweeps_since_probe = REPROBE_SWEEPS;

    bsp_wdt_subscribe("i2c_sampler");
    for (int c = 0; c < HH_NUM_LEAK_CH; c++)
    {
        hh_leak_init(&s_leak[c]);
    }
    if (bsp_i2c_init(cfg->i2c.speed_hz, cfg->i2c.timeout_ms) != HH_OK)
    {
        ESP_LOGE(TAG, "no I2C bus; sampler idle");
        for (;;)
        {
            bsp_wdt_feed();
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }

    for (;;)
    {
        uint64_t t0 = bsp_time_ms();
        if (++sweeps_since_probe >= REPROBE_SWEEPS)
        {
            sweeps_since_probe = 0;
            reprobe(cfg);
        }
        s_local.t_ms = t0;
        sweep(cfg, t0);
        leak_step(cfg, t0);
        bme_step(cfg, bsp_time_ms());
        scan_step(cfg, bsp_time_ms());

        uint32_t dt = (uint32_t)(bsp_time_ms() - t0);
        s_local.stats.sweeps++;
        s_local.stats.sweep_ms_last = dt;
        if (dt > s_local.stats.sweep_ms_max)
        {
            s_local.stats.sweep_ms_max = dt;
        }
        {
            int32_t delta = (int32_t)(dt * 10u) - (int32_t)s_local.stats.sweep_ms_avg_x10;
            s_local.stats.sweep_ms_avg_x10 =
                (uint32_t)((int32_t)s_local.stats.sweep_ms_avg_x10 + delta / 10);
        }
        commit();
        bsp_wdt_feed();

        if (xTaskGetTickCount() - wake > period)
        {
            s_local.stats.overruns++;
            wake = xTaskGetTickCount(); /* no catch-up burst */
        }
        vTaskDelayUntil(&wake, period);
    }
}

void sampler_start(void)
{
    s_lock = xSemaphoreCreateMutex();
    memset(&s_local, 0, sizeof(s_local));
    xTaskCreate(sampler_task, "i2c_sampler", 4096, NULL, 12, NULL);
}

void bsp_snapshot_read(hh_snapshot_t *out)
{
    if (s_lock != NULL && xSemaphoreTake(s_lock, pdMS_TO_TICKS(5)) == pdTRUE)
    {
        *out = s_shared;
        xSemaphoreGive(s_lock);
    }
    else
    {
        memset(out, 0, sizeof(*out));
    }
}

uint32_t bsp_snapshot_generation(void)
{
    return s_shared
        .generation; /* 32-bit aligned read; a torn value only delays a publish by a tick */
}
