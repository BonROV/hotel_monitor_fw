/* Leak FSM, publish-rate scheduler, snapshot staleness, telemetry JSON and the ADS1115 driver. */
#include <string.h>

#include "hh/ads1115.h"
#include "hh/leak.h"
#include "hh/rate.h"
#include "hh/snapshot.h"
#include "hh/telemetry_json.h"
#include "unity.h"

void setUp(void)
{
}

void tearDown(void)
{
}

static void test_leak_fsm(void)
{
    hh_leak_fsm_t f;
    hh_leak_init(&f);
    TEST_ASSERT_EQUAL_INT(HH_LEAK_UNKNOWN, f.state);

    /* dry needs `debounce` consecutive samples above dry_above */
    TEST_ASSERT_FALSE(hh_leak_update(&f, true, 4.85f, 3.2f, 3.5f, 3, 100));
    TEST_ASSERT_FALSE(hh_leak_update(&f, true, 4.85f, 3.2f, 3.5f, 3, 200));
    TEST_ASSERT_TRUE(hh_leak_update(&f, true, 4.85f, 3.2f, 3.5f, 3, 300));
    TEST_ASSERT_EQUAL_INT(HH_LEAK_DRY, f.state);

    /* exactly at the wet threshold counts as wet; two samples are not enough */
    TEST_ASSERT_FALSE(hh_leak_update(&f, true, 3.2f, 3.2f, 3.5f, 3, 400));
    TEST_ASSERT_FALSE(hh_leak_update(&f, true, 3.2f, 3.2f, 3.5f, 3, 500));
    /* a sample inside the band restarts the count and holds DRY */
    TEST_ASSERT_FALSE(hh_leak_update(&f, true, 3.4f, 3.2f, 3.5f, 3, 600));
    TEST_ASSERT_EQUAL_INT(HH_LEAK_DRY, f.state);
    TEST_ASSERT_FALSE(hh_leak_update(&f, true, 0.1f, 3.2f, 3.5f, 3, 700));
    TEST_ASSERT_FALSE(hh_leak_update(&f, true, 0.1f, 3.2f, 3.5f, 3, 800));
    TEST_ASSERT_TRUE(hh_leak_update(&f, true, 0.1f, 3.2f, 3.5f, 3, 900));
    TEST_ASSERT_EQUAL_INT(HH_LEAK_WET, f.state);
    TEST_ASSERT_EQUAL_UINT(1, f.wet_events);
    TEST_ASSERT_EQUAL_UINT64(900, f.last_wet_t_ms);

    /* 3.49 V is still in the band: stays WET (hysteresis) */
    for (int i = 0; i < 10; i++)
    {
        TEST_ASSERT_FALSE(hh_leak_update(&f, true, 3.49f, 3.2f, 3.5f, 3, 1000 + (uint64_t)i));
    }
    TEST_ASSERT_EQUAL_INT(HH_LEAK_WET, f.state);

    /* invalid sample -> unknown, never "dry" */
    TEST_ASSERT_TRUE(hh_leak_update(&f, false, 0.0f, 3.2f, 3.5f, 3, 2000));
    TEST_ASSERT_EQUAL_INT(HH_LEAK_UNKNOWN, f.state);
    TEST_ASSERT_EQUAL_UINT(1, f.wet_events);

    /* debounce 1 reacts immediately */
    TEST_ASSERT_TRUE(hh_leak_update(&f, true, 3.5f, 3.2f, 3.5f, 1, 2100));
    TEST_ASSERT_EQUAL_INT(HH_LEAK_DRY, f.state);

    hh_leak_sample_t out;
    hh_leak_export(&f, 2100, &out);
    TEST_ASSERT_EQUAL_INT(HH_LEAK_DRY, out.state);
    TEST_ASSERT_EQUAL_UINT(1, out.wet_events);
    TEST_ASSERT_EQUAL_STRING("wet", hh_leak_state_str(HH_LEAK_WET));
}

static void test_rate_no_burst(void)
{
    hh_rate_t r;
    hh_rate_init_hz(&r, 10, 1000);
    TEST_ASSERT_EQUAL_UINT(100, r.period_ms);
    TEST_ASSERT_TRUE(hh_rate_due(&r, 1000));
    TEST_ASSERT_FALSE(hh_rate_due(&r, 1050));
    TEST_ASSERT_TRUE(hh_rate_due(&r, 1100));
    /* after a 1 s stall only one publish fires, then the schedule re-anchors */
    TEST_ASSERT_TRUE(hh_rate_due(&r, 2200));
    TEST_ASSERT_FALSE(hh_rate_due(&r, 2250));
    TEST_ASSERT_TRUE(hh_rate_due(&r, 2300));
    hh_rate_init_hz(&r, 0, 0);
    TEST_ASSERT_FALSE(hh_rate_due(&r, 99999));
}

static void test_snapshot_status_and_volts(void)
{
    hh_analog_sample_t s = {.status = HH_CH_OK, .raw = 5333, .pga_fs_v = 6.144f, .t_ms = 1000};
    TEST_ASSERT_EQUAL_INT(HH_CH_OK, hh_sample_status(&s, 1250, 300));
    TEST_ASSERT_EQUAL_INT(HH_CH_STALE, hh_sample_status(&s, 1301, 300));
    s.status = HH_CH_ABSENT;
    TEST_ASSERT_EQUAL_INT(HH_CH_ABSENT, hh_sample_status(&s, 9999, 300));
    TEST_ASSERT_FLOAT_WITHIN(0.0005f, 1.0f, hh_raw_to_volts(5333, 6.144f));
    TEST_ASSERT_FLOAT_WITHIN(0.0001f, -6.144f, hh_raw_to_volts(-32768, 6.144f));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 5.345f, hh_port_vdd_v(HH_PORT_J4));
}

static void test_telemetry_json_nulls_not_zero(void)
{
    char buf[512];
    hh_analog_sample_t s = {
        .status = HH_CH_OK, .raw = 25866, .sps = 128, .pga_fs_v = 6.144f, .seq = 42, .t_ms = 12034};
    TEST_ASSERT_GREATER_THAN(0,
                             hh_json_analog(&s, HH_CH_OK, HH_PORT_J2, 0, "b17c", buf, sizeof(buf)));
    TEST_ASSERT_NOT_NULL(strstr(
        buf, "\"valid\":true,\"status\":\"ok\",\"channel_id\":0,\"type\":0,\"scale\":6.14400005"));
    TEST_ASSERT_NOT_NULL(
        strstr(buf, "\"raw\":25866,\"volts\":4.84987497,\"saturated\":false,\"over_vdd\":false"));
    TEST_ASSERT_NOT_NULL(strstr(buf, "\"sps\":128}"));

    TEST_ASSERT_GREATER_THAN(
        0, hh_json_analog(&s, HH_CH_STALE, HH_PORT_J2, 0, "b17c", buf, sizeof(buf)));
    TEST_ASSERT_NOT_NULL(strstr(buf, "\"valid\":false,\"status\":\"stale\""));
    TEST_ASSERT_NOT_NULL(strstr(buf, "\"proportional_value\":null,\"raw\":null,\"volts\":null"));
    TEST_ASSERT_NULL(strstr(buf, "\"raw\":0"));

    s.raw = 32767;
    TEST_ASSERT_GREATER_THAN(0,
                             hh_json_analog(&s, HH_CH_OK, HH_PORT_J1, 0, "b17c", buf, sizeof(buf)));
    TEST_ASSERT_NOT_NULL(strstr(buf, "\"saturated\":true,\"over_vdd\":true"));

    hh_leak_sample_t l = {.state = HH_LEAK_UNKNOWN, .seq = 0, .t_ms = 50};
    hh_analog_sample_t src = {.status = HH_CH_ABSENT};
    TEST_ASSERT_GREATER_THAN(
        0, hh_json_leak(&l, &src, HH_CH_ABSENT, 2, 3.2f, 3.5f, "b17c", buf, sizeof(buf)));
    TEST_ASSERT_NOT_NULL(
        strstr(buf, "\"valid\":false,\"channel_id\":2,\"state\":null,\"label\":\"unknown\","
                    "\"volts\":null,\"raw\":null,\"wet_events\":0,\"last_wet_t_ms\":null"));
    l.state = HH_LEAK_WET;
    l.wet_events = 1;
    l.last_wet_t_ms = 40;
    src.status = HH_CH_OK;
    src.raw = 1000;
    src.pga_fs_v = 6.144f;
    TEST_ASSERT_GREATER_THAN(
        0, hh_json_leak(&l, &src, HH_CH_OK, 2, 3.2f, 3.5f, "b17c", buf, sizeof(buf)));
    TEST_ASSERT_NOT_NULL(
        strstr(buf, "\"valid\":true,\"channel_id\":2,\"state\":true,\"label\":\"wet\""));
    TEST_ASSERT_NOT_NULL(strstr(buf, "\"last_wet_t_ms\":40"));
    TEST_ASSERT_GREATER_THAN(0, hh_json_leak_event(&l, 2, HH_LEAK_DRY, "b17c", buf, sizeof(buf)));
    TEST_ASSERT_NOT_NULL(strstr(buf, "\"from\":\"dry\",\"to\":\"wet\""));

    hh_ambient_sample_t a = {.valid = true,
                             .temperature_c = 29.41f,
                             .humidity_pct = 26.6f,
                             .pressure_pa = 102948.0f,
                             .gas_ohm = 0.0f};
    TEST_ASSERT_GREATER_THAN(0, hh_json_ambient(&a, "b17c", buf, sizeof(buf)));
    TEST_ASSERT_NOT_NULL(strstr(buf, "\"relative_humidity\":0.26600"));
    TEST_ASSERT_NOT_NULL(strstr(buf, "\"gas_ohm\":null"));
    a.valid = false;
    TEST_ASSERT_GREATER_THAN(0, hh_json_ambient(&a, "b17c", buf, sizeof(buf)));
    TEST_ASSERT_NOT_NULL(strstr(buf, "\"valid\":false,\"temperature_c\":null"));
    TEST_ASSERT_EQUAL_INT(-1, hh_json_ambient(&a, "b17c", buf, 40));
}

/* ---- fake I2C bus for the ADS1115 driver ---- */
typedef struct
{
    uint8_t last_addr;
    uint8_t last_wr[8];
    size_t last_wlen;
    uint16_t config_reg;
    int16_t conv_reg;
    hh_err_t fail_with;
} fake_bus_t;

static hh_err_t fake_write(void *ctx, uint8_t addr, const uint8_t *data, size_t len)
{
    fake_bus_t *b = ctx;
    if (b->fail_with != HH_OK)
    {
        return b->fail_with;
    }
    b->last_addr = addr;
    b->last_wlen = len;
    memcpy(b->last_wr, data, len);
    if (data[0] == 0x01 && len == 3)
    {
        b->config_reg = (uint16_t)((data[1] << 8) | data[2]);
    }
    return HH_OK;
}

static hh_err_t fake_write_read(void *ctx, uint8_t addr, const uint8_t *wr, size_t wlen,
                                uint8_t *rd, size_t rlen)
{
    fake_bus_t *b = ctx;
    (void)addr;
    (void)wlen;
    if (b->fail_with != HH_OK)
    {
        return b->fail_with;
    }
    uint16_t v = wr[0] == 0x01 ? b->config_reg : (uint16_t)b->conv_reg;
    rd[0] = (uint8_t)(v >> 8);
    rd[1] = (uint8_t)(v & 0xFF);
    (void)rlen;
    return HH_OK;
}

static void test_ads1115_driver(void)
{
    fake_bus_t fb = {.conv_reg = -5, .config_reg = 0x8583};
    hh_i2c_bus_t bus = {.write = fake_write, .write_read = fake_write_read, .ctx = &fb};
    uint16_t cfg = 0;
    int16_t raw = 0;

    TEST_ASSERT_EQUAL_INT(HH_OK, hh_ads1115_start(&bus, 0x4B, 0xC183));
    TEST_ASSERT_EQUAL_HEX8(0x4B, fb.last_addr);
    TEST_ASSERT_EQUAL_UINT(3, fb.last_wlen);
    TEST_ASSERT_EQUAL_HEX8(0x01, fb.last_wr[0]);
    TEST_ASSERT_EQUAL_HEX8(0xC1, fb.last_wr[1]);
    TEST_ASSERT_EQUAL_HEX8(0x83, fb.last_wr[2]);
    TEST_ASSERT_EQUAL_INT(HH_OK, hh_ads1115_read_config(&bus, 0x4B, &cfg));
    TEST_ASSERT_EQUAL_HEX16(0xC183, cfg);
    TEST_ASSERT_EQUAL_INT(HH_OK, hh_ads1115_read_conversion(&bus, 0x4B, &raw));
    TEST_ASSERT_EQUAL_INT(-5, raw); /* negative codes survive the byte assembly */

    fb.fail_with = HH_ERR_NOT_FOUND;
    TEST_ASSERT_EQUAL_INT(HH_ERR_NOT_FOUND, hh_ads1115_start(&bus, 0x4A, 0xC183));
    fb.fail_with = HH_ERR_TIMEOUT;
    TEST_ASSERT_EQUAL_INT(HH_ERR_TIMEOUT, hh_ads1115_read_conversion(&bus, 0x4A, &raw));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_leak_fsm);
    RUN_TEST(test_rate_no_burst);
    RUN_TEST(test_snapshot_status_and_volts);
    RUN_TEST(test_telemetry_json_nulls_not_zero);
    RUN_TEST(test_ads1115_driver);
    return UNITY_END();
}
