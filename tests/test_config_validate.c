/* Cross-field validation rules and the YAML emitter round trip. */
#include "hh/names.h"
#include "test_support.h"

static hh_config_t cfg;
static hh_cfg_error_t err;

void setUp(void)
{
    hh_test_load_defaults(&cfg);
    memset(&err, 0, sizeof(err));
}

void tearDown(void)
{
}

static void expect_invalid(const char *overlay, const char *path_contains)
{
    hh_config_t copy = cfg;
    TEST_ASSERT_EQUAL_INT_MESSAGE(HH_OK, hh_test_overlay(&copy, overlay, &err), err.msg);
    TEST_ASSERT_NOT_EQUAL_MESSAGE(HH_OK, hh_config_validate(&copy, &err), overlay);
    TEST_ASSERT_NOT_NULL_MESSAGE(strstr(err.path, path_contains), err.path);
}

static void test_cross_field_rules(void)
{
    expect_invalid("transports:\n  mqtt: {enabled: false}\n  zenoh: {enabled: false}\n",
                   "transports");
    expect_invalid("leak: {dry_above_v: 3.2}\n", "leak.dry_above_v");
    expect_invalid("leak: {debounce_samples: 20}\n", "leak.debounce_samples"); /* 2 s at 10 Hz */
    expect_invalid("analog_ports:\n  j2_analog: {enabled: false}\n", "leak.enabled");
    expect_invalid("device: {namespace: herc/x}\n", "device.namespace");
    expect_invalid("device: {namespace: /Herc}\n", "device.namespace");
    expect_invalid("device: {name: 1abc}\n", "device.name");
    expect_invalid("transports:\n  mqtt: {uri: \"mqtt://broker:1883\"}\n", "mqtt.uri");
    expect_invalid("transports:\n  zenoh: {locator: \"tcp/10.1.70.10\"}\n", "zenoh.locator");
    expect_invalid("network: {mode: static}\n", "network.static.ip");
    expect_invalid("network:\n  static: {ip: 300.1.1.1}\n", "network.static");
    expect_invalid("time:\n  sntp: {server: \"\"}\n", "time.sntp.server");
    expect_invalid("serial_j5:\n  framing: {delimiters: []}\n", "delimiters");
    expect_invalid("serial_j5:\n  framing: {fixed_length: 512}\n", "fixed_length");
}

static void test_fixed_values_are_set(void)
{
    /* not YAML keys any more; set by hh_config_apply_fixed() and relied on by the transports */
    TEST_ASSERT_EQUAL_UINT(100, cfg.sampling.period_ms);
    TEST_ASSERT_EQUAL_FLOAT(6.144f, cfg.port[HH_PORT_J4].ch[2].pga_fs_v);
    TEST_ASSERT_EQUAL_UINT(128, cfg.port[HH_PORT_J1].ch[0].data_rate_sps);
    TEST_ASSERT_TRUE(cfg.port[HH_PORT_J1].ch[0].enabled);
    TEST_ASSERT_FALSE(cfg.port[HH_PORT_J1].ch[1].enabled); /* J1 has one channel */
    TEST_ASSERT_EQUAL_STRING("j3_analog", cfg.port[HH_PORT_J3].ros_topic);
    TEST_ASSERT_EQUAL_STRING("ch3", cfg.leak.ch[3].mqtt_name);
    TEST_ASSERT_EQUAL_UINT(3, cfg.ota.n_accept_project_names);
    TEST_ASSERT_EQUAL_STRING("hotel_monitor_fw", cfg.ota.accept_project_names[0]);
    TEST_ASSERT_EQUAL_STRING("herc_hotel_p4", cfg.ota.accept_project_names[2]);
    TEST_ASSERT_EQUAL_INT(HH_LED_BLINK, cfg.ring.def_pattern);
    TEST_ASSERT_EQUAL_UINT(1, cfg.ring.def_brightness);
    TEST_ASSERT_EQUAL_STRING("/diagnostics", cfg.status.diagnostics_ros_topic);
    TEST_ASSERT_EQUAL_INT(HH_SERIAL_PARSER_BENDER, cfg.serial.parser); /* default.yaml */
    TEST_ASSERT_EQUAL_STRING("bender/resistance", cfg.serial.bender_ros_topic);
    TEST_ASSERT_EQUAL_STRING("bender/fault", cfg.serial.bender_fault_ros_topic);
    TEST_ASSERT_EQUAL_UINT(10, cfg.serial.bender_ros_rate_hz);
    TEST_ASSERT_EQUAL_INT(HH_OK, hh_test_overlay(&cfg, "serial_j5: {parser: none}\n", &err));
    TEST_ASSERT_EQUAL_INT(HH_SERIAL_PARSER_NONE, cfg.serial.parser);
    TEST_ASSERT_NOT_EQUAL(HH_OK, hh_test_overlay(&cfg, "serial_j5: {parser: nmea}\n", &err));
    TEST_ASSERT_EQUAL_UINT(15, cfg.mqtt.keepalive_s);
    TEST_ASSERT_NOT_EQUAL(HH_OK, hh_test_overlay(&cfg, "sampling: {period_ms: 50}\n", &err));
    TEST_ASSERT_NOT_NULL(strstr(err.msg, "unknown key"));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_cross_field_rules);
    RUN_TEST(test_fixed_values_are_set);
    return UNITY_END();
}
