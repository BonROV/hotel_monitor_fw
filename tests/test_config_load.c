/* Loader behaviour: defaults, overlays, and every rejection path with its location. */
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

static void test_defaults_values(void)
{
    TEST_ASSERT_EQUAL_UINT(2, cfg.schema_version);
    TEST_ASSERT_EQUAL_STRING("auto", cfg.device.name);
    TEST_ASSERT_EQUAL_INT(HH_NET_DHCP, cfg.network.mode);
    TEST_ASSERT_EQUAL_UINT(100, cfg.sampling.period_ms);
    TEST_ASSERT_EQUAL_FLOAT(6.144f, cfg.port[HH_PORT_J4].ch[2].pga_fs_v);
    TEST_ASSERT_EQUAL_UINT(128, cfg.port[HH_PORT_J1].ch[0].data_rate_sps);
    TEST_ASSERT_EQUAL_STRING("j3_analog", cfg.port[HH_PORT_J3].ros_topic);
    TEST_ASSERT_EQUAL_UINT(3, cfg.serial.n_delimiters);
    TEST_ASSERT_EQUAL_HEX8(0x0D, cfg.serial.delimiters[0]);
    TEST_ASSERT_EQUAL_HEX8(0x00, cfg.serial.delimiters[2]);
    TEST_ASSERT_EQUAL_INT(HH_FRAME_DELIMITER, cfg.serial.frame_mode);
    TEST_ASSERT_EQUAL_UINT(0, cfg.ota.n_allowed_url_prefixes);
    TEST_ASSERT_EQUAL_UINT(3, cfg.ota.n_accept_project_names);
    TEST_ASSERT_EQUAL_STRING("hotel_monitor_fw", cfg.ota.accept_project_names[0]);
    TEST_ASSERT_EQUAL_STRING("herc_hotel_p4", cfg.ota.accept_project_names[2]);
    TEST_ASSERT_EQUAL_STRING("", cfg.mqtt.username);
    TEST_ASSERT_EQUAL_INT(HH_LED_BLINK, cfg.ring.def_pattern);
    TEST_ASSERT_EQUAL_UINT(1, cfg.ring.def_brightness);
    TEST_ASSERT_EQUAL_STRING("/diagnostics", cfg.status.diagnostics_ros_topic);
    TEST_ASSERT_EQUAL_INT(HH_OK, hh_config_validate(&cfg, &err));
}

static void test_site_overlays_apply_only_their_keys(void)
{
    size_t len;
    const char *text = hh_test_read_config("bench.yaml", &len);
    TEST_ASSERT_EQUAL_INT(HH_OK, hh_config_load_yaml(&cfg, text, len, NULL, &err));
    TEST_ASSERT_EQUAL_STRING("mqtt://192.168.65.108:1883", cfg.mqtt.uri);
    TEST_ASSERT_EQUAL_STRING("tcp/192.168.65.108:7447", cfg.zenoh.locator);
    TEST_ASSERT_EQUAL_STRING("192.168.65.108", cfg.time.sntp_server);
    TEST_ASSERT_EQUAL_UINT(15, cfg.mqtt.keepalive_s); /* untouched */
    TEST_ASSERT_EQUAL_UINT(0, cfg.zenoh.domain_id);
    TEST_ASSERT_EQUAL_INT(HH_OK, hh_config_validate(&cfg, &err));

    text = hh_test_read_config("herc-hotel.yaml", &len);
    TEST_ASSERT_EQUAL_INT(HH_OK, hh_config_load_yaml(&cfg, text, len, NULL, &err));
    TEST_ASSERT_EQUAL_STRING("mqtt://10.1.70.53:1883", cfg.mqtt.uri);
    TEST_ASSERT_EQUAL_STRING("10.1.70.2", cfg.time.sntp_server);
    TEST_ASSERT_EQUAL_INT(HH_LED_SOLID, cfg.ring.def_pattern); /* camera light */
    TEST_ASSERT_EQUAL_UINT(255, cfg.ring.def_w);
    TEST_ASSERT_EQUAL_UINT(0, cfg.ring.def_r);
    TEST_ASSERT_EQUAL_UINT(20, cfg.ring.def_brightness);
    TEST_ASSERT_EQUAL_UINT(10, cfg.camera.ae_target);

    /* no site: the build embeds an empty overlay */
    TEST_ASSERT_EQUAL_INT(HH_OK, hh_config_load_yaml(&cfg, "", 0, NULL, &err));
    TEST_ASSERT_EQUAL_INT(HH_OK, hh_config_validate(&cfg, &err));
}

static void test_sequences_replace(void)
{
    TEST_ASSERT_EQUAL_INT(
        HH_OK, hh_test_overlay(&cfg, "serial_j5:\n  framing:\n    delimiters: [0x0A]\n", &err));
    TEST_ASSERT_EQUAL_UINT(1, cfg.serial.n_delimiters);
    TEST_ASSERT_EQUAL_HEX8(0x0A, cfg.serial.delimiters[0]);
    TEST_ASSERT_EQUAL_INT(
        HH_OK,
        hh_test_overlay(&cfg, "serial_j5:\n  framing:\n    delimiters: [1, 2, 3, 4]\n", &err));
    TEST_ASSERT_EQUAL_UINT(4, cfg.serial.n_delimiters);
}

static void expect_reject(const char *text, const char *path_contains, const char *msg_contains,
                          int line)
{
    hh_config_t copy = cfg;
    hh_err_t rc = hh_test_overlay(&copy, text, &err);
    TEST_ASSERT_NOT_EQUAL_MESSAGE(HH_OK, rc, text);
    TEST_ASSERT_NOT_NULL_MESSAGE(strstr(err.path, path_contains), err.path);
    TEST_ASSERT_NOT_NULL_MESSAGE(strstr(err.msg, msg_contains), err.msg);
    if (line > 0)
    {
        TEST_ASSERT_EQUAL_INT(line, err.line);
    }
}

static void test_rejections(void)
{
    expect_reject("foo: 1\n", "foo", "unknown key", 1);
    expect_reject("serial_j5:\n  baud: abc\n", "serial_j5.baud", "integer", 2);
    expect_reject("serial_j5:\n  baud: 5\n", "serial_j5.baud", "out of range", 2);
    expect_reject("serial_j5:\n  baud: -5\n", "serial_j5.baud", "integer", 2);
    expect_reject("serial_j5:\n  baud: 9600\n  baud: 19200\n", "serial_j5.baud", "duplicate", 3);
    expect_reject("serial_j5:\n  baud:\n", "serial_j5.baud", "missing value", 2);
    expect_reject("serial_j5:\n  baud: [1]\n", "serial_j5.baud", "expected a scalar", 2);
    expect_reject("web:\n  enabled: yes\n", "web.enabled", "true or false", 2);
    expect_reject("network:\n  mode: wifi\n", "network.mode", "expected one of", 2);
    expect_reject("device:\n  name: abcdefghijklmnopqrstuvwxyz0123456789\n", "device.name",
                  "longer", 2);
    expect_reject("leak:\n  wet_below_v: nan\n", "leak.wet_below_v", "finite", 2);
    expect_reject("serial_j5:\n  framing:\n    delimiters: [1, 2, 3, 4, 5]\n", "delimiters",
                  "at most 4", 3);
    expect_reject("serial_j5:\n  framing:\n    delimiters: [300]\n", "delimiters", "in range", 3);
    expect_reject("serial_j5:\n  framing:\n    delimiters: [{a: 1}]\n", "",
                  "mappings inside sequences", 3);
    expect_reject("a: &x 1\nb: *x\n", "", "anchors", 1);
    expect_reject("ring_led:\n  count: !!int 12\n", "", "tags", 2);
    expect_reject("---\nring_led:\n  count: 12\n---\nring_led:\n  count: 18\n", "",
                  "one YAML document", 4);
    expect_reject("hello\n", "", "root must be a mapping", 1);
    expect_reject("a:\n b:\n  c:\n   d:\n    e:\n     f:\n      g:\n       h:\n        i: 1\n", "",
                  "deeper than 8", 9);
    expect_reject("web: 5\n", "web", "unknown key", 1);
    expect_reject("ring_led: {count: 12\n", "", "yaml syntax", 0); /* unclosed flow mapping */
    expect_reject("ring_led:\n  count: 12\n   trailing\n", "ring_led.count", "integer",
                  2); /* multi-line scalar */
}

static void test_empty_document_is_a_noop(void)
{
    hh_config_t copy = cfg;
    TEST_ASSERT_EQUAL_INT(HH_OK, hh_test_overlay(&copy, "", &err));
    TEST_ASSERT_EQUAL_INT(HH_OK, hh_test_overlay(&copy, "# comment only\n", &err));
    TEST_ASSERT_EQUAL_MEMORY(&cfg, &copy, sizeof(cfg));
}

static void test_oversize_text_rejected(void)
{
    static char big[HH_CFG_PARSE_MAX + 2];
    memset(big, '#', sizeof(big) - 1);
    big[sizeof(big) - 1] = '\0';
    TEST_ASSERT_NOT_EQUAL(HH_OK, hh_config_load_yaml(&cfg, big, sizeof(big) - 1, NULL, &err));
    TEST_ASSERT_NOT_NULL(strstr(err.msg, "size limit"));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_defaults_values);
    RUN_TEST(test_site_overlays_apply_only_their_keys);
    RUN_TEST(test_sequences_replace);
    RUN_TEST(test_rejections);
    RUN_TEST(test_empty_document_is_a_noop);
    RUN_TEST(test_oversize_text_rejected);
    return UNITY_END();
}
