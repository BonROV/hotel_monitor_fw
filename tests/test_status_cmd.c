/* JSON writer, status encoders, command parser and self-test evaluator. */
#include "hh/cmd.h"
#include "hh/json.h"
#include "hh/selftest.h"
#include "hh/status.h"
#include "unity.h"

#include <string.h>

void setUp(void)
{
}

void tearDown(void)
{
}

static void test_json_writer_shapes_and_escaping(void)
{
    char buf[160];
    hh_jw_t w;
    hh_jw_init(&w, buf, sizeof(buf));
    hh_jw_obj_begin(&w, NULL);
    hh_jw_str(&w, "s", "a\"b\\c\n");
    hh_jw_u32(&w, "u", 7);
    hh_jw_i32(&w, "i", -3);
    hh_jw_bool(&w, "t", true);
    hh_jw_null(&w, "n");
    hh_jw_f32(&w, "f", 6.144f);
    hh_jw_f32(&w, "nan", 0.0f / 0.0f);
    hh_jw_obj_begin(&w, "o");
    hh_jw_u64(&w, "big", 123456789012ull);
    hh_jw_obj_end(&w);
    hh_jw_str(&w, "z", NULL);
    hh_jw_obj_end(&w);
    TEST_ASSERT_GREATER_THAN(0, hh_jw_finish(&w));
    TEST_ASSERT_EQUAL_STRING(
        "{\"s\":\"a\\\"b\\\\c\\u000a\",\"u\":7,\"i\":-3,\"t\":true,\"n\":null,\"f\":6.14400005,"
        "\"nan\":null,\"o\":{\"big\":123456789012},\"z\":null}",
        buf);

    char small[20];
    hh_jw_init(&w, small, sizeof(small));
    hh_jw_obj_begin(&w, NULL);
    hh_jw_str(&w, "key", "a long value that overflows");
    hh_jw_obj_end(&w);
    TEST_ASSERT_EQUAL_INT(-1, hh_jw_finish(&w));
}

static void test_boot_and_health_encoders(void)
{
    char buf[1024];
    hh_boot_info_t b = {0};
    snprintf(b.boot_id, sizeof(b.boot_id), "0000002a-1f3c");
    snprintf(b.partition, sizeof(b.partition), "ota_1");
    snprintf(b.ota_state, sizeof(b.ota_state), "pending_verify");
    b.config_schema = 2;
    TEST_ASSERT_GREATER_THAN(0, hh_json_boot(&b, buf, sizeof(buf)));
    TEST_ASSERT_NOT_NULL(strstr(buf, "\"ota_state\":\"pending_verify\""));
    TEST_ASSERT_NOT_NULL(strstr(buf, "\"config_schema\":2"));
    TEST_ASSERT_EQUAL_INT(-1, hh_json_boot(&b, buf, 100));

    hh_health_t h = {0};
    h.n_tasks = 1;
    snprintf(h.tasks[0].name, sizeof(h.tasks[0].name), "supervisor");
    h.tasks[0].stack_hwm = 1200;
    h.mqtt.connected = true;
    snprintf(h.ota.state, sizeof(h.ota.state), "idle");
    TEST_ASSERT_GREATER_THAN(0, hh_json_health(&h, buf, sizeof(buf)));
    TEST_ASSERT_NOT_NULL(strstr(buf, "\"tasks\":{\"supervisor\":{\"stack_hwm\":1200"));
    TEST_ASSERT_NOT_NULL(strstr(buf, "\"connected\":true"));

    hh_cmd_result_t r = {
        .cmd = "reboot", .id = "", .source = "mqtt", .accepted = false, .reason = "retained"};
    TEST_ASSERT_GREATER_THAN(0, hh_json_cmd_result(&r, buf, sizeof(buf)));
    TEST_ASSERT_NOT_NULL(strstr(buf, "\"id\":null"));
    TEST_ASSERT_NOT_NULL(strstr(buf, "\"result\":\"rejected\",\"reason\":\"retained\""));
}

static void expect_cmd(const char *leaf, const char *payload, bool ok, const char *reason,
                       hh_cmd_type_t type)
{
    hh_cmd_t cmd;
    char why[HH_CMD_REASON_MAX];
    bool got = hh_cmd_parse(leaf, payload, strlen(payload), HH_CMD_SRC_MQTT, &cmd, why);
    TEST_ASSERT_EQUAL_MESSAGE(ok, got, payload);
    if (ok)
    {
        TEST_ASSERT_EQUAL_INT(type, cmd.type);
    }
    else
    {
        TEST_ASSERT_EQUAL_STRING_MESSAGE(reason, why, payload);
    }
}

static void test_cmd_parse(void)
{
    hh_cmd_t cmd;
    char why[HH_CMD_REASON_MAX];

    expect_cmd("reboot", "{\"reboot\":true}", true, NULL, HH_CMD_REBOOT);
    expect_cmd("reboot", "{\"reboot\":true,\"id\":\"req-7\"}", true, NULL, HH_CMD_REBOOT);
    expect_cmd("reboot", "{\"reboot\":false}", false, "missing", 0);
    expect_cmd("reboot", "{}", false, "missing", 0);
    expect_cmd("reboot", "{\"reboot\":true,\"extra\":1}", false, "unknown_key", 0);
    expect_cmd("reboot", "yes please", false, "parse", 0);
    expect_cmd("reboot", "[1]", false, "parse", 0);
    expect_cmd("reboot", "{\"reboot\":{\"a\":1}}", false, "parse",
               0); /* nesting: flat objects only */
    expect_cmd("reboot", "{\"reboot\":[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[[",
               false, "parse", 0);
    expect_cmd("reboot", "{\"reboot\":true,\"id\":\"a{[\\\"{\"}", true, NULL, HH_CMD_REBOOT);
    TEST_ASSERT_TRUE(hh_json_depth_ok("{\"a\":{\"b\":{\"c\":\"x\"}}}", 25, 3));
    TEST_ASSERT_FALSE(hh_json_depth_ok("{\"a\":{\"b\":{\"c\":[1]}}}", 25, 3));
    expect_cmd("reboot", "", false, "missing", 0);
    expect_cmd("nope", "{\"a\":1}", false, "unknown_cmd", 0);

    expect_cmd("ota", "http://192.168.65.108:8070/hotel_monitor_fw.bin\n", true, NULL,
               HH_CMD_OTA_URL);
    expect_cmd("ota", "{\"url\":\"http://192.168.65.108:8070/fw.bin\"}", true, NULL,
               HH_CMD_OTA_URL);
    expect_cmd("ota", "{\"action\":\"boot_previous\"}", true, NULL, HH_CMD_OTA_BOOT_PREVIOUS);
    expect_cmd("ota", "{\"action\":\"boot_next\"}", false, "range", 0);
    expect_cmd("ota", "{\"url\":\"ftp://x/y.bin\"}", false, "range", 0);
    expect_cmd("ota", "{\"url\":\"http://x/y bin\"}", false, "range", 0);
    expect_cmd("ota", "{\"sha256\":\"abc\"}", false, "missing", 0);
    expect_cmd("ota", "{\"url\":\"http://x/y.bin\",\"sha256\":\"abc\"}", false, "range", 0);
    TEST_ASSERT_TRUE(hh_cmd_parse(
        "ota",
        "{\"url\":\"http://x/"
        "y.bin\",\"sha256\":\"0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef\","
        "\"id\":\"a\"}",
        123, HH_CMD_SRC_HTTP, &cmd, why));
    TEST_ASSERT_EQUAL_STRING("a", cmd.id);
    TEST_ASSERT_EQUAL_INT(HH_CMD_SRC_HTTP, cmd.source);

    char big[HH_CMD_PAYLOAD_MAX + 2];
    memset(big, 'x', sizeof(big) - 1);
    big[sizeof(big) - 1] = '\0';
    expect_cmd("reboot", big, false, "oversize", 0);

    TEST_ASSERT_TRUE(hh_cmd_parse("ring", "{\"pattern\":\"solid\",\"w\":40,\"timeout_s\":30}", 42,
                                  HH_CMD_SRC_MQTT, &cmd, why));
    TEST_ASSERT_EQUAL_UINT(40, cmd.ring.w);
    TEST_ASSERT_EQUAL_UINT(255, cmd.ring.brightness);
    TEST_ASSERT_EQUAL_UINT(30, cmd.ring.timeout_s);
    expect_cmd("ring", "{\"pattern\":\"rainbow\"}", false, "range", 0);
    expect_cmd("ring", "{\"pattern\":\"solid\",\"r\":256}", false, "range", 0);
    expect_cmd("ring", "{\"pattern\":\"solid\",\"r\":1.5}", false, "range", 0);
    expect_cmd("ring", "{\"pattern\":\"solid\",\"r\":\"5\"}", false, "nonfinite", 0);
    expect_cmd("ring", "{\"r\":5}", false, "missing", 0);
}

static void test_selftest_eval(void)
{
    hh_selftest_inputs_t in = {.config_loaded = true,
                               .link_up = true,
                               .ip_ok = true,
                               .httpd_ok = true,
                               .stable_ms = 30000,
                               .internal_free = 100000};
    char why[32];

    TEST_ASSERT_EQUAL_INT(HH_SELFTEST_PASS,
                          hh_selftest_eval(&in, 5000, 120000, 30000, 32768, why, sizeof(why)));
    in.stable_ms = 1000;
    TEST_ASSERT_EQUAL_INT(HH_SELFTEST_PENDING,
                          hh_selftest_eval(&in, 5000, 120000, 30000, 32768, why, sizeof(why)));
    TEST_ASSERT_EQUAL_STRING("stable_window", why);
    TEST_ASSERT_EQUAL_INT(HH_SELFTEST_FAIL,
                          hh_selftest_eval(&in, 120000, 120000, 30000, 32768, why, sizeof(why)));
    in.stable_ms = 30000;
    in.httpd_ok = false;
    TEST_ASSERT_EQUAL_INT(HH_SELFTEST_PENDING,
                          hh_selftest_eval(&in, 1000, 120000, 30000, 32768, why, sizeof(why)));
    TEST_ASSERT_EQUAL_STRING("httpd", why);
    in.httpd_ok = true;
    in.sampler_present = true;
    in.sweeps = 3;
    TEST_ASSERT_EQUAL_STRING(
        "sweeps", (hh_selftest_eval(&in, 1000, 120000, 30000, 32768, why, sizeof(why)), why));
    in.sweeps = 10;
    in.internal_free = 1000;
    TEST_ASSERT_EQUAL_STRING(
        "heap", (hh_selftest_eval(&in, 1000, 120000, 30000, 32768, why, sizeof(why)), why));
    in.internal_free = 100000;
    in.force_fail = true;
    TEST_ASSERT_EQUAL_INT(HH_SELFTEST_FAIL,
                          hh_selftest_eval(&in, 1000, 120000, 30000, 32768, why, sizeof(why)));
    TEST_ASSERT_EQUAL_STRING("forced", why);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_json_writer_shapes_and_escaping);
    RUN_TEST(test_boot_and_health_encoders);
    RUN_TEST(test_cmd_parse);
    RUN_TEST(test_selftest_eval);
    return UNITY_END();
}
