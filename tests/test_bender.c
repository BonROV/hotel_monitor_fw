/* Bender BGF frame parser, state folding, staleness, CDR arrays and MQTT JSON. */
#include <stdio.h>
#include <string.h>

#include "hh/bender.h"
#include "hh/ros_encode.h"
#include "hh/telemetry_json.h"
#include "picoserdes.h"
#include "test_support.h"

void setUp(void)
{
}
void tearDown(void)
{
}

/* Build a frame the way the test board does: body with trailing space, then *XX. */
static size_t frame(char *out, size_t cap, unsigned id, unsigned status, unsigned period,
                    unsigned high, unsigned duty, unsigned kohm)
{
    char body[96];
    int n = snprintf(body, sizeof(body), "BGF %u %u %u %u %u %u ", id, status, period, high, duty,
                     kohm);
    unsigned sum = 0;
    for (int i = 0; i < n; i++)
    {
        sum += (unsigned char)body[i];
    }
    return (size_t)snprintf(out, cap, "%s*%02X", body, sum & 0xFFu);
}

static void test_bench_frames_parse(void)
{
    /* the two frames recorded from the legacy bench and the Phase 10 test-board frame */
    hh_bender_frame_t f;
    const char *a = "BGF 0 1 100000 5000 50 1200 *1E";
    TEST_ASSERT_EQUAL_INT(HH_BENDER_OK, hh_bender_parse((const uint8_t *)a, strlen(a), &f));
    TEST_ASSERT_EQUAL_UINT(0, f.id);
    TEST_ASSERT_TRUE(f.ok);
    TEST_ASSERT_EQUAL_UINT32(100000, f.period_us);
    TEST_ASSERT_EQUAL_UINT32(5000, f.high_us);
    TEST_ASSERT_EQUAL_UINT(50, f.duty_permille);
    TEST_ASSERT_EQUAL_UINT32(1200, f.resistance_kohm);

    char buf[96];
    size_t n = frame(buf, sizeof(buf), 2, 1, 100000, 5000, 50, 50000);
    TEST_ASSERT_EQUAL_STRING("BGF 2 1 100000 5000 50 50000 *52", buf); /* ch0 is *50 */
    TEST_ASSERT_EQUAL_INT(HH_BENDER_OK, hh_bender_parse((const uint8_t *)buf, n, &f));
    TEST_ASSERT_EQUAL_UINT(2, f.id);
    TEST_ASSERT_EQUAL_UINT32(50000, f.resistance_kohm);

    n = frame(buf, sizeof(buf), 3, 0, 1000000, 1000000, 1000, 4294967295u);
    TEST_ASSERT_EQUAL_INT(HH_BENDER_OK, hh_bender_parse((const uint8_t *)buf, n, &f));
    TEST_ASSERT_FALSE(f.ok);
    TEST_ASSERT_EQUAL_UINT32(4294967295u, f.resistance_kohm);

    /* lowercase checksum digits are accepted */
    const char *lc = "BGF 0 1 100000 5000 50 1200 *1e";
    TEST_ASSERT_EQUAL_INT(HH_BENDER_OK, hh_bender_parse((const uint8_t *)lc, strlen(lc), &f));
}

static void expect(const char *s, hh_bender_result_t r)
{
    hh_bender_frame_t f;
    TEST_ASSERT_EQUAL_INT_MESSAGE(r, hh_bender_parse((const uint8_t *)s, strlen(s), &f), s);
}

static void test_rejections(void)
{
    expect("", HH_BENDER_NOT_BGF);
    expect("BGF", HH_BENDER_NOT_BGF);
    expect("55aa", HH_BENDER_NOT_BGF);
    expect("bgf 0 1 100000 5000 50 1200 *1E", HH_BENDER_NOT_BGF);
    expect("BGF 0 1 100000 5000 50 1200 *1F", HH_BENDER_BAD_CHECKSUM);
    expect("BGF 0 1 100000 5000 50 1200 *1", HH_BENDER_MALFORMED);    /* short tail */
    expect("BGF 0 1 100000 5000 50 1200 *1G", HH_BENDER_MALFORMED);   /* not hex */
    expect("BGF 0 1 100000 5000 50 1200*1E", HH_BENDER_MALFORMED);    /* no space before * */
    expect("BGF 0 1 100000 5000 50 *1E", HH_BENDER_MALFORMED);        /* five fields */
    expect("BGF 0 1 100000 5000 50 1200 7 *1E", HH_BENDER_MALFORMED); /* seven fields */
    expect("BGF 0  1 100000 5000 50 1200 *1E", HH_BENDER_MALFORMED);  /* double space */
    expect("BGF 4 1 100000 5000 50 1200 *1E", HH_BENDER_MALFORMED);   /* id out of range */
    expect("BGF 0 2 100000 5000 50 1200 *1E", HH_BENDER_MALFORMED);   /* status out of range */
    expect("BGF 0 1 100000 5000 1001 1200 *1E", HH_BENDER_MALFORMED); /* duty > 1000 */
    expect("BGF 0 1 100000 5000 50 -1 *1E", HH_BENDER_MALFORMED);
    expect("BGF 0 1 100000 5000 50 1.5 *1E", HH_BENDER_MALFORMED);
    expect("BGF 0 1 100000 5000 50 12345678901 *1E", HH_BENDER_MALFORMED); /* 11 digits */
    expect("BGF 0 1 100000 5000 50 4294967296 *1E", HH_BENDER_MALFORMED);  /* > UINT32_MAX */
    expect("BGF 0 1 100000 5000 50 1200 *1E\r\n", HH_BENDER_MALFORMED);    /* delimiters kept */
}

static void test_state_and_staleness(void)
{
    hh_bender_state_t st;
    char buf[96];
    memset(&st, 0, sizeof(st));
    size_t n = frame(buf, sizeof(buf), 1, 1, 100000, 5000, 50, 800);
    TEST_ASSERT_EQUAL_INT(HH_BENDER_OK, hh_bender_update(&st, (const uint8_t *)buf, n, 1000));
    n = frame(buf, sizeof(buf), 1, 0, 100000, 5000, 50, 20);
    TEST_ASSERT_EQUAL_INT(HH_BENDER_OK, hh_bender_update(&st, (const uint8_t *)buf, n, 1500));
    TEST_ASSERT_EQUAL_INT(HH_BENDER_BAD_CHECKSUM,
                          hh_bender_update(&st, (const uint8_t *)"BGF 0 1 1 1 1 1 *00", 19, 1600));
    TEST_ASSERT_EQUAL_INT(HH_BENDER_NOT_BGF,
                          hh_bender_update(&st, (const uint8_t *)"\x55\xaa", 2, 1700));
    TEST_ASSERT_EQUAL_UINT32(2, st.seq);
    TEST_ASSERT_EQUAL_UINT32(2, st.ch[1].seq);
    TEST_ASSERT_EQUAL_UINT32(0, st.ch[0].seq);
    TEST_ASSERT_EQUAL_UINT32(1, st.bad_checksum);
    TEST_ASSERT_EQUAL_UINT32(1, st.unparsed);
    TEST_ASSERT_EQUAL_UINT32(20, st.ch[1].last.resistance_kohm); /* latest wins */
    TEST_ASSERT_FALSE(st.ch[1].last.ok);
    TEST_ASSERT_EQUAL_UINT64(1500, st.ch[1].t_ms);

    TEST_ASSERT_TRUE(hh_bender_ch_valid(&st.ch[1], 1500));
    TEST_ASSERT_TRUE(hh_bender_ch_valid(&st.ch[1], 1500 + HH_BENDER_STALE_MS - 1));
    TEST_ASSERT_FALSE(hh_bender_ch_valid(&st.ch[1], 1500 + HH_BENDER_STALE_MS));
    TEST_ASSERT_FALSE(hh_bender_ch_valid(&st.ch[0], 1500)); /* never received */
    /* frame stamped after the reader's clock sample (seen on the bench for the last frame of a
     * burst): fresh, not stale */
    TEST_ASSERT_TRUE(hh_bender_ch_valid(&st.ch[1], 1499));
    TEST_ASSERT_TRUE(hh_bender_ch_valid(&st.ch[1], 0));
}

static const hh_ros_stamp_t STAMP = {1700000000, 500000000u};

static void test_cdr_arrays_omit_stale(void)
{
    hh_bender_state_t st;
    uint8_t buf[256];
    char fr[96];
    memset(&st, 0, sizeof(st));
    size_t n = frame(fr, sizeof(fr), 0, 1, 100000, 5000, 50, 50000);
    hh_bender_update(&st, (const uint8_t *)fr, n, 1000);
    n = frame(fr, sizeof(fr), 3, 0, 100000, 5000, 50, 90);
    hh_bender_update(&st, (const uint8_t *)fr, n, 4500);
    /* at t = 9000 channel 0 (t 1000) is stale, channel 3 (t 4500) is live */
    memset(buf, 0, sizeof(buf));
    int len = hh_ros_encode_bender_array(&st, 9000, STAMP, buf, sizeof(buf));
    TEST_ASSERT_GREATER_THAN(20, len);

    ros_RawAnalog rx[HH_BENDER_CH];
    ros_RawAnalogArray d;
    ucdrBuffer r;
    memset(&d, 0, sizeof(d));
    d.analogs.data = rx;
    d.analogs.n_elements = HH_BENDER_CH;
    ucdr_init_buffer(&r, buf + 4, (uint32_t)len - 4);
    TEST_ASSERT_TRUE(ps_des_ros_RawAnalogArray(&r, &d));
    TEST_ASSERT_EQUAL_UINT32(1, d.analogs.n_deserialized);
    TEST_ASSERT_EQUAL_INT32(3, rx[0].channel_id);
    TEST_ASSERT_EQUAL_UINT8(0, rx[0].type);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, rx[0].scale);
    TEST_ASSERT_EQUAL_FLOAT(90.0f, rx[0].proportional_value);

    memset(buf, 0, sizeof(buf));
    len = hh_ros_encode_bender_fault(&st, 9000, STAMP, buf, sizeof(buf));
    ros_RawDigital dx[HH_BENDER_CH];
    ros_RawDigitalArray dd;
    memset(&dd, 0, sizeof(dd));
    dd.digitals.data = dx;
    dd.digitals.n_elements = HH_BENDER_CH;
    ucdr_init_buffer(&r, buf + 4, (uint32_t)len - 4);
    TEST_ASSERT_TRUE(ps_des_ros_RawDigitalArray(&r, &dd));
    TEST_ASSERT_EQUAL_UINT32(1, dd.digitals.n_deserialized);
    TEST_ASSERT_EQUAL_INT32(3, dx[0].channel_id);
    TEST_ASSERT_TRUE(dx[0].state); /* status 0 -> fault */

    /* both live at t = 5999: two entries; empty array when nothing is live */
    memset(buf, 0, sizeof(buf));
    len = hh_ros_encode_bender_array(&st, 5999, STAMP, buf, sizeof(buf));
    memset(&d, 0, sizeof(d));
    d.analogs.data = rx;
    d.analogs.n_elements = HH_BENDER_CH;
    ucdr_init_buffer(&r, buf + 4, (uint32_t)len - 4);
    TEST_ASSERT_TRUE(ps_des_ros_RawAnalogArray(&r, &d));
    TEST_ASSERT_EQUAL_UINT32(2, d.analogs.n_deserialized);
    memset(buf, 0, sizeof(buf));
    len = hh_ros_encode_bender_array(&st, 100000, STAMP, buf, sizeof(buf));
    TEST_ASSERT_EQUAL_INT(4 + 8 + 4 + 1 + 3 + 4, len); /* header, empty frame_id, pad, count 0 */
    TEST_ASSERT_EQUAL_INT(-1, hh_ros_encode_bender_array(&st, 9000, STAMP, buf, 12));
}

static void test_diagnostics_component(void)
{
    hh_health_t h;
    hh_snapshot_t snap;
    hh_bender_state_t st;
    uint8_t buf[2048];
    char fr[96];
    static hh_config_t cfg;
    const hh_diag_ident_t id = {.prefix = "herc/hotel", .device = "hotel_e19347", .fw = "t"};
    hh_test_load_defaults(&cfg);
    memset(&h, 0, sizeof(h));
    memset(&snap, 0, sizeof(snap));
    memset(&st, 0, sizeof(st));
    snprintf(h.zenoh.state, sizeof(h.zenoh.state), "up");

    memset(buf, 0, sizeof(buf));
    int n = hh_ros_encode_diagnostics(&h, &snap, &st, &cfg, 0, &id, STAMP, buf, sizeof(buf));
    TEST_ASSERT_GREATER_THAN(200, n);
    TEST_ASSERT_NOT_NULL(memmem(buf, (size_t)n, "herc/hotel: bender", 18));
    TEST_ASSERT_NOT_NULL(memmem(buf, (size_t)n, "no frames", 9));

    size_t fl = frame(fr, sizeof(fr), 2, 0, 100000, 5000, 50, 75);
    hh_bender_update(&st, (const uint8_t *)fr, fl, 1000);
    memset(buf, 0, sizeof(buf));
    n = hh_ros_encode_diagnostics(&h, &snap, &st, &cfg, 1200, &id, STAMP, buf, sizeof(buf));
    TEST_ASSERT_NOT_NULL(memmem(buf, (size_t)n, "fault ch2", 9));
    TEST_ASSERT_NOT_NULL(memmem(buf, (size_t)n, "75 kOhm fault", 13));

    /* parser off: no bender component at all */
    memset(buf, 0, sizeof(buf));
    n = hh_ros_encode_diagnostics(&h, &snap, NULL, &cfg, 1200, &id, STAMP, buf, sizeof(buf));
    TEST_ASSERT_GREATER_THAN(200, n);
    TEST_ASSERT_NULL(memmem(buf, (size_t)n, "bender", 6));
}

static void test_mqtt_json(void)
{
    hh_bender_state_t st;
    char fr[96], out[320];
    memset(&st, 0, sizeof(st));
    size_t fl = frame(fr, sizeof(fr), 1, 1, 100000, 5000, 50, 50000);
    hh_bender_update(&st, (const uint8_t *)fr, fl, 2500);
    TEST_ASSERT_GREATER_THAN(0, hh_json_bender(&st.ch[1], 1, true, "b-1", out, sizeof(out)));
    TEST_ASSERT_EQUAL_STRING("{\"boot_id\":\"b-1\",\"seq\":1,\"t_ms\":2500,\"valid\":true,"
                             "\"channel_id\":1,\"status\":1,\"fault\":false,"
                             "\"resistance_kohm\":50000,\"period_us\":100000,\"high_us\":5000,"
                             "\"duty_permille\":50}",
                             out);
    TEST_ASSERT_GREATER_THAN(0, hh_json_bender(&st.ch[0], 0, false, "b-1", out, sizeof(out)));
    TEST_ASSERT_NOT_NULL(strstr(out, "\"valid\":false,\"channel_id\":0,\"status\":null"));
    TEST_ASSERT_EQUAL_INT(-1, hh_json_bender(&st.ch[1], 1, true, "b-1", out, 40));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_bench_frames_parse);
    RUN_TEST(test_rejections);
    RUN_TEST(test_state_and_staleness);
    RUN_TEST(test_cdr_arrays_omit_stale);
    RUN_TEST(test_diagnostics_component);
    RUN_TEST(test_mqtt_json);
    return UNITY_END();
}
