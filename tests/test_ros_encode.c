/* ros_encode against the rclpy golden files (padding bytes are don't-care) and the ColorRGBA
 * decoder. */
#include <stdio.h>
#include <string.h>

#include "hh/cdr_cmd.h"
#include "hh/ros_encode.h"
#include "picoserdes.h"
#include "test_support.h"

#ifndef HH_ROS_GOLDEN_DIR
#error HH_ROS_GOLDEN_DIR
#endif

static hh_config_t cfg;

void setUp(void)
{
    hh_test_load_defaults(&cfg);
}

void tearDown(void)
{
}

static size_t read_golden(const char *name, uint8_t *out, size_t cap)
{
    char path[512];
    snprintf(path, sizeof(path), "%s/%s.bin", HH_ROS_GOLDEN_DIR, name);
    FILE *f = fopen(path, "rb");
    TEST_ASSERT_NOT_NULL_MESSAGE(f, path);
    size_t n = fread(out, 1, cap, f);
    fclose(f);
    return n;
}

/* Encode twice into 0x00- and 0xFF-filled buffers: bytes that differ are padding. */
typedef int (*enc_fn_t)(uint8_t *buf, size_t cap);

static void expect_golden(const char *name, enc_fn_t enc)
{
    uint8_t a[512], b[512], g[512];
    memset(a, 0x00, sizeof(a));
    memset(b, 0xFF, sizeof(b));
    int na = enc(a, sizeof(a));
    int nb = enc(b, sizeof(b));
    TEST_ASSERT_GREATER_THAN(0, na);
    TEST_ASSERT_EQUAL_INT(na, nb);
    size_t ng = read_golden(name, g, sizeof(g));
    TEST_ASSERT_EQUAL_size_t_MESSAGE(ng, (size_t)na, name);
    for (int i = 0; i < na; i++)
    {
        if (a[i] == b[i])
        {
            TEST_ASSERT_EQUAL_HEX8_MESSAGE(g[i], a[i], name);
        }
    }
}

static const hh_ros_stamp_t STAMP = {1700000000, 500000000};

static int enc_analog(uint8_t *buf, size_t cap)
{
    hh_snapshot_t snap;
    memset(&snap, 0, sizeof(snap));
    snap.generation = 1;
    for (int c = 0; c < 4; c++)
    {
        snap.analog[HH_PORT_J4][c].status = HH_CH_ABSENT;
        snap.analog[HH_PORT_J4][c].pga_fs_v = 6.144f;
        snap.analog[HH_PORT_J4][c].t_ms = 1000;
    }
    snap.analog[HH_PORT_J4][0].status = HH_CH_OK;
    snap.analog[HH_PORT_J4][0].raw = 5334; /* 0.1627807 */
    snap.analog[HH_PORT_J4][3].status = HH_CH_OK;
    snap.analog[HH_PORT_J4][3].raw = -4; /* -0.00012207 */
    return hh_ros_encode_analog_array(&snap, HH_PORT_J4, &cfg, 1100, STAMP, buf, cap);
}

static int enc_digital(uint8_t *buf, size_t cap)
{
    hh_snapshot_t snap;
    memset(&snap, 0, sizeof(snap));
    snap.leak[0].state = HH_LEAK_WET;
    snap.leak[1].state = HH_LEAK_DRY;
    snap.leak[2].state = HH_LEAK_UNKNOWN; /* omitted */
    snap.leak[3].state = HH_LEAK_UNKNOWN;
    return hh_ros_encode_digital_array(&snap, &cfg, STAMP, buf, cap);
}

static int enc_packet(uint8_t *buf, size_t cap)
{
    static const uint8_t bytes[] = {0x42, 0x47, 0x46, 0x0D, 0x0A};
    return hh_ros_encode_raw_packet(bytes, sizeof(bytes), STAMP, buf, cap);
}

static int enc_temp(uint8_t *buf, size_t cap)
{
    return hh_ros_encode_temperature(29.41f, STAMP, buf, cap);
}

static int enc_color(uint8_t *buf, size_t cap)
{
    return hh_ros_encode_color_rgba(0, 0, 0, 51, buf, cap); /* 51/255 = 0.2 */
}

/* Golden floats (-0.00012207, 29.41) are not exact ADC codes / float32 values: compare decoded
 * fields. */
static void test_golden_messages(void)
{
    expect_golden("raw_digital_array", enc_digital);
    expect_golden("raw_packet", enc_packet);
    expect_golden("color_rgba", enc_color);

    uint8_t mine[256], g[256];
    ros_RawAnalog rx[4];
    ros_RawAnalogArray d;
    ucdrBuffer rd;
    memset(mine, 0, sizeof(mine));
    int n = enc_analog(mine, sizeof(mine));
    TEST_ASSERT_EQUAL_size_t(read_golden("raw_analog_array", g, sizeof(g)), (size_t)n);
    memset(&d, 0, sizeof(d));
    d.analogs.data = rx;
    d.analogs.n_elements = 4;
    ucdr_init_buffer(&rd, mine + 4, (uint32_t)(n - 4));
    TEST_ASSERT_TRUE(ps_des_ros_RawAnalogArray(&rd, &d));
    TEST_ASSERT_EQUAL_UINT32(2, d.analogs.n_deserialized);
    TEST_ASSERT_EQUAL_INT32(1700000000, d.header.stamp.sec);
    TEST_ASSERT_EQUAL_UINT32(500000000u, d.header.stamp.nanosec);
    TEST_ASSERT_EQUAL_STRING("", d.header.frame_id); /* no transform for these readings */
    TEST_ASSERT_EQUAL_INT32(0, rx[0].channel_id);
    TEST_ASSERT_EQUAL_INT32(3, rx[1].channel_id);
    TEST_ASSERT_EQUAL_UINT8(0, rx[1].type);
    TEST_ASSERT_EQUAL_FLOAT(6.144f, rx[1].scale);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.1627807f, rx[0].proportional_value);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, -0.00012207f, rx[1].proportional_value);

    ros_Temperature t;
    memset(mine, 0, sizeof(mine));
    n = enc_temp(mine, sizeof(mine));
    TEST_ASSERT_EQUAL_size_t(read_golden("temperature", g, sizeof(g)), (size_t)n);
    ucdr_init_buffer(&rd, mine + 4, (uint32_t)(n - 4));
    TEST_ASSERT_TRUE(ps_des_ros_Temperature(&rd, &t));
    TEST_ASSERT_EQUAL_STRING("", t.header.frame_id);
    TEST_ASSERT_DOUBLE_WITHIN(1e-5, 29.41, t.temperature);
    TEST_ASSERT_EQUAL_DOUBLE(0.0, t.variance);
}

static void test_stale_channels_omitted_and_overflow(void)
{
    hh_snapshot_t snap;
    uint8_t buf[256];
    memset(&snap, 0, sizeof(snap));
    snap.analog[HH_PORT_J2][0].status = HH_CH_OK;
    snap.analog[HH_PORT_J2][0].pga_fs_v = 6.144f;
    snap.analog[HH_PORT_J2][0].t_ms = 1000;
    /* 400 ms later than a 100 ms period x3 => stale => omitted => empty array (header only) */
    int n = hh_ros_encode_analog_array(&snap, HH_PORT_J2, &cfg, 1400, STAMP, buf, sizeof(buf));
    TEST_ASSERT_EQUAL_INT(4 + 8 + 4 + 2 + 2 + 4, n); /* encap + stamp + len + "f\0" + pad + count */
    TEST_ASSERT_EQUAL_INT(
        -1, hh_ros_encode_analog_array(&snap, HH_PORT_J2, &cfg, 1000, STAMP, buf, 12));
}

static void test_diagnostics_encodes(void)
{
    hh_health_t h;
    hh_snapshot_t snap;
    uint8_t buf[1536];
    memset(&h, 0, sizeof(h));
    memset(&snap, 0, sizeof(snap));
    h.adc[0].present = true;
    h.adc[1].present = true;
    h.mqtt.connected = true;
    h.self_test_passed = true;
    snprintf(h.zenoh.state, sizeof(h.zenoh.state), "up");
    snap.leak[1].state = HH_LEAK_WET;
    const hh_diag_ident_t id = {
        .prefix = "herc/hotel", .device = "hotel_e19347", .fw = "abc-bench"};
    memset(buf, 0, sizeof(buf));
    int n = hh_ros_encode_diagnostics(&h, &snap, NULL, &cfg, 0, &id, STAMP, buf, sizeof(buf));
    TEST_ASSERT_GREATER_THAN(200, n);
    TEST_ASSERT_NOT_NULL(memmem(buf, (size_t)n, "herc/hotel: leak", 16));
    TEST_ASSERT_NOT_NULL(memmem(buf, (size_t)n, "WET", 3));
    TEST_ASSERT_NOT_NULL(memmem(buf, (size_t)n, "herc/hotel: adc", 15));
    TEST_ASSERT_NOT_NULL(memmem(buf, (size_t)n, "j3 absent j4 absent", 19)); /* enabled, no 24 V */
    TEST_ASSERT_NOT_NULL(memmem(buf, (size_t)n, "herc/hotel: system", 18));
    TEST_ASSERT_NOT_NULL(memmem(buf, (size_t)n, "abc-bench", 9));
    TEST_ASSERT_NULL(memmem(buf, (size_t)n, "hotel_e19347: ", 14)); /* device is a key-value only */
    TEST_ASSERT_NULL(memmem(buf, (size_t)n, "bender", 6));
    TEST_ASSERT_EQUAL_INT(
        -1, hh_ros_encode_diagnostics(&h, &snap, NULL, &cfg, 0, &id, STAMP, buf, 100));
}

static void test_color_decoder(void)
{
    uint8_t buf[64];
    hh_color_rgba_t c;
    memset(buf, 0, sizeof(buf));
    int n = hh_ros_encode_color_rgba(255, 0, 128, 51, buf, sizeof(buf));
    TEST_ASSERT_EQUAL_INT(20, n);
    TEST_ASSERT_EQUAL_INT(HH_CDR_OK, hh_cdr_decode_color_rgba(buf, (size_t)n, &c));
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 1.0f, c.r);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.2f, c.a);
    TEST_ASSERT_EQUAL_INT(HH_CDR_ERR_SHORT, hh_cdr_decode_color_rgba(buf, 19, &c));
    buf[1] = 0x00; /* big endian header */
    TEST_ASSERT_EQUAL_INT(HH_CDR_ERR_ENCAPSULATION, hh_cdr_decode_color_rgba(buf, 20, &c));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_golden_messages);
    RUN_TEST(test_stale_channels_omitted_and_overflow);
    RUN_TEST(test_diagnostics_encodes);
    RUN_TEST(test_color_decoder);
    return UNITY_END();
}
