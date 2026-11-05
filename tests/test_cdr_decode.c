// Bounded ColorRGBA CDR decoder: the real rclpy encoding plus malformed inputs.
#include <math.h>
#include <string.h>

#include "hh/cdr_cmd.h"
#include "unity.h"

// rclpy.serialization.serialize_message(ColorRGBA(a=0.2)) -> tests/golden/color_rgba.bin
static const uint8_t k_golden_a02[20] = {0x00, 0x01, 0x00, 0x00, 0, 0, 0,    0,    0,    0,
                                         0,    0,    0,    0,    0, 0, 0xcd, 0xcc, 0x4c, 0x3e};

void setUp(void)
{
}
void tearDown(void)
{
}

static void test_decodes_golden_alpha_0_2(void)
{
    hh_color_rgba_t c = {9, 9, 9, 9};
    TEST_ASSERT_EQUAL(HH_CDR_OK, hh_cdr_decode_color_rgba(k_golden_a02, sizeof k_golden_a02, &c));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, c.r);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, c.g);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, c.b);
    TEST_ASSERT_EQUAL_FLOAT(0.2f, c.a);
}

static void test_decodes_full_white_with_trailing_bytes(void)
{
    uint8_t buf[24] = {0x00, 0x01, 0x00, 0x00};
    const float one = 1.0f;
    for (size_t i = 0; i < 4; i++)
    {
        memcpy(buf + 4 + 4 * i, &one,
               4); // host is little-endian in CI; the decoder reads LE explicitly
    }
    buf[20] = 0xde;
    buf[21] = 0xad;
    hh_color_rgba_t c;
    TEST_ASSERT_EQUAL(HH_CDR_OK, hh_cdr_decode_color_rgba(buf, sizeof buf, &c));
    TEST_ASSERT_EQUAL_FLOAT(1.0f, c.r);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, c.a);
}

static void test_rejects_short_buffer(void)
{
    hh_color_rgba_t c = {5, 5, 5, 5};
    TEST_ASSERT_EQUAL(HH_CDR_ERR_SHORT, hh_cdr_decode_color_rgba(k_golden_a02, 19, &c));
    TEST_ASSERT_EQUAL(HH_CDR_ERR_SHORT, hh_cdr_decode_color_rgba(k_golden_a02, 0, &c));
    TEST_ASSERT_EQUAL(HH_CDR_ERR_SHORT, hh_cdr_decode_color_rgba(NULL, 20, &c));
    TEST_ASSERT_EQUAL_FLOAT(5.0f, c.a); // untouched on error
}

static void test_rejects_big_endian_and_pl_cdr_headers(void)
{
    uint8_t be[20];
    memcpy(be, k_golden_a02, 20);
    be[1] = 0x00; // CDR_BE
    // big-endian 0.2f = 3e 4c cc cd
    be[16] = 0x3e;
    be[17] = 0x4c;
    be[18] = 0xcc;
    be[19] = 0xcd;
    hh_color_rgba_t c;
    TEST_ASSERT_EQUAL(HH_CDR_ERR_ENCAPSULATION, hh_cdr_decode_color_rgba(be, 20, &c));

    uint8_t pl[20];
    memcpy(pl, k_golden_a02, 20);
    pl[1] = 0x03; // PL_CDR_LE
    TEST_ASSERT_EQUAL(HH_CDR_ERR_ENCAPSULATION, hh_cdr_decode_color_rgba(pl, 20, &c));

    uint8_t id0[20];
    memcpy(id0, k_golden_a02, 20);
    id0[0] = 0x01;
    TEST_ASSERT_EQUAL(HH_CDR_ERR_ENCAPSULATION, hh_cdr_decode_color_rgba(id0, 20, &c));
}

static void test_rejects_nonfinite(void)
{
    uint8_t buf[20];
    memcpy(buf, k_golden_a02, 20);
    buf[16] = 0x00;
    buf[17] = 0x00;
    buf[18] = 0xc0;
    buf[19] = 0x7f; // NaN
    hh_color_rgba_t c;
    TEST_ASSERT_EQUAL(HH_CDR_ERR_NONFINITE, hh_cdr_decode_color_rgba(buf, 20, &c));
    buf[18] = 0x80; // +inf = 7f 80 00 00
    TEST_ASSERT_EQUAL(HH_CDR_ERR_NONFINITE, hh_cdr_decode_color_rgba(buf, 20, &c));
}

static void test_rejects_out_of_range(void)
{
    uint8_t buf[20];
    memcpy(buf, k_golden_a02, 20);
    const float big = 1.5f;
    memcpy(buf + 4, &big, 4);
    hh_color_rgba_t c;
    TEST_ASSERT_EQUAL(HH_CDR_ERR_RANGE, hh_cdr_decode_color_rgba(buf, 20, &c));
    const float neg = -0.001f;
    memcpy(buf + 4, &neg, 4);
    TEST_ASSERT_EQUAL(HH_CDR_ERR_RANGE, hh_cdr_decode_color_rgba(buf, 20, &c));
}

static void test_status_strings(void)
{
    TEST_ASSERT_EQUAL_STRING("ok", hh_cdr_status_str(HH_CDR_OK));
    TEST_ASSERT_EQUAL_STRING("encapsulation", hh_cdr_status_str(HH_CDR_ERR_ENCAPSULATION));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_decodes_golden_alpha_0_2);
    RUN_TEST(test_decodes_full_white_with_trailing_bytes);
    RUN_TEST(test_rejects_short_buffer);
    RUN_TEST(test_rejects_big_endian_and_pl_cdr_headers);
    RUN_TEST(test_rejects_nonfinite);
    RUN_TEST(test_rejects_out_of_range);
    RUN_TEST(test_status_strings);
    return UNITY_END();
}
