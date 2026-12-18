/* Serial framing modes and LED arbitration/expiry. */
#include <string.h>

#include "hh/led_logic.h"
#include "hh/serial_framer.h"
#include "test_support.h"

static hh_config_t cfg;
static uint8_t got[8][64];
static size_t got_len[8];
static uint64_t got_t[8];
static int n_got;

void setUp(void)
{
    hh_test_load_defaults(&cfg);
    n_got = 0;
    memset(got_len, 0, sizeof(got_len));
}

void tearDown(void)
{
}

static void on_frame(void *ctx, const uint8_t *data, size_t len, uint64_t t_ms)
{
    (void)ctx;
    if (n_got < 8)
    {
        memcpy(got[n_got], data, len < 64 ? len : 64);
        got_len[n_got] = len;
        got_t[n_got] = t_ms;
    }
    n_got++;
}

static void test_delimiter_mode(void)
{
    hh_framer_t f;
    hh_framer_init(&f, &cfg); /* delimiters 0x0D 0x0A 0x00, strip, drop_empty, max 256 */
    const uint8_t bender[] = "BGF 0 1 100000 5000 50 1200 *1E\r\n\0BGF 1";
    hh_framer_push(&f, bender, sizeof(bender) - 1, 1000, on_frame, NULL);
    /* "\r" ends frame 1, "\n" and "\0" produce empty frames that are dropped */
    TEST_ASSERT_EQUAL_INT(1, n_got);
    TEST_ASSERT_EQUAL_UINT(31, got_len[0]);
    TEST_ASSERT_EQUAL_MEMORY("BGF 0 1 100000 5000 50 1200 *1E", got[0], 31);
    TEST_ASSERT_EQUAL_UINT(2, f.dropped_empty);
    TEST_ASSERT_EQUAL_UINT(5, f.len); /* "BGF 1" pending */

    /* the pending partial frame is dropped once the line goes idle (not emitted as data) */
    hh_framer_tick(&f, 1000u + cfg.serial.idle_gap_ms + 1u, on_frame, NULL);
    TEST_ASSERT_EQUAL_INT(1, n_got);
    TEST_ASSERT_EQUAL_UINT(0, f.len);

    /* an overlong frame is consumed to its delimiter and dropped, the next one is fine */
    uint8_t big[300];
    memset(big, 'x', sizeof(big));
    hh_framer_push(&f, big, sizeof(big), 2000, on_frame, NULL);
    TEST_ASSERT_TRUE(f.overlong);
    const uint8_t tail[] = "\nok\n";
    hh_framer_push(&f, tail, 4, 2001, on_frame, NULL);
    TEST_ASSERT_EQUAL_UINT(1, f.dropped_overlong);
    TEST_ASSERT_EQUAL_INT(2, n_got);
    TEST_ASSERT_EQUAL_MEMORY("ok", got[1], 2);
    TEST_ASSERT_EQUAL_UINT64(2001, got_t[1]);

    /* keep delimiter */
    cfg.serial.strip_delimiter = false;
    hh_framer_init(&f, &cfg);
    hh_framer_push(&f, (const uint8_t *)"ab\n", 3, 3000, on_frame, NULL);
    TEST_ASSERT_EQUAL_UINT(3, got_len[2]);
    TEST_ASSERT_EQUAL_HEX8('\n', got[2][2]);
}

static void test_fixed_and_idle_modes(void)
{
    hh_framer_t f;
    cfg.serial.frame_mode = HH_FRAME_FIXED_LENGTH;
    cfg.serial.fixed_length = 4;
    hh_framer_init(&f, &cfg);
    hh_framer_push(&f, (const uint8_t *)"abcdefghij", 10, 100, on_frame, NULL);
    TEST_ASSERT_EQUAL_INT(2, n_got);
    TEST_ASSERT_EQUAL_MEMORY("abcd", got[0], 4);
    TEST_ASSERT_EQUAL_MEMORY("efgh", got[1], 4);
    TEST_ASSERT_EQUAL_UINT(2, f.len);

    cfg.serial.frame_mode = HH_FRAME_IDLE_GAP;
    cfg.serial.idle_gap_ms = 5;
    hh_framer_init(&f, &cfg);
    hh_framer_push(&f, (const uint8_t *)"\x55\xAA\x00\xFF", 4, 200, on_frame, NULL);
    hh_framer_tick(&f, 203, on_frame, NULL); /* not idle long enough */
    TEST_ASSERT_EQUAL_INT(2, n_got);
    hh_framer_push(&f, (const uint8_t *)"HERC", 4, 204, on_frame, NULL);
    hh_framer_tick(&f, 210, on_frame, NULL);
    TEST_ASSERT_EQUAL_INT(3, n_got);
    TEST_ASSERT_EQUAL_UINT(8, got_len[2]);
    TEST_ASSERT_EQUAL_HEX8(0x00, got[2][2]); /* embedded NUL survives */
    TEST_ASSERT_EQUAL_UINT64(204, got_t[2]); /* stamped at the last byte */
}

static void test_ring_logic(void)
{
    hh_ring_logic_t l;
    hh_ring_frame_t fr;
    hh_ring_init(&l, &cfg); /* default: blink red, brightness 1, 500 ms */
    TEST_ASSERT_EQUAL_INT(HH_LED_BLINK, hh_ring_effective(&l)->pattern);
    hh_ring_frame(&l, 0, &fr);
    TEST_ASSERT_TRUE(fr.on_phase);
    TEST_ASSERT_EQUAL_UINT(1, fr.r); /* 255 * 1/255 */
    TEST_ASSERT_EQUAL_UINT(0, fr.g);
    hh_ring_frame(&l, 250, &fr);
    TEST_ASSERT_FALSE(fr.on_phase);
    TEST_ASSERT_EQUAL_UINT(0, fr.r);

    /* MQTT command: solid white 40 for 30 s */
    hh_ring_command(&l, HH_LED_SOLID, 0, 0, 0, 40, 255, 0, 30, HH_LED_SRC_MQTT, 1000, 600);
    TEST_ASSERT_TRUE(l.cmd_active);
    TEST_ASSERT_EQUAL_INT(HH_LED_SRC_MQTT, l.source);
    hh_ring_frame(&l, 1250, &fr);
    TEST_ASSERT_TRUE(fr.on_phase);
    TEST_ASSERT_EQUAL_UINT(40, fr.w);
    TEST_ASSERT_EQUAL_UINT(30, hh_ring_expires_in_s(&l, 1000));
    TEST_ASSERT_FALSE(hh_ring_tick(&l, 30999));
    TEST_ASSERT_TRUE(hh_ring_tick(&l, 31000)); /* expired -> default */
    TEST_ASSERT_FALSE(l.cmd_active);
    TEST_ASSERT_EQUAL_INT(HH_LED_SRC_DEFAULT, l.source);
    TEST_ASSERT_EQUAL_UINT(0, hh_ring_expires_in_s(&l, 31000));

    /* last writer wins; max_level caps; default timeout applies when 0 */
    l.max_level = 100;
    hh_ring_command(&l, HH_LED_SOLID, 255, 0, 0, 0, 255, 0, 0, HH_LED_SRC_MQTT, 40000, 600);
    hh_ring_command(&l, HH_LED_SOLID, 0, 255, 0, 0, 128, 0, 0, HH_LED_SRC_ROS, 40001, 600);
    TEST_ASSERT_EQUAL_INT(HH_LED_SRC_ROS, l.source);
    hh_ring_frame(&l, 40002, &fr);
    TEST_ASSERT_EQUAL_UINT(0, fr.r);
    TEST_ASSERT_EQUAL_UINT(100, fr.g); /* 128 scaled -> 128, capped to 100 */
    TEST_ASSERT_EQUAL_UINT(600, hh_ring_expires_in_s(&l, 40001));

    /* "default" cancels */
    uint32_t before = l.change_count;
    hh_ring_command(&l, 3, 0, 0, 0, 0, 0, 0, 0, HH_LED_SRC_MQTT, 40003, 600);
    TEST_ASSERT_FALSE(l.cmd_active);
    TEST_ASSERT_EQUAL_UINT(before + 1, l.change_count);

    /* stored default brightness: an active command is untouched, the default follows */
    hh_ring_set_default_brightness(&l, 128);
    TEST_ASSERT_EQUAL_UINT(before + 2, l.change_count);
    hh_ring_set_default_brightness(&l, 128); /* no change, no bump */
    TEST_ASSERT_EQUAL_UINT(before + 2, l.change_count);
    hh_ring_frame(&l, 40500, &fr);     /* blink on-phase */
    TEST_ASSERT_EQUAL_UINT(100, fr.r); /* 255 * 128/255 = 128, capped to 100 */

    /* off pattern */
    hh_ring_command(&l, HH_LED_OFF, 0, 0, 0, 0, 255, 0, 10, HH_LED_SRC_MQTT, 50000, 600);
    hh_ring_frame(&l, 50001, &fr);
    TEST_ASSERT_FALSE(fr.on_phase);
}

static void test_nav_logic(void)
{
    hh_nav_logic_t n;
    bool p, s;
    hh_nav_init(&n, &cfg); /* blink 2000 ms, both */
    hh_nav_frame(&n, 0, &p, &s);
    TEST_ASSERT_TRUE(p);
    TEST_ASSERT_TRUE(s);
    hh_nav_frame(&n, 1000, &p, &s);
    TEST_ASSERT_FALSE(p);
    TEST_ASSERT_FALSE(s);
    n.pattern = HH_LED_SOLID;
    n.stbd = false;
    hh_nav_frame(&n, 1500, &p, &s);
    TEST_ASSERT_TRUE(p);
    TEST_ASSERT_FALSE(s);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_delimiter_mode);
    RUN_TEST(test_fixed_and_idle_modes);
    RUN_TEST(test_ring_logic);
    RUN_TEST(test_nav_logic);
    return UNITY_END();
}
